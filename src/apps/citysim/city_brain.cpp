#include "city_brain.h"
#include "needs.h"
#include "../../sim_phase.h"   // the guard on shared mutators, the tick's plans at once (ADR-0560)

#include "brain_people.h"   // placeMarkerSpec: a place's marker (ADR-0491)
#include "places.h"

#include "city_car.h"
#include "city_driving.h"   // busService: a stop's wait, for the timetable (ADR-0484)
#include "city_sim.h"
#include "brain/brain_driving.h"
#include "brain/brain_planner.h"
#include "brain/brain_states.h"
#include "../../engine/components.h"   // CityMarker, CityResident, CityHousehold
#include "../../engine/script_assets.h"
#include "../../hash.h"
#include "../../log.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../../engine/scripting/script_vm.h"
#include "brain/scripting/brain_lua.h"
#include "scripting/travel_lua.h"
#include "scripting/needs_lua.h"
#endif

#include <algorithm>
#include <functional>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <limits>
#include <deque>
#include <map>
#include <set>
#include <unordered_map>

namespace citysim {

using brain::AgentId;
using brain::BrainTime;
using brain::CarRef;
using brain::PlaceRef;
using engine::Vec3;

namespace {

// HOW A PLACE'S HANDLE SAYS WHAT IT IS: the top byte. A marker is its place in the level's list (the low 16 bits) and
// whose spot at it is meant (the next 8: each person stands on a spot of their own, city_brain.h kStandApart); a kerb
// space is a handle of brain::RoadPlaces; a point is where a car was left in a lane.
constexpr uint32_t kKindMask = 0xFF000000u;
constexpr uint32_t kMarkerTag = 0x00000000u;
constexpr uint32_t kSpaceTag = 0x01000000u;
constexpr uint32_t kPointTag = 0x02000000u;
// A BUS STOP (ADR-0484): its line (the next 12 bits up) and its place in the line (the low 12)
constexpr uint32_t kStopTag = 0x03000000u;
constexpr uint32_t kStopLineShift = 12;
constexpr uint32_t kStopIndexMask = 0x00000FFFu;
constexpr uint32_t kMarkerIndexMask = 0x0000FFFFu;
constexpr uint32_t kMarkerSpotShift = 16;
constexpr uint32_t kMarkerSpotMask = 0xFFu;
constexpr std::size_t kMostResidents = kMarkerSpotMask + 1;   // the spots one marker has (one person each)
static_assert(kMostResidents == kMarkerSpots, "city_brain.h kMarkerSpots is the spots a marker has");
// The first this many residents stand on the spot of their own number at every marker (Impl::takeSpot).
constexpr uint32_t kSpotsByNumber = 8;
// A kerb space in any part of the road a class drives (CityBrain::Impl::spacesFor), not only the car's own.
constexpr uint32_t kAnyTripPart = driving::kNoTripPart - 1;
// The car a test puts in a space (occupyForTest): no car of the households.
constexpr uint32_t kTestCar = brain::kMaxHandle;
// WHO HAS A CAR when it is nobody the brain owns: the player, or a walker a director took over (an OUTSIDER).
constexpr AgentId kOutsider = brain::kNoAgent - 1;
// A PARK VISIT'S SEAT (ADR-0539): a free seat of the park no farther than this from its door, one of the nearest few
// (so a park's visitors do not all take one bench)
constexpr Real kParkSeatReach = 150.0;
constexpr int kParkSeatsWeighed = 4;
// m: a car put part-way along its route this near the space its drive began from was put back at the start (ADR-0518)
constexpr Real kAtStartWithin = 2.0;

constexpr Real kMillis = 1000.0;
// A ROLE'S DAY WITH NOWHERE TO GO, OR NO WAY THERE, tries again after this many hours of the sim's clock (ADR-0491):
// the person stays in the state the table falls back to (home, work) for a quarter of an hour, not a tick.
constexpr double kDayRetryHours = 0.25;
// A FIRM ENTRY PUT OFF (needs.lua keep, ADR-0688) is asked again this much later; a loose end declined at home
// (needs.lua gap) is not asked again sooner than this.
constexpr double kPutOffHours = 1.0;
constexpr double kGapAgainHours = 0.5;
// HOW MUCH ATTENTION A PERSON GETS (ADR-0493; one-brain plan, step 4): near the player (the sim's tier centre) they are
// NEAR -- skills move their body every tick; farther they are FAR -- no skill, their state ends by the brain's clock
// and they are visited only when it is due or an event comes. Raised inside the level's pedPromoteRadius, lowered
// beyond its pedDemoteRadius (the gap between is hysteresis). Each person's distance is looked at once every this
// many ticks, a share of them each tick.
constexpr uint32_t kDetailTurns = 30;
constexpr Real kSecondsPerMinute = 60.0;
// A car an outsider left at a point is put into the kerb lane beside it when the lane is empty from this far behind
// its rear to this far ahead of its front (a body's own room; nobody is waited for: it either fits or it does not).
constexpr Real kLeftRoom = 0.5;
// The events this class posts itself, by the names the data gives them (brain.lua `events`).
const char* const kVehicleGone = "vehicle_gone";
const char* const kPossessed = "possessed";
const char* const kReleased = "released";

// A FEW STEPS OFF THE PATHS for walker `who`, as a person takes them: out to the pavement on `from`'s side of its
// street, along to the pavement level with `to`, and in -- not straight along a front wall or across a corner. The
// pavement is the walkers' own (the verge they keep). The points to walk by, the next first, ending at `to`. (The
// one-agent trip lab's once; the walk skill's alone since that lab was deleted with the old driving, ADR-0459.)
std::vector<engine::Vec2> stepsOffThePaths(const CitySim& sim, int who, engine::Vec2 from, engine::Vec2 to) {
    (void)who;
    const engine::RoadModel* model = sim.roads();
    // (the sidewalk on p's side of the street it fronts: RoadModel::frontageAt, sidewalkBeside)
    auto pavement = [&](engine::Vec2 p) {
        if (!model || !model->built) return p;
        const engine::RoadFrontage f = model->frontageAt(p);
        engine::Vec2 out;
        return f.valid() && model->sidewalkBeside(f, out) ? out : p;
    };
    std::vector<engine::Vec2> steps;
    for (const engine::Vec2 p : {pavement(from), pavement(to), to})
        if ((p - (steps.empty() ? from : steps.back())).length() > 0.5) steps.push_back(p);
    if (steps.empty() || (steps.back() - to).length() > 1e-6) steps.push_back(to);
    return steps;
}

std::string fmt(const char* f, double a) {
    char b[64];
    std::snprintf(b, sizeof(b), f, a);
    return b;
}

Vec2 unit(Vec2 v, Vec2 otherwise) {
    const Real len = v.length();
    return len > engine::kSamePoint ? v * (1.0 / len) : otherwise;
}

}  // namespace

std::vector<engine::KerbSpaceNear> kerbSpacesOffered(const engine::RoadModel& model, const engine::RoadFrontage& f, Real reach,
                                                     std::size_t lookedAt, const std::function<bool(const engine::KerbSpace&)>& keep) {
    std::vector<engine::KerbSpaceNear> out;
    if (!f.street.valid()) return out;
    engine::KerbSpacePose pose;
    for (const engine::KerbSpaceNear& found : model.kerbSpacesNear(f, reach, lookedAt))
        if (model.kerbSpacePose(found.space, pose) && (!keep || keep(found.space))) out.push_back(found);
    return out;
}

// ---- Everything the residents need, in one place ---------------------------------------------------------------------

struct CityBrain::Impl {
    explicit Impl(CitySim& s) : sim(s) {}

    CitySim& sim;
    engine::World* ecs = nullptr;   // the engine's entities, the households' cars among them (ADR-0444; city_car.h)
    const engine::RoadModel* model = nullptr;
    driving::Driving* d = nullptr;
    TravelCatalog travel;
    // EVERY PERSON'S METERS AND TRAITS (needs.lua, ADR-0679): kept lazily, settled when what they do changes
    citysim::Needs needs;
#ifdef RT_ENABLE_SCRIPTING
    // HOW THEY WEIGH A CHOICE (needs.lua `score`, ADR-0680), in its own VM, on this thread only
    engine::NeedsScore score;
    bool scoreFailed = false;   // (a Lua error is told once)
#endif
    // The weigher the one chooser (CitySim::chooseActivity) asks, for one person: their meters through needs.lua
    struct Scorer final : ActivityScorer {
        Impl& im;
        AgentId who;
        bool weighing = true;   // (false: the plain weighing -- at load, before anyone's meters are begun)
        Scorer(Impl& i, AgentId w) : im(i), who(w) {}
        void score(const Agent& a, const std::string& want, const std::vector<int>& rows, std::vector<double>& weights) const override {
            im.weigh(who, a, want, rows, weights);
        }
        bool weighs() const override { return weighing && who < im.needs.people(); }
        // (a place they left lately, needs.lua choosing.place_again_after: not again so soon -- ADR-0725)
        bool leftLately(const Agent&, PlaceId place) const override {
            if (place == kNoPlace) return false;
            const int since = im.minutesSinceLeft(who, [this, place](uint64_t v) {
                const uint32_t m = visitMarker(v);
                return m < im.markers.size() && im.markers[m].place == place;
            });
            return since >= 0 && since < im.placeAgainAfter;
        }
        // (out of their part of the walks only by their household's car: on foot, a board, a bike, a bus stop's walk,
        // they stay in it -- ADR-0696)
        bool leavesPart(const Agent&) const override {
            const Person& p = im.people[who];
            return p.drives && p.household >= 0 && !im.households[static_cast<std::size_t>(p.household)].cars.empty();
        }
    };
    void weigh(AgentId who, const Agent& a, const std::string& want, const std::vector<int>& rows, std::vector<double>& weights);
#ifdef RT_ENABLE_SCRIPTING
    // needs.lua's `person` for them now (their meters, marks and traits)
    engine::NeedsScore::Person needsPerson(AgentId who, const Agent& a, const std::string& want) const;
#endif
    // THE AGENDA'S TWO CHOICES (ADR-0688): do they keep this firm entry now (needs.lua keep, rolled per person and
    // hour), and which meter's loose end at home do they go out for ("": none; needs.lua gap)?
    bool keepsFirm(AgentId who, const Agent& a, const GoalState& s);
    std::string looseEnd(AgentId who, const Agent& a, Real freeHours);
    // ARRIVED AT A STOP (ADR-0680): what its activity refills (activities.lua `refills`) is added to their meters
    void refill(AgentId who, int activity);
    brain::BehaviourSet behaviours;
    brain::BrainTable table;
    // the intents a day's trip to a seat, a group or a park wants (brain.lua; -1: the table has none, ADR-0512)
    int spotIntent = -1, groupIntent = -1, outsideIntent = -1;
    std::vector<BrainMarker> markers;
    std::unique_ptr<brain::RoadPlaces> spaces;
    // THE HOUSES' DRIVEWAYS (ADR-0731): each marker's house's driveway (an index in the model's), -1 none; and back
    std::vector<int> drivewayOfMarker, markerOfDriveway;
    std::vector<uint8_t> garageDoorUp;   // by driveway: its garage's door is up (CityBrainSystem moves the doors)
    bool doorUp(const engine::ModelDriveway& d) const {
        if (d.garage <= 0) return true;
        const std::size_t i = static_cast<std::size_t>(&d - model->driveways.data());
        return i < garageDoorUp.size() && garageDoorUp[i] != 0;
    }
    std::vector<Vec2> points;   // where a car was left in a lane, by the low bits of a point place
    brain::EventId vehicleGone = brain::kNoId, possessed = brain::kNoId, released = brain::kNoId;

    // THE CARS, each one entity of the World (city_car.h), and everything about a car is on it (ADR-0455): its pose,
    // body, household, driver and whether the player has it, while the driving has it its CityCarOnLane, and the
    // brain's own keeping of it (CityCarKept: where it stands, who has it, what it is doing between its space and the
    // lane). A car's CarRef and its id in the driving are both its number (CityCarBody::id). Kept here are only the
    // entities, in the order they were made (the order every walk over the cars takes), and the first one's number:
    // the household cars are numbered in a row (start), so the car of a number is found at once (car), never by a walk.
    using CarPhase = CityCarPhase;
    using Car = engine::Entity;
    std::vector<Car> cars;
    std::set<uint32_t> manoeuvring;   // the cars turning in or backing out, by number (setPhase keeps it)
    uint32_t firstCar = 0;
    // kerb space (place id) -> the car in it: CityCarKept::standing seen from the space, written only by standIn and
    // leaveSpace (ADR-0746; and occupyForTest's phantom car)
    std::map<uint32_t, uint32_t> occupant;
    std::map<AgentId, uint32_t> held;        // person -> the kerb space (place id) held for them
    // ...and by space, how many hold it: whether a space is free is one look, not a walk over everyone's hold (a plan
    // asks it of space after space near its door: ADR-0677). Changed only through hold / unhold, beside `held`.
    std::unordered_map<uint32_t, uint32_t> holders;
    void hold(AgentId who, uint32_t space) {
        unhold(who);
        held[who] = space;
        ++holders[space];
    }
    void unhold(AgentId who) {
        const std::map<AgentId, uint32_t>::iterator h = held.find(who);
        if (h == held.end()) return;
        const std::unordered_map<uint32_t, uint32_t>::iterator n = holders.find(h->second);
        if (n != holders.end() && --n->second == 0) holders.erase(n);
        held.erase(h);
    }
    // Does anyone but `who` hold `space`?
    bool heldByAnother(uint32_t space, AgentId who) const {
        const std::unordered_map<uint32_t, uint32_t>::const_iterator n = holders.find(space);
        if (n == holders.end()) return false;
        const std::map<AgentId, uint32_t>::const_iterator mine = held.find(who);
        return n->second > (mine != held.end() && mine->second == space ? 1u : 0u);
    }

    // THE HOUSEHOLDS: who lives together, and the cars they share (by CarRef id).
    struct Household {
        std::string name;
        std::vector<AgentId> members;
        std::vector<uint32_t> cars;
    };
    std::vector<Household> households;

    // THE PEOPLE the machine has, by its ids.
    enum class WalkPhase : uint8_t { None, Routed, Straight };
    // One stop of a day: a marker, and how long they stay.
    struct Stop {
        PlaceRef place;
        BrainTime dwell = 0;
    };
    struct Person {
        std::string lastChoice;   // their last choice told in a line (CitySim::chooseActivity, ADR-0680): brain?
        int agent = -1;
        std::string name;
        int household = -1;
        bool drives = true;   // false: their household's cars are not theirs to take (CityResident::drives)
        WalkPhase walk = WalkPhase::None;
        brain::WayId way = brain::kNoId;
        PlaceRef leftCarIn;   // the space they last got out of a car in, until their next walk sets off from it
        Vec2 target;
        std::vector<Vec2> steps;
        // THEIR DAY: the markers they go round, and how long they stay at each.
        std::vector<Stop> day;
        bool dayOn = false;
        int dayAt = -1;   // the stop they are at or going to (-1: not set out yet)
        // ...or THEIR ROLE'S DAY (ADR-0491): their agent's goal state on the sim's clock, the marker its trip goes to
        // (-1: not set out), and the venue it is for (-1: none)
        bool roleDay = false;
        int homeMarker = -1;
        int atMarker = -1;    // the marker their day last brought them to (home at the start)
        int dayMarker = -1;
        int dayVenue = -1;
        double dayRetryAt = 0;   // (the sim's total hours) after a NoRoute, nothing fires before this
        // ASLEEP IN A REST (ADR-0496): nothing can happen in their day before dayWakeAt (the sim's total hours), so it is
        // not read until then; daySleptAt is when they went under (their time in the state is caught up on waking)
        bool dayAsleep = false;
        double dayWakeAt = 0, daySleptAt = 0;
        // THE ATTENTION THEY GET (ADR-0493): the level they are stepped at, and when a far person is next due
        brain::Detail level = brain::Detail::Near;
        bool unseen = false;   // in a state they are out of sight in (showBody)
        bool waitingToSetOut = false;   // in the machine's planning queue (ADR-0529)
        int8_t looseEnd = -1;           // the meter their loose end is for (needs.lua gap; ADR-0688), -1: none
        double gapAskedAt = -1e9;       // (the sim's total hours) when a loose end was last asked about and declined
        uint64_t setOutTick = 0;        // the brain tick their day last began a trip (not read again that tick)
        BrainTime farWalkSince = brain::kNever;   // the walk whose route the crowd draws them along (farWalkDrawn)
        // THE PLACES THEY FOUND NO WAY TO (tickChoice, ADR-0754), each with the facts it was found under -- the day, the
        // place they set out from, the car they had -- and the place of its kind they go to instead. A refusal holds
        // only while all three facts do; any one changed and the place is tried again.
        struct NoWay {
            uint32_t marker = 0;
            int instead = -1;
            int64_t day = 0;
            int32_t fromX = 0, fromZ = 0;
            uint32_t car = 0;
        };
        std::vector<NoWay> noWay;
        brain::IntentKind intentKind = 0;
        bool heldByDirector = false;          // a director moves them (the brain's `possessed` state)
        std::string reason;                   // why their last plan was chosen, or why there was none
        std::vector<brain::Transition> trace; // the states they entered, the last kTraceKept at least (shareOutTrace)
    };
    std::vector<Person> people;
    int watched = -1;   // the resident the camera follows: always near (setWatched)
    int placeAgainAfter = 180;   // minutes before a place left is chosen again (needs.lua choosing.place_again_after)
    // WHERE EACH PERSON HAS BEEN (ADR-0723, ADR-0725): their last kVisitsKept visits, 8 bytes each, kept beside the
    // people (never read by the sim's step: by brain? and by their choosing), oldest overwritten first. A visit packs:
    // the marker (16 bits), the sim minute they arrived (20: the clock unwrapped, two years before it wraps), the
    // minutes they stayed (12; kVisitOpen while they are still there), the way they came (4; kVisitNoWay: put there)
    // and the activities.lua row they did there (8; kVisitNoRow: none). A place that is no marker (a kerb space, a stop)
    // or a marker that is no place (a point on the streets) is not a visit.
    static constexpr std::size_t kVisitsKept = 8;
    static constexpr uint64_t kVisitOpen = 0xFFF, kVisitNoWay = 0xF, kVisitNoRow = 0xFF, kVisitClock = 0xFFFFF;
    std::vector<std::array<uint64_t, kVisitsKept>> visits;   // per person
    std::vector<uint8_t> visitCount;                          // per person: visits recorded (wraps within the ring's period)
    static uint64_t packVisit(uint32_t marker, uint32_t arrived, uint64_t stay, uint64_t way, uint64_t row) {
        return uint64_t(marker & 0xFFFFu) | (uint64_t(arrived & kVisitClock) << 16) | ((stay & 0xFFFu) << 36) |
               ((way & 0xFu) << 48) | ((row & 0xFFu) << 52);
    }
    static uint32_t visitMarker(uint64_t v) { return static_cast<uint32_t>(v & 0xFFFFu); }
    static uint32_t visitArrived(uint64_t v) { return static_cast<uint32_t>((v >> 16) & kVisitClock); }
    static uint32_t visitStay(uint64_t v) { return static_cast<uint32_t>((v >> 36) & 0xFFFu); }
    static uint32_t visitWay(uint64_t v) { return static_cast<uint32_t>((v >> 48) & 0xFu); }
    static uint32_t visitRow(uint64_t v) { return static_cast<uint32_t>((v >> 52) & 0xFFu); }
    // the sim's minute, unwrapped (clockTotalHours_), as a visit keeps it
    uint32_t simMinute() const {
        return static_cast<uint32_t>(static_cast<uint64_t>(std::max(0.0, static_cast<double>(sim.clockTotalHours_) * 60.0)) & kVisitClock);
    }
    // minutes from a kept sim minute to now (the clock's wrap allowed for)
    uint32_t minutesSince(uint32_t kept) const { return (simMinute() - kept) & kVisitClock; }
    // the minute of the day a kept sim minute was (for brain?)
    uint32_t minuteOfDay(uint32_t kept) const {
        const double nowOfDay = std::fmod(static_cast<double>(sim.clockHours_) * 60.0 + 1440.0, 1440.0);
        return static_cast<uint32_t>(std::fmod(nowOfDay - minutesSince(kept) + 1440.0 * 1000, 1440.0));
    }
    // (the marker a place handle names, or -1: a place that is no marker, or a marker that is no place -- a bare
    // point on the streets a stroll passes by)
    int markerOfPlace(PlaceRef place) const {
        if (!place.valid() || (place.id & 0xFF000000u) != kMarkerTag) return -1;
        const uint32_t m = place.id & 0xFFFFu;
        if (m >= markers.size() || markers[m].place == kNoPlace) return -1;
        return static_cast<int>(m);
    }
    uint64_t* openVisit(AgentId who) {
        if (who >= visits.size() || visitCount[who] == 0) return nullptr;
        uint64_t& last = visits[who][(visitCount[who] - 1u) % kVisitsKept];
        return visitStay(last) == kVisitOpen ? &last : nullptr;
    }
    void noteArrived(AgentId who, PlaceRef place, brain::WayId way) {
        const int marker = markerOfPlace(place);
        if (marker < 0) return;
        if (visits.size() <= who) {
            visits.resize(static_cast<std::size_t>(who) + 1);
            visitCount.resize(static_cast<std::size_t>(who) + 1, 0);
        }
        // (arriving where the last visit, still open, already is: the same visit)
        if (const uint64_t* last = openVisit(who); last && visitMarker(*last) == static_cast<uint32_t>(marker)) return;
        uint8_t& n = visitCount[who];
        visits[who][n % kVisitsKept] = packVisit(static_cast<uint32_t>(marker), simMinute(), kVisitOpen,
                                                 way == brain::kNoId ? kVisitNoWay : uint64_t(way), kVisitNoRow);
        n = static_cast<uint8_t>(n == 255 ? kVisitsKept : n + 1);
    }
    // ...the activity they do there (the day's arrival, once the visit is begun: brain::World::arrived comes first)
    void noteActivity(AgentId who, int marker, int row) {
        uint64_t* last = openVisit(who);
        if (!last || row < 0 || row >= static_cast<int>(kVisitNoRow) || visitMarker(*last) != static_cast<uint32_t>(marker)) return;
        *last = packVisit(visitMarker(*last), visitArrived(*last), kVisitOpen, visitWay(*last), static_cast<uint64_t>(row));
    }
    void noteSetOff(AgentId who, PlaceRef from) {
        const int marker = markerOfPlace(from);
        uint64_t* last = openVisit(who);
        if (marker < 0 || !last || visitMarker(*last) != static_cast<uint32_t>(marker)) return;
        const uint32_t stay = std::min<uint32_t>(minutesSince(visitArrived(*last)), kVisitOpen - 1);
        *last = packVisit(visitMarker(*last), visitArrived(*last), stay, visitWay(*last), visitRow(*last));
    }
    // MINUTES SINCE THEY LEFT a place or an activity (ADR-0725; 0: there now; -1: not in what is kept)
    int minutesSinceLeft(AgentId who, const std::function<bool(uint64_t)>& match) const {
        if (who >= visits.size()) return -1;
        const uint32_t n = visitCount[who], kept = std::min<uint32_t>(n, kVisitsKept);
        for (uint32_t k = n; k > n - kept; --k) {
            const uint64_t v = visits[who][(k - 1u) % kVisitsKept];
            if (!match(v)) continue;
            if (visitStay(v) == kVisitOpen) return 0;
            const uint32_t since = minutesSince(visitArrived(v));
            return static_cast<int>(since > visitStay(v) ? since - visitStay(v) : 0);
        }
        return -1;
    }
    CityBrain::PlanWatch planWatch;   // (a study's: watchPlans)

    CityBrainCounts counts;
    mutable CityBrainCost cost;   // (mutable: a const question -- which spaces are near -- times itself too)
    std::map<std::string, uint32_t> noWayWhy;   // plans that found no way, by why (the error up to its first number)
    std::vector<brain::Transition> traceAll;   // the machine's, shared out to each person's own after every tick

    // (made in start, in this order; the machine last)
    struct CityWorld;
    struct CityWalking;
    struct HouseholdDriving;
    struct FrontPoints;
    struct NotingPlanner;
    std::unique_ptr<CityWorld> world;
    std::unique_ptr<NotingPlanner> planner;
    std::unique_ptr<FrontPoints> fronts;
    std::unique_ptr<brain::LaneDrivingSkill> skill;
    std::unique_ptr<brain::LaneRoom> room;   // whether a lane is clear to pull out into
    std::unique_ptr<CityWalking> walk;
    struct CityRiding;
    std::unique_ptr<CityRiding> ride;
    std::unique_ptr<HouseholdDriving> drive;
    std::unique_ptr<brain::Machine> machine;

    // ---- the sim's own things -----------------------------------------------------------------------------------------
    Agent& agentOf(AgentId who) { return sim.agents_[static_cast<std::size_t>(people[who].agent)]; }
    const Agent& agentOf(AgentId who) const { return sim.agents_[static_cast<std::size_t>(people[who].agent)]; }
    // The household car numbered `ref` (not valid: none, or the car a test put in a space).
    Car car(CarRef ref) const {
        if (!ref.valid() || ref.id < firstCar || ref.id - firstCar >= cars.size()) return Car{};
        return cars[ref.id - firstCar];
    }
    Car carNumbered(int number) const {
        CarRef ref;
        if (number >= 0) ref.id = static_cast<uint32_t>(number);
        return car(ref);
    }
    // ---- the car's own components (city_car.h): every question about the car asks them -----------------------------
    engine::Transform& poseOf(Car c) const { return *ecs->get<engine::Transform>(c); }
    const CityCarBody& bodyOf(Car c) const { return *ecs->get<CityCarBody>(c); }
    CityCarLink& linkOf(Car c) const { return *ecs->get<CityCarLink>(c); }
    // A CAR'S SEATS in the spot book (ADR-0578): the car is the group, the driver's seat its spot 0
    static engine::SpotKey driverSpot(Car c) { return engine::SpotKey{engine::SpotGroup{c, 0}, 0}; }
    CityCarKept& keptOf(Car c) const { return *ecs->get<CityCarKept>(c); }
    uint32_t numberOf(Car c) const { return bodyOf(c).id; }
    Vec2 carPos(Car c) const { return carPosition(poseOf(c)); }
    Vec2 carFacing(Car c) const { return carHeading(poseOf(c)); }
    driving::CarId idOf(Car c) const { return driving::CarId(numberOf(c)); }
    // Its holder, a resident, is in it: at its wheel.
    bool aboard(Car c) const {
        const AgentId h = keptOf(c).heldBy;
        return h < people.size() && linkOf(c).driver >= 0 && linkOf(c).driver == people[h].agent;
    }
    // Is it on the driving's road?
    bool onRoad(Car c) const { return d->car(idOf(c)) != nullptr; }
    // A WRECK (sitting 7): it stands where it crashed until the driving clears it, nobody's to take (ADR-0748)
    bool wreck(Car c) const { return d && d->isWreck(idOf(c)); }
    // HOW FAR FROM `at` THE DRIVING HAS THE CAR'S MIDDLE (it is on the road): where a car is handed between its kerb
    // space and the driving, the two should agree (CityBrainCounts::worstKerbHandOver).
    Real awayFromDriving(Car c, Vec2 at) const {
        const driving::Car* on = d->car(idOf(c));
        if (!on) return 0;
        const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *on);
        const Vec3 mid = (pose.front + pose.rear) * 0.5;
        return (Vec2(mid.x, mid.z) - at).length();
    }
    // ITS LANE COMPONENT FOLLOWS THE DRIVING: added when the driving has just been given the car, taken away when the
    // driving no longer has it. Called after every placeCar and removeCar.
    void syncLane(Car c) {
        const bool has = ecs->has<CityCarOnLane>(c);
        if (onRoad(c) && !has) {
            CityCarOnLane lane;
            lane.car = idOf(c);
            lane.roadYFrom = lane.roadY = poseOf(c).position.y;
            ecs->add<CityCarOnLane>(c, lane);
        } else if (!onRoad(c) && has) {
            ecs->remove<CityCarOnLane>(c);
        }
    }
    // A PERSON IN A CAR IS WHERE THE CAR IS (#296, ADR-0445): whoever sits at a car's wheel has their own place and
    // heading set to the car's. One way: the car is the authority and nothing is written back. Called at the end of
    // every tick (after the driving and the slides between space and lane) and when they get in.
    void followCars() {
        for (const Car c : cars) {
            const int agent = linkOf(c).driver;
            // (a car of the near tier is a Vehicle its driver still drives, its Transform physics': followed too;
            // ADR-0448. One the player has is not the household's to follow.)
            if (agent < 0 || linkOf(c).away) continue;
            Agent& a = sim.agents_[static_cast<std::size_t>(agent)];
            a.pos = carPos(c);
            a.heading = carFacing(c);
        }
    }
    // THE BUS AND RAIL LINES AS THE PLANNER PRICES THEM (ADR-0484; step 4f): the sim's (CitySim::transit). A stop handle
    // names a line of it and a stop on that line.
    const TransitTimetable& transit() const { return sim.transit_; }
    bool stopKnown(PlaceRef p) const {
        return isStop(p) && stopLine(p) < transit().lines.size() && stopIndex(p) < transit().lines[stopLine(p)].stops.size();
    }
    static bool isStop(PlaceRef p) { return p.valid() && (p.id & kKindMask) == kStopTag; }
    static PlaceRef stopRef(uint32_t line, uint32_t stop) {
        PlaceRef p;
        p.id = kStopTag | (line << kStopLineShift) | (stop & kStopIndexMask);
        return p;
    }
    static uint32_t stopLine(PlaceRef p) { return (p.id & ~kKindMask) >> kStopLineShift; }
    static uint32_t stopIndex(PlaceRef p) { return p.id & kStopIndexMask; }
    // THE RIDERS' REPORTS (ADR-0484): the sim's riders (city_buses.h) say who of the brain's people got on and off; each
    // is posted to them as `boarded` or `alighted`
    void tickRides();
    bool isPerson(int who) const { return who >= 0 && static_cast<std::size_t>(who) < people.size(); }
    // WHO IS WHO, indexed (the island's 100k+ people: a search of everyone per question was 10^10 at the start)
    std::unordered_map<std::string, int> personByName;
    std::vector<int> personByAgent;   // the sim agent's person (-1: none)
    int personOfAgent(int agent) const {
        return agent >= 0 && static_cast<std::size_t>(agent) < personByAgent.size() ? personByAgent[static_cast<std::size_t>(agent)] : -1;
    }
    BrainTime now() const { return static_cast<BrainTime>(std::llround(sim.simSeconds_ * kMillis)); }
    Real lengthOf(Car c) const { return d->vehicleClasses().at(bodyOf(c).vehicleClass).length; }
    // how a car manoeuvres off the lanes (people.lua brain.parking.manoeuvre, ADR-0752)
    const BrainPeopleRules::Manoeuvre& manoeuvre() const { return sim.people().brain.manoeuvre; }
    // anyone out on foot within `r` of `p` (not indoors, not in a car)
    bool walkerNear(Vec2 p, Real r) const {
        std::vector<int> near;
        sim.grid_.query(p, r, near);
        for (const int i : near) {
            const Agent& a = sim.agents_[static_cast<std::size_t>(i)];
            if (!a.indoors && a.inCar < 0 && (a.pos - p).length() < r) return true;
        }
        return false;
    }

    // ---- places -------------------------------------------------------------------------------------------------------
    static bool isMarker(PlaceRef p) { return p.valid() && (p.id & kKindMask) == kMarkerTag; }
    static bool isPoint(PlaceRef p) { return p.valid() && (p.id & kKindMask) == kPointTag; }
    static uint32_t markerIndex(PlaceRef p) { return p.id & kMarkerIndexMask; }
    static uint32_t markerSpot(PlaceRef p) { return (p.id >> kMarkerSpotShift) & kMarkerSpotMask; }
    bool isSpace(PlaceRef p) const { return spaces && spaces->owns(p); }
    // EACH PERSON'S SPOT AT A MARKER (ADR-0446), given once per person and marker, the first time they use it (the
    // level's residents in order, each their home and then their day's stops; later, whoever is sent there). The
    // first kSpotsByNumber residents take the spot of their own number, as ADR-0443 laid them out (the first resident
    // on the marker's own spot, the second kStandApart one way, the third the other way); everyone else, or one whose
    // numbered spot is taken, the lowest spot nobody has. (Every resident's own number put the two-hundredth 90 m along
    // the street from their marker.)
    std::map<std::pair<int, AgentId>, uint32_t> spotOf;
    std::vector<std::vector<uint8_t>> spotsTaken;   // per marker, per spot number
    std::vector<uint32_t> spotsShared;              // per marker, the people given a spot someone else has
    // THE MARKERS BY NAME, and the city's places (a role's day makes a place's marker the first time it goes there)
    std::unordered_map<std::string, int> markerByName;
    const PlaceMap* places = nullptr;
    // A MARKER from a level's statement, resolved against the road model: its index (the one there already by that
    // name), or -1 when no street or no sidewalk is beside it.
    int addMarker(const engine::CityMarker& spec);
    int markerForPlace(PlaceId id);
    int markerForNode(int node);
    // Their spot there: the one given, or (none given yet) the one they would be given now. MORE PEOPLE THAN SPOTS (a
    // tower's residents at its door, ADR-0493): everyone past the last free spot shares one, in turn (spotsShared counts
    // them). They are indoors there, out of sight; only when two are outside at once do they stand on one spot.
    uint32_t spotFor(int index, AgentId who) const {
        const std::map<std::pair<int, AgentId>, uint32_t>::const_iterator it = spotOf.find({index, who});
        if (it != spotOf.end()) return it->second;
        const bool known = index >= 0 && static_cast<std::size_t>(index) < spotsTaken.size();
        static const std::vector<uint8_t> kNone;
        const std::vector<uint8_t>& taken = known ? spotsTaken[static_cast<std::size_t>(index)] : kNone;
        const auto isFree = [&](uint32_t s) { return s >= taken.size() || !taken[s]; };
        uint32_t spot = who < kSpotsByNumber && isFree(who) ? static_cast<uint32_t>(who) : 0;
        while (spot < kMostResidents && !isFree(spot)) ++spot;
        if (spot < kMostResidents) return spot;
        const uint32_t shared = known && static_cast<std::size_t>(index) < spotsShared.size() ? spotsShared[static_cast<std::size_t>(index)] : 0;
        return shared % static_cast<uint32_t>(kMostResidents);
    }
    void takeSpot(int index, AgentId who) {
        engine::sim_phase::guard("takeSpot");
        if (index < 0 || index >= static_cast<int>(markers.size()) || spotOf.count({index, who}) > 0) return;
        const uint32_t spot = spotFor(index, who);
        if (spotsTaken.size() < markers.size()) spotsTaken.resize(markers.size());
        if (spotsShared.size() < markers.size()) spotsShared.resize(markers.size(), 0);
        std::vector<uint8_t>& taken = spotsTaken[static_cast<std::size_t>(index)];
        if (spot >= taken.size()) taken.resize(spot + 1, 0);
        if (taken[spot]) ++spotsShared[static_cast<std::size_t>(index)];
        taken[spot] = 1;
        spotOf[{index, who}] = spot;
    }
    // The marker `index` as the place `who` wants to be at: their own spot at it (takeSpot first). Not valid: no such
    // marker, or more people use it than a handle has spots for.
    PlaceRef markerPlace(int index, AgentId who) const {
        PlaceRef p;
        const uint32_t spot = spotFor(index, who);
        if (index >= 0 && index < static_cast<int>(markers.size()) && spot < kMostResidents)
            p.id = kMarkerTag | (spot << kMarkerSpotShift) | static_cast<uint32_t>(index);
        return p;
    }
    // WHERE THE PERSON WITH SPOT NUMBER `spot` STANDS AT A MARKER: the first on the marker's own spot, the rest
    // kStandApart apart along the sidewalk, to one side and the other in turn -- ON THE MARKER'S OWN SIDEWALK (ADR-0571):
    // stepped along its street's spine and stood on the sidewalk there, folded back where the street ends. A straight
    // line of 50 people from a big block's door ran past the street's end, into the junction, and a walk from there
    // joined the walks somewhere cut off: every trip its people made from home found no way.
    Vec2 spotAt(const BrainMarker& m, uint32_t spot) const {
        const Real steps = static_cast<Real>((spot + 1) / 2) * (spot % 2 == 1 ? Real(1) : Real(-1));
        if (spot > 0 && model && m.frontage.valid() && m.frontage.street.valid() &&
            m.frontage.street.index < model->streets.size()) {
            const engine::ModelStreet& st = model->streets[m.frontage.street.index];
            const Real lo = st.from + kStandApart, hi = st.to - kStandApart;
            Real at = m.frontage.station + steps * kStandApart;
            if (hi > lo) {
                // (folded back and forth between the street's ends: past one end, back the way it came)
                const Real span = hi - lo, period = 2 * span;
                Real x = std::fmod(at - lo, period);
                if (x < 0) x += period;
                at = lo + (x <= span ? x : period - x);
            } else {
                at = Real(0.5) * (st.from + st.to);
            }
            Vec2 on;
            if (model->sidewalkBeside(model->frontageOn(m.frontage.street, at, m.frontage.dir), on)) return on;
        }
        const Vec2 along = engine::perp(unit(m.stand - m.frontage.on, Vec2(1, 0)));
        return m.stand + along * (steps * kStandApart);
    }
    PlaceRef pointPlace(Vec2 at) {
        PlaceRef p;
        points.push_back(at);
        p.id = kPointTag | static_cast<uint32_t>(points.size() - 1);
        return p;
    }
    bool positionOf(PlaceRef place, Vec2& out) const {
        if (isMarker(place)) {
            if (markerIndex(place) >= markers.size()) return false;
            out = spotAt(markers[markerIndex(place)], markerSpot(place));
            return true;
        }
        if (isSpace(place)) return spaces->positionOf(place, out);
        if (isPoint(place) && (place.id & ~kKindMask) < points.size()) {
            out = points[place.id & ~kKindMask];
            return true;
        }
        if (stopKnown(place)) {
            out = transit().lines[stopLine(place)].stops[stopIndex(place)].wait;
            return true;
        }
        return false;
    }
    // WHAT A PLACE IS, in words: its own name when it has one, its kind (places.lua), and the street its door is on
    // ("Mele Coffee, a cafe on Dogwood St"). Empty: not one of the city's places.
    std::string placeTitle(PlaceId id) const {
        if (!places || id == kNoPlace || id >= static_cast<PlaceId>(places->size())) return std::string();
        const Place& p = (*places)[id];
        const PlaceKindCatalog& kinds = sim.placeKinds();
        std::string kind = p.kind >= 0 && p.kind < static_cast<int>(kinds.kinds.size())
                               ? (kinds.kinds[static_cast<std::size_t>(p.kind)].said.empty() ? kinds.kinds[static_cast<std::size_t>(p.kind)].name
                                                                                              : kinds.kinds[static_cast<std::size_t>(p.kind)].said)
                               : std::string(placeTypeName(p.type));
        std::replace(kind.begin(), kind.end(), '_', ' ');
        const bool vowel = !kind.empty() && std::string("aeiou").find(kind[0]) != std::string::npos;
        std::string s = (p.name.empty() ? std::string() : p.name + ", ") + (vowel ? "an " : "a ") + kind;
        const std::string street = model ? engine::streetNameNear(*model, p.entrance) : std::string();
        if (!street.empty()) s += " on " + street;
        return s;
    }
    std::string placeName(PlaceRef place) const {
        if (isMarker(place) && markerIndex(place) < markers.size()) {
            const BrainMarker& m = markers[markerIndex(place)];
            const std::string title = placeTitle(m.place);
            return title.empty() ? m.name : m.name + " (" + title + ")";
        }
        if (stopKnown(place)) {
            const TransitTimetable::Line& tl = transit().lines[stopLine(place)];
            if (const Riders* r = sim.ridersOf(stopLine(place)))
                if (std::string name = r->stopName(tl.source, stopIndex(place)); !name.empty()) return name;
        }
        engine::KerbSpace space;
        if (isSpace(place) && spaces->spaceOf(place, space)) return "space " + model->kerbSpaceName(space);
        if (const int dw = drivewayIndex(place); dw >= 0) return "space " + engine::drivewayName(dw);
        Vec2 at;
        if (positionOf(place, at)) return "the point " + fmt("%.1f", at.x) + " " + fmt("%.1f", at.y);
        return "place " + std::to_string(place.id);
    }
    // Where a car in a space stands and faces, and which way its kerb lies (unit, across the road).
    bool spacePose(PlaceRef place, engine::KerbSpacePose& pose, Vec2& kerbward, engine::KerbSpace* spaceOut = nullptr) const {
        if (const engine::ModelDriveway* d = drivewayOf(place)) {   // (a car in a driveway: nose in; its door side the strip's)
            pose.at = d->stall;
            pose.facing = d->inward;
            kerbward = engine::rightOf(d->inward);
            if (spaceOut) *spaceOut = engine::KerbSpace();
            return true;
        }
        engine::KerbSpace space;
        if (!isSpace(place) || !spaces->spaceOf(place, space) || !model->kerbSpacePose(space, pose)) return false;
        const engine::KerbLanePlace lane = model->kerbLaneBeside(space);
        kerbward = lane.valid() ? unit(pose.at - lane.at, engine::rightOf(pose.facing)) : engine::rightOf(pose.facing);
        if (spaceOut) *spaceOut = space;
        return true;
    }
    // Where a person stands beside a car in a space, on the kerb side: to get in, and after getting out.
    bool doorPoint(PlaceRef place, Vec2& out) const {
        engine::KerbSpacePose pose;
        Vec2 kerbward;
        engine::KerbSpace space;
        if (!spacePose(place, pose, kerbward, &space)) return false;
        if (const engine::ModelDriveway* d = drivewayOf(place)) {   // (beside it on the driveway)
            out = pose.at + kerbward * (Real(0.9) + kDoorStandOff * Real(0.5));
            (void)d;
            return true;
        }
        out = pose.at + kerbward * (space.width * Real(0.5) + kDoorStandOff);
        return true;
    }
    // THE KERB SIDE OF A POINT ON THE ROAD: the middle of the sidewalk beside the road nearest it, level with it. Where
    // a person stands to get into a car left in a lane, and where one put out of a car is stood. False: no sidewalk.
    bool kerbSideOf(Vec2 at, Vec2& out) const {
        const engine::RoadFrontage frontage = model->frontageAt(at);
        return frontage.valid() && model->sidewalkBeside(frontage, out);
    }
    // Where a walk to `place` ends.
    bool walkTarget(PlaceRef place, Vec2& out) const {
        if (doorPoint(place, out)) return true;
        Vec2 at;
        if (!positionOf(place, at)) return false;
        if (!isPoint(place) || !kerbSideOf(at, out)) out = at;
        return true;
    }
    // A KERB SPACE A CAR OF CLASS `cls` CAN DRIVE AWAY FROM AND BACK TO (ADR-0446): the kerb lane beside it lies in
    // a part of the road the class can drive (driving/trip_places.h: every lane of a part reaches every other) of at
    // least kSmallestTripPart lanes. A space beside a road that just ends at the lab's open edge, or one the class's
    // routes cannot get out of, is one a car parked in is stuck in, or a trip from it has no route and the car is left
    // standing in the lane.
    // EVERY SUCH PART, not the largest alone (ADR-0563): a town whose roads are a part of their own (the island's
    // Weyby, cut off from the rest by turns no car fits, #352) has its households' cars too, and a car is parked and
    // driven within the part it is in (partOfCar): a trip to another part is no trip by car.
    // (worked out for every class when the brain starts, from the driving's own parts, Driving::classParts: plans are
    // priced at once on several threads (ADR-0560), and a decide writes nothing shared, a cache included)
    std::vector<driving::TripPlaces> placesOfClass;
    void workOutDrivableParts() {
        placesOfClass.clear();
        if (!drivableSpacesOnly || !d || !d->roads()) return;
        for (std::size_t cls = 0; cls < d->vehicleClasses().size(); ++cls)
            placesOfClass.push_back(driving::findTripPlaces(*d->roads(), d->routeClass(static_cast<uint32_t>(cls)),
                                                            kKerbLaneEndMargin, kSmallestTripPart,
                                                            d->classParts(static_cast<uint32_t>(cls))));
    }
    // `part`: the part of the class's road the space's kerb lane must be in (kAnyTripPart: any of them)
    // A DRIVEWAY (ADR-0731): the model's, when `space` is one (else null), and its index there
    const engine::ModelDriveway* drivewayOf(PlaceRef space) const { return spaces ? spaces->drivewayOf(space) : nullptr; }
    int drivewayIndex(PlaceRef space) const {
        const engine::ModelDriveway* d = drivewayOf(space);
        return d ? static_cast<int>(d - model->driveways.data()) : -1;
    }
    // ...IS IT THIS CAR'S? A driveway is its house's: a car of the household living there (its first member's home)
    bool drivewayIsFor(PlaceRef space, CarRef ref) const {
        const int dw = drivewayIndex(space);
        if (dw < 0) return true;   // (not a driveway: anyone's)
        if (model->driveways[static_cast<std::size_t>(dw)].shared) return true;   // (a car park's stall: anyone's)
        const Car c = car(ref);
        if (!c.valid()) return false;
        const int h = linkOf(c).household;
        if (h < 0 || static_cast<std::size_t>(h) >= households.size() || households[static_cast<std::size_t>(h)].members.empty()) return false;
        const AgentId first = households[static_cast<std::size_t>(h)].members.front();
        return first < people.size() && people[first].homeMarker >= 0 && people[first].homeMarker == markerOfDriveway[static_cast<std::size_t>(dw)];
    }
    bool drivable(PlaceRef space, uint32_t cls, uint32_t part) const {
        // (UNDER A ROOF, ADR-0740: a garage stall only for a class no taller than its headroom)
        if (const engine::ModelDriveway* dw = drivewayOf(space); dw && d && cls < d->vehicleClasses().size() &&
                                                                 !dw->fits(d->vehicleClasses().at(cls).height))
            return false;
        if (!drivableSpacesOnly) return true;
        if (cls >= placesOfClass.size()) return false;   // (a class the driving does not have)
        driving::PathPoint lane;
        if (!spaces->laneBeside(space, lane)) return false;
        const uint32_t in = placesOfClass[cls].partOf(lane.path);
        return in != driving::kNoTripPart && (part == kAnyTripPart || in == part);
    }
    // THE PART OF THE ROAD A CAR IS IN, for its class (ADR-0563): that of the lane it is on, else of the kerb lane beside
    // the space it stands in; kAnyTripPart where neither is known (an outsider has it, or every space is offered)
    uint32_t partOfCar(CarRef ref) const {
        const Car c = car(ref);
        if (!c.valid() || !drivableSpacesOnly) return kAnyTripPart;
        const uint32_t cls = classOf(ref);
        if (cls >= placesOfClass.size()) return kAnyTripPart;
        if (const driving::Car* on = d->car(idOf(c))) return placesOfClass[cls].partOf(on->path);
        driving::PathPoint lane;
        const PlaceRef standing = keptOf(c).standing;
        if (standing.valid() && spaces->laneBeside(standing, lane)) return placesOfClass[cls].partOf(lane.path);
        return kAnyTripPart;
    }
    // THE LEVEL ASKS FOR IT (citysim.drivableSpacesOnly; brain_crowd does): without it every kerb space is offered, as
    // brain_lab was built and tested (one of its spaces, by `far`, is outside the largest part).
    bool drivableSpacesOnly = false;
    // The driving class a car is driven as (class 0 for a car the brain does not have).
    uint32_t classOf(CarRef ref) const {
        const Car c = car(ref);
        return c.valid() ? bodyOf(c).vehicleClass : 0u;
    }
    // The kerb spaces near a place a car of class `cls` can drive from and to, nearest first on foot: in road part
    // `part` (a car's own, partOfCar; kAnyTripPart: any). Within `reach` m (0: people.lua's parking reach), of the
    // `most` nearest (0: its looked_at).
    std::vector<PlaceRef> spacesFor(PlaceRef door, uint32_t cls, uint32_t part, Real reach = 0, std::size_t most = 0) const {
        engine::RoadFrontage frontage;
        Vec2 at;
        const bool placed = positionOf(door, at);
        const bool marker = isMarker(door) && markerIndex(door) < markers.size();
        if (marker) frontage = markers[markerIndex(door)].frontage;
        else if (placed) frontage = model->frontageAt(at);
        return spacesAt(frontage, at, placed, marker ? static_cast<int>(markerIndex(door)) : -1, cls, part, reach, most);
    }
    // ...near a point that is no place (a car given up where the clock had it, a wreck's tow: standInSpaceNear)
    std::vector<PlaceRef> spacesFor(Vec2 at, uint32_t cls, uint32_t part, Real reach = 0, std::size_t most = 0) const {
        return spacesAt(model->frontageAt(at), at, true, -1, cls, part, reach, most);
    }
    std::vector<PlaceRef> spacesAt(const engine::RoadFrontage& frontage, Vec2 at, bool placed, int marker, uint32_t cls, uint32_t part,
                                   Real reach, std::size_t most) const {
        struct Timer {   // (every search timed, whichever way it returns: CityBrainCost::spaceSearches)
            CityBrainCost::Timed& into;
            std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            ~Timer() { into.add(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()); }
        } timer{cost.spaceSearches};
        std::vector<PlaceRef> out;
        if (!frontage.street.valid()) return out;
        // A HOUSE'S DRIVEWAY first (ADR-0731): offered at its own door; whose it is, spaceFree says
        if (marker >= 0 && static_cast<std::size_t>(marker) < drivewayOfMarker.size())
            if (const int dw = drivewayOfMarker[static_cast<std::size_t>(marker)]; dw >= 0) {
                const PlaceRef place = spaces->placeOfDriveway(static_cast<std::size_t>(dw));
                if (place.valid() && drivable(place, cls, part)) out.push_back(place);
            }
        const BrainPeopleRules& parking = sim.people().brain;
        const Real walk = reach > 0 ? reach : parking.parkingReach;
        const std::size_t looked = most > 0 ? most : static_cast<std::size_t>(parking.parkingLookedAt);
        // then the kerb spaces and the CAR PARKS' STALLS (ADR-0732) within the walk, nearest first on foot: a kerb
        // space by its walk, a stall by its straight distance from the door times people.lua's stall_walk_detour
        const Real detour = parking.stallWalkDetour;
        std::vector<std::pair<Real, PlaceRef>> near;
        for (const engine::KerbSpaceNear& found : kerbSpacesOffered(*model, frontage, walk, looked, [&](const engine::KerbSpace& s) {
                 const PlaceRef place = spaces->placeOf(s);
                 return place.valid() && drivable(place, cls, part);
             }))
            near.emplace_back(found.distance, spaces->placeOf(found.space));
        if (placed) {
            std::size_t stalls = 0;
            for (const int dw : model->sharedStallsNear(at, walk / detour)) {
                const PlaceRef place = spaces->placeOfDriveway(static_cast<std::size_t>(dw));
                if (!place.valid() || !drivable(place, cls, part)) continue;
                near.emplace_back((model->driveways[static_cast<std::size_t>(dw)].stall - at).length() * detour, place);
                if (++stalls >= looked) break;
            }
        }
        std::stable_sort(near.begin(), near.end(), [](const std::pair<Real, PlaceRef>& x, const std::pair<Real, PlaceRef>& y) { return x.first < y.first; });
        for (const std::pair<Real, PlaceRef>& n : near) out.push_back(n.second);
        return out;
    }
    // Could `car`, driven by `who` (kNoAgent: by nobody yet), be left in `space` this moment? No other car stands in
    // it, and nobody else holds it.
    bool spaceFree(PlaceRef space, CarRef carRef, AgentId who) const {
        if (!drivewayIsFor(space, carRef)) return false;   // (somebody else's driveway)
        const std::map<uint32_t, uint32_t>::const_iterator in = occupant.find(space.id);
        if (in != occupant.end() && in->second != carRef.id) return false;
        return !heldByAnother(space.id, who);
    }
    // THE FREE SPACE NEAREST `where` (a place, or a point) that `ref` can be driven to and left in by `who` this moment,
    // other than `taken`: near first (spacesFor), then further out, ring by ring, every space in each (people.lua
    // brain.parking.further). How far it looked: 0 none anywhere, 1 near, 2 further out. One search for a driver's next
    // space (nextSpace) and a car stood somewhere without one (standInSpaceNear, ADR-0744).
    template <class Where>
    int freeSpaceNear(const Where& where, CarRef ref, AgentId who, PlaceRef taken, PlaceRef& out) const {
        const uint32_t cls = classOf(ref), part = partOfCar(ref);
        const auto firstFree = [&](const std::vector<PlaceRef>& found) {
            for (const PlaceRef space : found)
                if (space != taken && spaceFree(space, ref, who)) {
                    out = space;
                    return true;
                }
            return false;
        };
        if (firstFree(spacesFor(where, cls, part))) return 1;
        for (const double ring : sim.people().brain.parkingFurther)
            if (firstFree(spacesFor(where, cls, part, static_cast<Real>(ring), std::numeric_limits<std::size_t>::max()))) return 2;
        return 0;
    }
    // THE OUTING (people.lua brain.outing). AT HOME: their day last brought them home, or they stand within at_home_m
    // of its door (no home known: always, and there are no outings)
    bool atHome(AgentId who, Vec2 p) const {
        if (who >= people.size() || people[who].homeMarker < 0 ||
            static_cast<std::size_t>(people[who].homeMarker) >= markers.size())
            return true;
        if (people[who].atMarker == people[who].homeMarker && machine && !machine->agent(who).travelling()) return true;
        const Real near = static_cast<Real>(sim.people().brain.outingAtHome);
        return (markers[static_cast<std::size_t>(people[who].homeMarker)].stand - p).lengthSquared() <= near * near;
    }
    // ...and whether the trip `who` is making is the one home: their intent is their home's place
    bool headedHome(AgentId who) const {
        if (!machine || who >= people.size() || people[who].homeMarker < 0) return true;
        return machine->agent(who).intentTarget == markerPlace(people[who].homeMarker, who).id;
    }
    // `who` has just left `c`: on a trip home, the outing is over; on any other, the car is on their outing until they
    // bring it home
    void noteOuting(Car c, AgentId who) { keptOf(c).outingOf = headedHome(who) ? brain::kNoAgent : who; }
    // WHERE A CAR STANDS, ONE TRUTH (ADR-0746): CityCarKept::standing -- the space or point it stands in, or last stood
    // in while it is on the road or away. `occupant` is only that truth looked up from the space's side (is anyone in
    // it?), written here and nowhere else: a car is in its standing space's entry from when it stands there until it
    // leaves it for the road or the clock. (Before, eleven places wrote one or the other, and parkCar wrote both again.)
    void standIn(Car c, PlaceRef place) {
        leaveSpace(c);
        keptOf(c).standing = place;
        if (isSpace(place)) occupant[place.id] = numberOf(c);
    }
    // ...it leaves its space (for the road, the clock, an outsider): the space is free; `standing` still names it
    void leaveSpace(Car c) {
        const PlaceRef s = keptOf(c).standing;
        if (!s.valid()) return;
        const std::map<uint32_t, uint32_t>::iterator it = occupant.find(s.id);
        if (it != occupant.end() && it->second == numberOf(c)) occupant.erase(it);
    }
    // THE HOUSEHOLD IS TOLD ITS CAR HAS CHANGED (it is free, it has moved, it is gone): everyone but `except`. Only a
    // person standing with no way there acts on it (brain.lua `things_changed`).
    void tellHousehold(Car c, AgentId except) {
        const int household = linkOf(c).household;
        if (!machine || household < 0) return;
        for (const AgentId m : households[static_cast<std::size_t>(household)].members)
            if (m != except) machine->notifyChanged(m);
    }

    // ---- getting in and out -------------------------------------------------------------------------------------------
    bool getIn(AgentId who, Car c);
    void getOut(AgentId who, Car c);
    // Anybody into the car's driver's seat (they are in it from now: not drawn on foot), and out of it again, stood at
    // `out`.
    void seat(int agent, Car c);
    void unseat(int agent, Car c, Vec2 out);
    // Where a person getting out of the car stands: on the kerb side (beside its space, or beside the road where it
    // is), or, failing that, a step to its side clear of the lanes.
    Vec2 outOf(Car c) const;
    // (`deckY`: on a garage's deck or ramp, the height of the surface there; kOffDeck, on the ground)
    void writeCarPose(Car c, Vec2 pos, Vec2 heading, Real deckY = kOffDeck);
    // the height a car in this place stands at, when the place is a stall on a garage's deck; else kOffDeck
    Real deckYOf(PlaceRef place) const {
        const engine::ModelDriveway* d = drivewayOf(place);
        return d && d->decked() ? d->stallY : kOffDeck;
    }
    // THE CARS THE BRAIN CHANGED off the road (ADR-0569): a standing car is not looked at by the poses or the bake until
    // something changes it, so whatever the brain changes about one -- where it stands, who is at its wheel, whether it
    // is away -- names it here; CityPoses drains the list each step (touchedCars). Its kept phase is set here only.
    void touchCar(Car c) {
        // (nobody taking the list -- a sim with no poses -- would grow it without end: past this many it is dropped,
        // and whoever takes it next is told to look at every car)
        if (touched.size() >= kTouchedMost) {
            touched.clear();
            touchedOverflow = true;
        }
        touched.push_back(c);
    }
    static constexpr std::size_t kTouchedMost = 1u << 16;
    bool touchedOverflow = false;
    void setPhase(Car c, CarPhase p) {
        const CarPhase was = keptOf(c).phase;
        keptOf(c).phase = p;
        keptOf(c).waitingSince = p == CarPhase::WaitingForRoom ? now() : brain::kNever;
        // (the cars off the lanes on a driveway's way, by number: tickManoeuvres walks these, not every car)
        const bool wasMoving = was == CarPhase::TurningIn || was == CarPhase::BackingOut;
        const bool isMoving = p == CarPhase::TurningIn || p == CarPhase::BackingOut;
        if (isMoving && !wasMoving) manoeuvring.insert(numberOf(c));
        else if (wasMoving && !isMoving) manoeuvring.erase(numberOf(c));
        // AWAY, IT IS ON THE CLOCK (ADR-0738): drawn along its drive's route (tickFarCars); back, it is not
        if (p == CarPhase::Away && was != CarPhase::Away) farDrives[numberOf(c)] = FarDrive();
        else if (was == CarPhase::Away && p != CarPhase::Away) {
            farDrives.erase(numberOf(c));
            setOnClock(*ecs, c, false);
        }
        touchCar(c);
    }
    // A FAR DRIVE, DRAWN (ADR-0738): the route of a car away with its far driver -- from the space their leg began at to
    // the one it ends at, the route a raised driver's car is put on (putOnRoute) -- found once per pair of spaces. Each
    // tick the car is posed that share of the way along it that the clock has the drive done, and drawn there, as a far
    // bus is (CityCarOnClock, ADR-0574). Not on the driving's road: nothing else sees it.
    struct FarDrive {
        uint32_t from = 0, to = 0;
        bool asked = false;
        driving::Route route;
    };
    std::map<uint32_t, FarDrive> farDrives;   // by car number, every car away
    void tickFarCars();
    std::size_t carsOnClock = 0;              // drawn along their route this tick
    std::vector<Car> touched;
    void standAt(Car c, Vec2 pos, Vec2 heading, Real deckY = kOffDeck);
    void haltWalker(AgentId who);
    void tickWalks(Real dt);
    void tickCars();
    void tickManoeuvres(Real dt);   // cars turning into and backing out of driveways (ADR-0731)
    // a manoeuvring car on its way (ADR-0752): where, moving which way, at what height, through which car park
    struct ManoeuvreAt {
        Vec2 at, moving, site;
        Real y = kOffDeck, half = 0, halfWidth = 0;
        bool overGround = false, shared = false, entering = false;
    };
    bool manoeuvreState(Car c, ManoeuvreAt& out) const;
    bool carAheadOnWay(Car c, const ManoeuvreAt& me) const;
    bool wayOpenToEnter(const engine::ModelDriveway& dw, Car except) const;
    // (a car park's stalls share its site: city_sim's dealing keys its car parks by it too)
    static bool sameCarPark(const engine::ModelDriveway& a, const engine::ModelDriveway& b) {
        return a.site.x == b.site.x && a.site.y == b.site.y;
    }
    bool wayOpenToLeave(const engine::ModelDriveway& dw, Car except) const;
    // ...one backing out whose trip is called off drives back in from where it is on its way
    void backIn(Car c);
    // the lane end of a driveway's way: the kerb lane before it, and the traffic's direction there
    bool drivewayLaneEnd(const engine::ModelDriveway& dw, Vec2& at, Vec2& dir) const {
        const engine::KerbLanePlace lane = model->drivewayLane(dw);
        if (!lane.valid() || !d) return false;
        at = lane.at;
        dir = d->roads()->directionAt(lane.path, lane.along);
        return true;
    }
    // OUT OF A CAR PARK (driven forward, ADR-0732): the lane end past the entrance, and the traffic's way there reversed
    // (the way out is built as a way in from there, and driven from its stall end)
    bool parkExitEnd(const engine::ModelDriveway& dw, Vec2& at, Vec2& dir) const {
        const engine::KerbLanePlace lane = model->drivewayExitLane(dw);
        if (!lane.valid() || !d) return false;
        at = lane.at;
        dir = Vec2() - d->roads()->directionAt(lane.path, lane.along);
        return true;
    }
    // ...and where its front is there, for the driving to place it
    bool parkExitFront(Car c, const engine::ModelDriveway& dw, driving::PathPoint& front) const;
    // a car set off from where it stood: on the road from now, its trip begun (or, refused before it moved, back where it
    // stood: true only when begun or not wanted)
    bool setOffFrom(Car c, const driving::PathPoint& keptFront);
    void tickDay(AgentId who);
    void tickRoleDay(AgentId who, Real dtHours);
    // THE PLACE CHOSEN AGAIN NEAR THE END (fluid days step 4; brain::World::placeAgain)
    bool placeAgain(AgentId who, PlaceRef& out);
    std::string traceTail(AgentId who) const {
        std::string s;
        const std::vector<brain::Transition>& tr = people[who].trace;
        for (std::size_t i = tr.size() > 8 ? tr.size() - 8 : 0; i < tr.size(); ++i)
            s += table.states[tr[i].state].name + "@" + std::to_string(tr[i].at) + " ";
        return s;
    }
    // THE MACHINE, stepped by attention (ADR-0493): events answered; then near people every tick, far people when due
    void tickMachine();
    void setLevel(AgentId who, brain::Detail level);
    // THE SCANS' COMPACT COPIES, one per person (ADR-0496: a scan of the island's 115k Person records cost about 5 ms a
    // tick): whether they are far, when a far one is next due, and the sim's total hours before which their day need
    // not be read (asleep in a rest: their wake; a far person on their way: never, until the brain visits them)
    std::vector<uint8_t> farOf;
    std::vector<BrainTime> dueOf;
    std::vector<double> dayGateOf;
    std::vector<AgentId> changedNow;
    // THE TICK'S SCRATCH LISTS (ADR-0572), made afresh each tick by the scans' decide phases and read only by their
    // applies the same tick (never a second record of anyone): each fixed block of people's walkers, its people due a
    // step (and whether far), and this tick's detail turn's wanted levels, in person order
    struct ScanBlock {
        std::vector<AgentId> who;
        std::vector<uint8_t> far;
    };
    std::vector<ScanBlock> scanBlocks;
    std::vector<uint8_t> turnWanted;
    // (the people in fixed blocks for a scan on the job pool: the same blocks at any thread count)
    template <class F>
    void scanPeople(F&& keep);
    uint64_t tickNumber = 0;
    brain::Detail detailWanted(AgentId who) const;
    void placeFarBody(AgentId who, bool justLowered = false);
    void farWalkDrawn(AgentId who);
    void raiseBody(AgentId who);
    Vec2 farWalkPoint(const Agent& a) const;
    void showBody(AgentId who);
    uint32_t detailTurn = 0;
    void setOut(AgentId who, const GoalState& s);
    int destinationOf(AgentId who, const GoalState& s, bool& outdoors, bool weigh = true);
    brain::IntentKind kindAt(AgentId who, bool outdoors) const;
    // THE DAY PLAYED FORWARD TO THE START HOUR at load (fluid days step 5)
    void replayDay(AgentId who);
    double replayTripHours(const Agent& a, Vec2 from, Vec2 to) const;
    static constexpr int kReplaySteps = 4000;   // (a guard: a stroller's day is a few hundred turns)
    // A stop of a kind played over without choosing it: this far away, this long (unless its state says), each drawn
    // per trip (one figure for all set everyone who left together back on their way together) [ESTIMATES]
    static constexpr double kReplayPickMetresLo = 150.0, kReplayPickMetresHi = 800.0;
    static constexpr double kReplayPickHoursLo = 0.25, kReplayPickHoursHi = 1.25;
    static constexpr double kReplayLiveHours = 1.0 / 60.0;   // (a trip begun this close to the start is made live)
    bool fireDay(AgentId who, GoalEvent e);
    void tickChoice(AgentId who);
    bool refusalHolds(const Person::NoWay& n, const brain::AgentBrain& a) const;
    int insteadOf(AgentId who, uint32_t marker);   // the marker chosen instead of `marker`, while that holds (-1: none)
    void parkInSpace(Car c, PlaceRef space);
    void towAway(Car c);
    Vec2 homeOfCar(Car c) const;
    bool beginAgainAfterCrash(AgentId who);
    // THE FAR CAR TIER (ADR-0516): the car leaves its space (and the road) while the clock drives it; it stands again
    // in the free kerb space nearest `at` (true), or, none near, at `at`, stranded (false)
    void sendAway(Car c);
    bool standInSpaceNear(Car c, Vec2 at);
    // A STRANDED CAR TRIED AGAIN (ADR-0744): this often, towed to the free space nearest its home (tickCars)
    static constexpr brain::BrainTime kStrandedRetryMillis = 60 * 1000;
    brain::BrainTime nextStrandedTry = 0;
    // `who` is far and drives a car that is away: they stay far until it can be put on their route (step 3)
    bool drivingAway(AgentId who) const;
    // ...raised: their car is put on the road `fraction` of the way along its route from `from` to `to`'s kerb lanes
    // (LaneDrivingSkill::placeAlong), standing, its pose the driving's (true); false: no route, or no room
    bool placeAwayCar(AgentId who);
    bool putOnRoute(Car c, PlaceRef from, PlaceRef to, Real fraction);
    void shareOutTrace();
    static constexpr std::size_t kTraceKept = 32, kTraceSlack = 16;   // (each person's last states kept: shareOutTrace)
    // ---- somebody the brain does not own ------------------------------------------------------------------------------
    void outsiderTook(Car c, bool lost);
    void outsiderLeft(Car c);
    std::string carLine(Car c) const;
};

// ---- THE WAY BETWEEN THE LANE AND A DRIVEWAY'S STALL (ADR-0731) ---------------------------------------------------------
// One cubic curve, the car's middle on it: from the lane before the driveway, leaving along the traffic's direction, to
// the stall, arriving along the driveway (nose in). Turning in drives it forward; backing out drives it back, the car
// facing the same way at every point (so it ends in the lane facing the traffic). Measured in metres by a table.
namespace {
// A sampled line from the lane end (point 0) to the stall: `at`/`dir` by the parameter t in [0, 1], which runs evenly by
// distance; `tOf` the parameter `m` metres from the lane end.
struct DrivewayWay {
    std::vector<Vec2> p;
    std::vector<Real> s;
    // each point's height up a garage's ramps (ADR-0736); kOffDeck where the way is on the ground (from the lane to the
    // portal, and all of a house's or a surface car park's way)
    std::vector<Real> y;
    Real length() const { return s.empty() ? 0 : s.back(); }
    Real tOf(Real m) const { return length() > 1e-9 ? std::clamp(m / length(), Real(0), Real(1)) : 1; }
    std::size_t segAt(Real m, Real& f) const {
        std::size_t i = 1;
        while (i + 1 < s.size() && s[i] < m) ++i;
        const Real span = s[i] - s[i - 1];
        f = span > 1e-9 ? std::clamp((m - s[i - 1]) / span, Real(0), Real(1)) : 0;
        return i;
    }
    Vec2 at(Real t) const {
        if (p.size() < 2) return p.empty() ? Vec2() : p[0];
        Real f = 0;
        const std::size_t i = segAt(t * length(), f);
        return p[i - 1] + (p[i] - p[i - 1]) * f;
    }
    Real yAt(Real t) const {   // (kOffDeck unless both ends of its piece are on a deck)
        if (y.size() != p.size() || p.size() < 2) return kOffDeck;
        Real f = 0;
        const std::size_t i = segAt(t * length(), f);
        if (std::isnan(y[i - 1]) || std::isnan(y[i])) return kOffDeck;
        return y[i - 1] + (y[i] - y[i - 1]) * f;
    }
    Vec2 dir(Real t) const {
        if (p.size() < 2) return Vec2(1, 0);
        Real f = 0;
        const std::size_t i = segAt(t * length(), f);
        const Vec2 d = p[i] - p[i - 1];
        const Real l = d.length();
        return l > 1e-9 ? d * (1 / l) : Vec2(1, 0);
    }
};
// THE WAY IN from the lane end to the stall: a curve from the lane, turning through the mouth (the car's nose `out` from
// it first, so it squares up to the entrance); a house's then straight on to its stall, a car park's on through its
// gate and along its aisles (the corners rounded), then into its stall. `laneDir` the traffic's way at the lane end:
// the way in (from before the entrance) has it toward the entrance; the way out of a car park forward (from past it)
// is built with it reversed, and driven from the stall end.
DrivewayWay drivewayWay(Vec2 laneAt, Vec2 laneDir, const engine::ModelDriveway& d) {
    DrivewayWay w;
    const Vec2 out = d.toStreet();   // from the mouth toward the street
    const Real reach = (d.mouth - laneAt).length();
    const Vec2 c0 = laneAt, c1 = laneAt + laneDir * (reach * Real(0.55)), c2 = d.mouth + out * Real(1.0);
    const Vec2 c3 = d.via.empty() ? d.stall : d.via.front();
    const bool decked = d.decked();
    for (int i = 0; i <= 16; ++i) {
        const Real t = Real(i) / 16, u = 1 - t;
        w.p.push_back(c0 * (u * u * u) + c1 * (3 * u * u * t) + c2 * (3 * u * t * t) + c3 * (t * t * t));
        w.y.push_back(i == 16 && decked ? d.viaY.front() : kOffDeck);
    }
    if (!d.via.empty()) {
        // (heights rounded with the corners: a ramp's foot and top become a short change of slope)
        std::vector<Vec2> tail(d.via.begin(), d.via.end());
        std::vector<Real> ty = decked ? d.viaY : std::vector<Real>(d.via.size(), 0);
        tail.push_back(d.stall);
        ty.push_back(decked ? d.stallY : 0);
        for (int pass = 0; pass < 3; ++pass) {   // corners rounded (Chaikin), its ends kept
            std::vector<Vec2> r{tail.front()};
            std::vector<Real> ry{ty.front()};
            for (std::size_t i = 0; i + 1 < tail.size(); ++i) {
                const Vec2 a = tail[i], b = tail[i + 1];
                const Real ya = ty[i], yb = ty[i + 1];
                if (i > 0) { r.push_back(a * Real(0.75) + b * Real(0.25)); ry.push_back(ya * Real(0.75) + yb * Real(0.25)); }
                if (i + 2 < tail.size()) { r.push_back(a * Real(0.25) + b * Real(0.75)); ry.push_back(ya * Real(0.25) + yb * Real(0.75)); }
            }
            r.push_back(tail.back());
            ry.push_back(ty.back());
            tail = std::move(r);
            ty = std::move(ry);
        }
        for (std::size_t i = 1; i < tail.size(); ++i) {
            w.p.push_back(tail[i]);
            w.y.push_back(decked ? ty[i] : kOffDeck);
        }
    }
    w.s.assign(w.p.size(), 0);
    for (std::size_t i = 1; i < w.p.size(); ++i) w.s[i] = w.s[i - 1] + (w.p[i] - w.p[i - 1]).length();
    return w;
}
}  // namespace

// ---- The kerb lane beside a place, as the point a car's FRONT is at ---------------------------------------------------
// RoadPlaces answers the lane point level with the middle of a space; a car standing beside the space has its middle
// there, so its front is half its length further on. Held to the lane path: the whole body on it, and its front no
// nearer the end than kKerbLaneEndMargin. `length` is the car's being asked about: whoever asks sets it first (cars of
// one household may be of different classes).
struct CityBrain::Impl::FrontPoints : brain::KerbLanes {
    explicit FrontPoints(Impl& i) : im(i) {}
    Impl& im;
    // (the car's length is passed every call, ADR-0753: it was set beforehand by `of(c)`, and a call that forgot used
    // the last car's)
    bool frontAt(const driving::PathPoint& mid, Real length, driving::PathPoint& out) const {
        if (!im.d->roads() || mid.path.index >= im.d->roads()->paths.size()) return false;
        const Real pathLength = im.d->roads()->paths[mid.path.index].length;
        const Real lowest = length, highest = pathLength - kKerbLaneEndMargin;
        if (engine::strictlyPast(lowest, highest, engine::kSamePoint)) return false;   // the lane is shorter than the car
        out.path = mid.path;
        out.along = std::clamp(mid.along + length * Real(0.5), lowest, highest);
        return true;
    }
    bool kerbLane(PlaceRef place, Real length, driving::PathPoint& out) const override {
        driving::PathPoint mid;
        return im.spaces->laneBeside(place, mid) && frontAt(mid, length, out);
    }
    Real kerbOffset(PlaceRef place) const override {
        driving::PathPoint mid;
        Vec2 at;
        if (im.spaces->drivewayOf(place)) return 0;   // (a driveway's trip ends in the lane: the brain turns it in)
        return im.spaces->laneBeside(place, mid) && im.spaces->positionOf(place, at) ? im.d->offsetBeside(mid, at) : Real(0);
    }
    uint32_t vehicleClassOf(CarRef ref) const override { return im.classOf(ref); }
    // (the same for a car of the city's own)
    bool kerbLane(PlaceRef place, Car c, driving::PathPoint& out) const { return kerbLane(place, im.lengthOf(c), out); }
};

// ---- The planner, with each person's reason kept ------------------------------------------------------------------------
// THE trip planner (brain_planner.h), asked as the machine asks it; what it said about each person's last plan is kept
// under that person, so `brain? <who>` can say why (one planner serves everybody, and its own last reason is whoever
// planned last).
struct CityBrain::Impl::NotingPlanner : brain::Planner {
    NotingPlanner(Impl& i, const TripNetwork& net, const TravelCatalog& ways, const brain::World& world)
        : im(i), inner(net, ways, world) {}
    Impl& im;
    brain::TripPlanner inner;
    bool plan(const brain::PlanAsk& ask, brain::PlanLegs& out, brain::PlanNote& note) const override {
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        const bool ok = inner.plan(ask, out, note);
        note.ok = ok;
        note.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return ok;
    }
    // (the plan's cost and its reason, kept: one plan at a time, in order)
    void noted(const brain::PlanAsk& ask, const brain::PlanNote& note) override {
        im.cost.planMs += note.ms;
        im.cost.worstPlanMs = std::max(im.cost.worstPlanMs, note.ms);
        ++im.cost.plans;
        if (ask.agent < im.people.size()) im.people[ask.agent].reason = note.ok ? note.reason : note.error;
        // (the measures' tally of why there was no way: the error up to its first number, so places do not split it)
        if (!note.ok) {
            const std::size_t cut = note.error.find_first_of("0123456789");
            ++im.noWayWhy[note.error.substr(0, std::min<std::size_t>(cut, 80))];
        }
        if (im.planWatch) {
            Vec2 to;
            if (im.positionOf(ask.to, to)) im.planWatch(ask.from, to, note.ok ? note.reason : note.error);
        }
        inner.noted(ask, note);
    }
};

// ---- The world's answers ---------------------------------------------------------------------------------------------
struct CityBrain::Impl::CityWorld : brain::World {
    explicit CityWorld(Impl& i) : im(i) {}
    Impl& im;

    BrainTime now() const override { return im.now(); }
    void arrived(AgentId who, PlaceRef place, brain::WayId way) override { im.noteArrived(who, place, way); }
    void setOff(AgentId who, PlaceRef from) override { im.noteSetOff(who, from); }
    bool positionOf(PlaceRef place, Vec2& out) const override { return im.positionOf(place, out); }
    WeatherHere weatherAt(Vec2 at) const override {   // (the sim's own copy, read where it is: ADR-0611)
        const CitySim::WeatherHere h = im.sim.weatherAt(at);
        return WeatherHere{h.rainMmH, h.feelsLikeC, h.sun};
    }
    void walking(AgentId who, Real& pace, Real& mindsWalking) const override {
        pace = 1;
        mindsWalking = 1;
        if (who >= im.people.size()) return;
        pace = std::max(Real(0.2), static_cast<Real>(im.agentOf(who).speedFactor));   // (age and gait: the body's own)
#ifdef RT_ENABLE_SCRIPTING
        const int t = im.needs.catalog().trait("minds_walking");
        if (t >= 0 && who < im.needs.people()) mindsWalking = im.needs.trait(who, t);
#endif
    }
    // WHAT THEY CARRY (ADR-0733): every load picked up since they were last home (activities.lua `carries` of the rows
    // their visits were for), and, going to a stop that sends them away carrying, its load too: they go meaning to
    // bring it back. Home again, nothing.
    Real loadsOn(AgentId who, PlaceRef to) const override {
        if (who >= im.people.size()) return 0;
        const std::vector<ActivityDef>& defs = im.sim.activityCatalog().defs;
        Real loads = 0;
        if (const int row = im.agentOf(who).tripActivity; row >= 0 && row < static_cast<int>(defs.size()))
            loads += static_cast<Real>(defs[static_cast<std::size_t>(row)].carries);
        const int home = im.people[who].homeMarker;
        if (who < im.visits.size() && home >= 0) {
            const uint32_t n = im.visitCount[who], kept = std::min<uint32_t>(n, Impl::kVisitsKept);
            for (uint32_t k = 0; k < kept; ++k) {   // newest first, back to the last time home
                const uint64_t v = im.visits[who][(n - 1 - k) % Impl::kVisitsKept];
                if (Impl::visitMarker(v) == static_cast<uint32_t>(home)) break;
                if (const uint32_t row = Impl::visitRow(v); row < defs.size()) loads += static_cast<Real>(defs[row].carries);
            }
        }
        // SETTING OUT FROM HOME, they know their day (Glenn, 2026-12-18: "A multi-errand run might require a car or
        // public transit"): the stops their agenda makes before it comes home again (roles.lua: a working day's
        // errand on the way home) are priced in now -- the way they leave home in is the way they come home in (the
        // outing). Followed along the way the day goes on (arrived, the stay done, the shift over), at most a day's
        // length of entries; a stop that wants "any" is not known yet and counts nothing.
        if (im.atHome(who, im.agentOf(who).pos)) {
            const Agent& agent = im.agentOf(who);
            const GoalTable& t = im.sim.tableFor(agent);
            int st = agent.goal;
            for (int step = 0; step < 32 && st >= 0 && st < t.stateCount(); ++step) {
                const GoalState& g = t.state(st);
                int next = -1;
                if (g.action == GoalAction::GoTo) {
                    if (step > 0 && g.target == GoalTarget::Home) break;
                    if (step > 0) {
                        const int row = im.sim.activityCatalog().find(goalWant(g));
                        if (row >= 0 && row < static_cast<int>(defs.size())) loads += static_cast<Real>(defs[static_cast<std::size_t>(row)].carries);
                    }
                    next = t.onEvent(st, GoalEvent::Arrived);
                } else {
                    for (const GoalEvent e : {GoalEvent::DwellDone, GoalEvent::DepartHome, GoalEvent::EveningOver})
                        if ((next = t.onEvent(st, e)) >= 0 && next != st) break;
                }
                if (next == st) break;
                st = next;
            }
        }
        (void)to;
        return loads;
    }
    uint32_t carClass(CarRef car) const override { return im.classOf(car); }
    bool stopPlace(uint32_t line, uint32_t stop, PlaceRef& out) const override {
        if (line >= im.transit().lines.size() || stop >= im.transit().lines[line].stops.size()) return false;
        out = Impl::stopRef(line, stop);
        return true;
    }
    BrainTime rideWait(uint32_t line, PlaceRef board) const override {
        if (!im.stopKnown(board) || Impl::stopLine(board) != line) return 0;
        const TransitTimetable::Line& tl = im.transit().lines[line];
        const Real s = 0.5 * tl.headwaySeconds + tl.stops[Impl::stopIndex(board)].accessSeconds;
        return static_cast<BrainTime>(std::llround(s * 1000.0));
    }
    bool carOnLane(CarRef ref, engine::PathPoint& out) const override {
        const Car c = im.car(ref);
        const driving::Car* dc = c.valid() ? im.d->car(im.idOf(c)) : nullptr;
        if (!dc) return false;
        out.path = dc->path;
        out.along = dc->along;
        return true;
    }
    bool bodyPosition(AgentId who, Vec2& out) const override {
        if (who >= im.people.size()) return false;
        out = im.agentOf(who).pos;   // (in a car: where the car is, Impl::followCars)
        return true;
    }
    // WHICH OF THEIR HOUSEHOLD'S CARS THEY WOULD TAKE NOW: the free one standing nearest them; when none is free, the
    // one they had in mind (so the plan can say "in use"), or the household's first.
    CarRef carOffered(AgentId who, CarRef has, Vec2 from) const override {
        if (who >= im.people.size() || im.people[who].household < 0) return has;
        if (!im.people[who].drives) return CarRef{};   // (a child, a student: no car is theirs)
        const Household& h = im.households[static_cast<std::size_t>(im.people[who].household)];
        // THE OUTING: a car they left away from home is the one they plan with until it is home; out without one, no
        // car is theirs until they are home
        for (const uint32_t id : h.cars) {
            CarRef ref;
            ref.id = id;
            const Car c = im.car(ref);
            if (c.valid() && im.keptOf(c).outingOf == who) return ref;
        }
        if (!im.atHome(who, from)) return CarRef{};
        CarRef best;
        Real bestD2 = 0;
        for (const uint32_t id : h.cars) {
            CarRef ref;
            ref.id = id;
            PlaceRef at;
            Vec2 p;
            if (!carFreeFor(ref, who) || !carStanding(ref, at) || !im.positionOf(at, p)) continue;
            const Real d2 = (p - from).lengthSquared();
            if (!best.valid() || d2 < bestD2) {
                best = ref;
                bestD2 = d2;
            }
        }
        if (best.valid()) return best;
        if (has.valid() || h.cars.empty()) return has;
        best.id = h.cars.front();
        return best;
    }
    bool carStanding(CarRef ref, PlaceRef& out) const override {
        const Car c = im.car(ref);
        if (!c.valid()) return false;
        const CityCarKept& k = im.keptOf(c);
        // (a car an outsider has stands nowhere a resident could take it from; nor does one left where no lane is, nor
        // one away with its far driver, nor a wreck waiting to be towed: ADR-0748)
        if (!k.standing.valid() || k.heldBy == kOutsider || k.stranded || k.phase == CarPhase::Away || im.wreck(c)) return false;
        out = k.standing;
        return true;
    }
    bool carFreeFor(CarRef ref, AgentId who) const override {
        const Car c = im.car(ref);
        // (a car on someone else's outing is theirs to bring home; a wreck is nobody's, ADR-0748)
        return c.valid() && !im.wreck(c) && (im.keptOf(c).heldBy == brain::kNoAgent || im.keptOf(c).heldBy == who) &&
               (im.keptOf(c).outingOf == brain::kNoAgent || im.keptOf(c).outingOf == who);
    }
    bool claimCar(CarRef ref, AgentId who) override {
        engine::sim_phase::guard("claimCar");
        const Car c = im.car(ref);
        if (!c.valid()) return false;
        CityCarKept& k = im.keptOf(c);
        if (k.heldBy != brain::kNoAgent && k.heldBy != who) return false;
        if (k.outingOf != brain::kNoAgent && k.outingOf != who) return false;
        k.heldBy = who;
        return true;
    }
    void releaseCar(CarRef ref, AgentId who) override {
        engine::sim_phase::guard("releaseCar");
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy != who) return;
        im.getOut(who, c);
        CityCarKept& k = im.keptOf(c);
        k.heldBy = brain::kNoAgent;
        k.tripWanted = false;
        if (k.phase == CarPhase::WaitingForRoom) im.setPhase(c, CarPhase::Standing);
        im.backIn(c);
        im.tellHousehold(c, who);
    }
    void leaveCar(CarRef ref, AgentId who) override {
        engine::sim_phase::guard("leaveCar");
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy != who) return;
        // on the road it stays where it is, placed and undriven, and stands at a place of its own (counted: a car left
        // in a lane blocks it, and should not happen while a space is free)
        if (im.onRoad(c)) {
            im.standIn(c, im.pointPlace(im.carPos(c)));
            if (!im.wreck(c)) ++im.counts.leftInLane;   // (a wreck is the crash's, not a driver's leaving: ADR-0748)
        }
        // AWAY WITH ITS FAR DRIVER (ADR-0516), who gives the drive up: it stands in the free kerb space nearest where the
        // clock has them (asked before the state is left), or, none near, there, stranded
        if (im.keptOf(c).phase == CarPhase::Away) {
            im.standInSpaceNear(c, im.machine->whereIs(who, im.now()));
            ++im.counts.awayLeft;
        }
        if (!im.keptOf(c).stranded) im.noteOuting(c, who);   // (stranded: nobody's outing, ADR-0744)
        im.getOut(who, c);
        CityCarKept& k = im.keptOf(c);
        k.heldBy = brain::kNoAgent;
        k.tripWanted = false;
        // (on its way out of its stall: it turns back in, as a car whose trip is called off does -- set down where it
        // was, it stood half way down a garage's ramps; on its way in, it goes on in)
        if (k.phase == CarPhase::BackingOut) im.backIn(c);
        else if (k.phase != CarPhase::TurningIn) im.setPhase(c, CarPhase::Standing);
        im.unhold(who);   // (a space they were driving to is free again)
        im.tellHousehold(c, who);
    }
    void carDrivenByClock(CarRef ref, AgentId who) override {
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy != who || im.keptOf(c).phase == CarPhase::Away) return;
        // (still near: they are being lowered mid-drive, ADR-0517)
        if (who < im.people.size() && im.people[who].level != brain::Detail::Far) {
            ++im.counts.loweredDriving;
            if (im.onRoad(c)) ++im.counts.loweredOnRoad;
        }
        im.sendAway(c);
    }
    void parkCar(CarRef ref, AgentId who, PlaceRef space) override {
        engine::sim_phase::guard("parkCar");
        const Car c = im.car(ref);
        if (!c.valid()) return;
        // (the space has been the car's since parking began: takeSpace, ADR-0742)
        {
            Vec2 at;
            if (im.positionOf(space, at)) im.noteOuting(c, who);
        }
        im.getOut(who, c);
        if (im.keptOf(c).heldBy == who) im.keptOf(c).heldBy = brain::kNoAgent;
        im.unhold(who);
        im.tellHousehold(c, who);
    }
    bool carComesHome(AgentId who, CarRef ref, PlaceRef to) const override {
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).outingOf != who) return false;
        PlaceRef at;
        Vec2 carAt, toAt;
        if (!carStanding(ref, at) || !im.positionOf(at, carAt) || !im.positionOf(to, toAt)) return false;
        const Real hop = static_cast<Real>(im.sim.people().brain.outingHop);
        return (toAt - carAt).lengthSquared() > hop * hop;   // (a hop on foot from it leaves it where it stands)
    }
    bool kerbNear(PlaceRef door, CarRef ref, PlaceRef& out) const override {
        // (the nearest the car may be left in: never another household's driveway, which spaceFree would refuse it at
        // the kerb -- the plan was priced at a door it could not park at, ADR-0748, review P2-9)
        for (const PlaceRef place : im.spacesFor(door, im.classOf(ref), im.partOfCar(ref)))
            if (im.drivewayIsFor(place, ref)) {
                out = place;
                return true;
            }
        return false;
    }
    bool takeSpace(PlaceRef space, CarRef ref) override {
        engine::sim_phase::guard("takeSpace");
        const Car c = im.car(ref);
        // (a car the player holds is theirs to put down, never the brain's: ADR-0750, review P3-7)
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider || !im.isSpace(space) ||
            !im.spaceFree(space, ref, im.keptOf(c).heldBy))
            return false;
        im.standIn(c, space);
        CityCarKept& k = im.keptOf(c);
        // A FAR DRIVE ENDS (ADR-0516): no drive skill has the car the clock drove; it stands in the space, where a car
        // in it stands, and is drawn again from there (no slide from where it last stood). A near car is moved in by
        // the drive skill (HouseholdDriving::park, ADR-0742).
        if (k.phase == CarPhase::Away) {
            engine::KerbSpacePose pose;
            Vec2 kerbward;
            if (im.spacePose(space, pose, kerbward)) im.standAt(c, pose.at, pose.facing, im.deckYOf(space));
            im.setPhase(c, CarPhase::Standing);
            ++im.counts.farParked;
            ++im.counts.parkedInSpace;
        }
        return true;
    }
    void holdSpace(PlaceRef space, AgentId who) override {
        engine::sim_phase::guard("holdSpace");
        if (im.isSpace(space)) im.hold(who, space.id);
    }
    void dropHold(AgentId who) override {
        engine::sim_phase::guard("dropHold");
        im.unhold(who);
    }
    // A DAY'S SET-OUT WHOSE TURN HAS COME (ADR-0529): its day read now, its trip begun (its time in a rest is not
    // running: it is on its way out)
    bool nearPlayer(AgentId who, bool) const override {
        return who < im.people.size() && im.sim.hasTierCenter() && im.detailWanted(who) == brain::Detail::Near;
    }
    void hostPlan(AgentId who) override {
        if (who >= im.people.size()) return;
        im.people[who].waitingToSetOut = false;
        im.dayGateOf[who] = 0;
        im.tickRoleDay(who, 0);
    }
    bool nextSpace(PlaceRef door, CarRef ref, AgentId who, PlaceRef taken, PlaceRef& out) const override {
        ++im.counts.nextSpaces;
        const int found = im.freeSpaceNear(door, ref, who, taken, out);
        if (found == 2) ++im.counts.spacesFurtherOut;   // (none free near the door: found further out)
        if (found == 0) ++im.counts.noSpaceAnywhere;
        return found > 0;
    }
    bool placeAgain(AgentId who, PlaceRef& out) override { return im.placeAgain(who, out); }
};

// ---- Riding: the brain's RideSkill on the timetable's lines (ADR-0484): each line's riders carry them (ADR-0756) ---------
struct CityBrain::Impl::CityRiding : brain::RideSkill {
    explicit CityRiding(Impl& i) : im(i) {}
    Impl& im;

    // (a line of the transit timetable: a bus line, carried by the sim's bus riders, or a rail line, by its train riders)
    const TransitTimetable::Line* lineOf(uint32_t line) const {
        return line < im.transit().lines.size() ? &im.transit().lines[line] : nullptr;
    }
    bool waitFor(AgentId who, uint32_t line, PlaceRef board, PlaceRef alight) override {
        const TransitTimetable::Line* tl = lineOf(line);
        if (who >= im.people.size() || !tl || tl->source < 0 || !Impl::isStop(board) || !Impl::isStop(alight) ||
            Impl::stopLine(board) != line || Impl::stopLine(alight) != line)
            return false;
        const int agent = im.people[who].agent;
        Riders* riders = im.sim.ridersOf(line);
        if (!riders || !riders->wait(agent, tl->source, Impl::stopIndex(board), Impl::stopIndex(alight))) return false;
        // (in at a station's way in, the walk there ended at it: the station's riders take them from the street)
        if (!riders->waitsInTheStreet()) {
            ++im.counts.trainWaits;
            return true;
        }
        Agent& a = im.agentOf(who);
        a.indoors = false;   // (standing at the stop: the walk there left them on its waiting place)
        // A SEAT WHILE THEY WAIT (ADR-0575): someone near takes a free seat at the stop -- the shelter's bench, among the
        // city's sit spots -- and sits there as anyone sits on one (stepSpots); off it again when the bus takes them
        // (tickRides). A seat their day held elsewhere is let go first (they are here, not there).
        if (im.people[who].level != brain::Detail::Far && a.seatPhase == 0) {
            if (a.tripSeat >= 0) im.sim.releaseSeat(a);
            const Vec2 stopAt = Impl::stopIndex(board) < tl->stops.size() ? tl->stops[Impl::stopIndex(board)].wait : a.pos;
            ActivityQuery q;
            q.kinds = spotKindBit(SpotKind::Sit);
            q.tags = spot_tag::kTransit;   // (the stop's own seats)
            q.maxDist = kStopSeatReach;
            q.nearest = 1;
            const int seat = im.sim.pickSpot(a, stopAt, q);
            if (seat >= 0) {
                a.tripSeat = seat;
                a.seatBack = a.pos;
                a.seatPhase = 1;
                ++im.counts.busWaitSeated;
            }
        }
        ++im.counts.busWaits;
        return true;
    }
    bool aboard(AgentId who, uint32_t line, PlaceRef alight) override {
        const TransitTimetable::Line* tl = lineOf(line);
        if (who >= im.people.size() || !tl || tl->source < 0 || !Impl::isStop(alight) || Impl::stopLine(alight) != line) return false;
        Riders* riders = im.sim.ridersOf(line);
        if (!riders || !riders->aboard(im.people[who].agent, tl->source, Impl::stopIndex(alight), im.machine->whereIs(who, im.now())))
            return false;
        im.agentOf(who).indoors = true;
        return true;
    }
    void cancel(AgentId who) override {
        if (who >= im.people.size()) return;
        const int ag = im.people[who].agent;
        // (the street's riders first, then the seat taken while waiting at their stop goes with the wait, ADR-0575;
        // then the riders who wait inside, who placed their own riders)
        for (Riders* r : im.sim.allRiders())
            if (r->waitsInTheStreet()) r->cancel(ag, im.sim.agents_);
        if (ag >= 0 && static_cast<std::size_t>(ag) < im.sim.agents_.size() && im.sim.agents_[static_cast<std::size_t>(ag)].seatPhase != 0)
            im.sim.releaseSeat(im.sim.agents_[static_cast<std::size_t>(ag)]);
        for (Riders* r : im.sim.allRiders())
            if (!r->waitsInTheStreet()) r->cancel(ag, im.sim.agents_);
    }
};

void CityBrain::Impl::tickRides() {
    if (sim.brainRideEvents_.empty()) return;
    const brain::EventId boarded = static_cast<brain::EventId>(table.event("boarded"));
    const brain::EventId alighted = static_cast<brain::EventId>(table.event("alighted"));
    for (const RideEvent& e : sim.brainRideEvents_) {
        const int who = personOfAgent(e.agent);
        if (who < 0) continue;
        if (!e.boarded) ++(e.train ? counts.trainRides : counts.busRides);
        // (on the bus: off the seat they waited on, ADR-0575)
        if (e.boarded && e.agent >= 0 && static_cast<std::size_t>(e.agent) < sim.agents_.size()) {
            Agent& a = sim.agents_[static_cast<std::size_t>(e.agent)];
            if (a.tripSeat >= 0) sim.releaseSeat(a);
        }
        machine->post(static_cast<AgentId>(who), e.boarded ? boarded : alighted);
    }
    sim.brainRideEvents_.clear();
}

// ---- Walking: the sim's own -------------------------------------------------------------------------------------------
struct CityBrain::Impl::CityWalking : brain::WalkSkill {
    explicit CityWalking(Impl& i) : im(i) {}
    Impl& im;

    const engine::ModelDriveway* isSpaceOrNull(PlaceRef place) const { return im.isSpace(place) ? im.drivewayOf(place) : nullptr; }
    bool walk(AgentId who, brain::WayId way, Vec2, PlaceRef to, Real) override {
        if (who >= im.people.size() || way >= im.travel.modes.size()) return false;
        Person& p = im.people[who];
        Agent& a = im.agentOf(who);
        Vec2 target;
        if (a.inCar >= 0 || !im.walkTarget(to, target)) return false;
        const TravelMode& mode = im.travel.modes[way];
        // at the way's speed, and on its board where the way is named as one of the things a walker can ride
        const Real feels = im.sim.weatherAt(a.pos).feelsLikeC;   // (slower in the heat: ADR-0728)
        a.directedPace = static_cast<float>(mode.speedFor(a.speedFactor, feels) /
                                            (kWalkSpeed * std::max(Real(0.1), static_cast<Real>(a.speedFactor))));
        a.directedRide = Ride::None;
        for (const Ride r : {Ride::Skateboard, Ride::Scooter})
            if (mode.name == rideName(r)) a.directedRide = r;
        a.indoors = false;
        p.way = way;
        p.target = target;
        p.steps.clear();
        // a walk from a car just left, or to a car: each end where its space states a walker joins the walks (a car park
        // stall's aisle path); the space left is read once, by the walk that sets off from it
        const engine::ModelDriveway* fromDw = isSpaceOrNull(p.leftCarIn);
        const engine::ModelDriveway* toDw = isSpaceOrNull(to);
        p.leftCarIn = PlaceRef();
        // (each end joins the walks from its point: where the person stands, and the place's stand, itself put on its
        // sidewalk from the marker's stated frontage, sidewalkBeside. Joined from the marker's frontage instead (W3, tried
        // and measured), a walk could end on the far kerb or past where its sidewalk stops, and the last steps, walked
        // straight, crossed the carriageway: the near crowd's cars hit walkers 27 times, against 1.)
        if (engine::atOrBefore((target - a.pos).length(), kBoardReach, engine::kSamePoint)) {
            p.walk = WalkPhase::Straight;   // a few steps: off the pavements and straight, as the trip lab's
        } else if (im.sim.sendAgentTo(p.agent, target, fromDw ? &fromDw->walkAt : nullptr, toDw ? &toDw->walkAt : nullptr)) {
            p.walk = WalkPhase::Routed;
        } else {
            a.directedPace = 0;
            a.directedRide = Ride::None;
            return false;
        }
        ++im.counts.walksBegun;
        return true;
    }
    void cancel(AgentId who) override {
        if (who >= im.people.size()) return;
        Person& p = im.people[who];
        if (p.heldByDirector) {
            // a director moves them now: the brain's walk is forgotten, and the body left as the director has it
            p.walk = WalkPhase::None;
            p.steps.clear();
            return;
        }
        im.haltWalker(who);
    }
};

void CityBrain::Impl::haltWalker(AgentId who) {
    Person& p = people[who];
    p.walk = WalkPhase::None;
    p.steps.clear();
    Agent& a = agentOf(who);
    a.directedPace = 0;
    a.directedRide = Ride::None;
    a.moving = false;
    a.speed = 0;
    a.route = engine::roads::WalkRoute{};
    a.leg = 0;
    a.distOnLeg = 0;
    a.state = Agent::State::Resting;
}

// THE PEOPLE IN 64 FIXED BLOCKS, A PHASE ON THE JOB POOL (ADR-0572): `keep(who, far)` asked of each, read-only; the
// kept listed per block, in person order. The applies go over the blocks in order: the people in person order, as the
// serial scans were. (The island's 115,000 records read a cache line or two each: most of the brain's tick.)
template <class F>
void CityBrain::Impl::scanPeople(F&& keep) {
    constexpr int kBlocks = 64;
    scanBlocks.resize(kBlocks);
    const std::size_t n = people.size(), per = (n + kBlocks - 1) / kBlocks;
    engine::sim_phase::decide(kBlocks, [&](int b) {
        ScanBlock& sb = scanBlocks[static_cast<std::size_t>(b)];
        sb.who.clear();
        sb.far.clear();
        const std::size_t from = static_cast<std::size_t>(b) * per, to = std::min(n, from + per);
        for (std::size_t i = from; i < to; ++i) {
            uint8_t far = 0;
            if (!keep(static_cast<AgentId>(i), far)) continue;
            sb.who.push_back(static_cast<AgentId>(i));
            sb.far.push_back(far);
        }
    });
}

void CityBrain::Impl::tickWalks(Real dt) {
    // WHO IS WALKING, found on the job pool (scanPeople); each walked on, in person order, below
    // (a person not walking is left as they are: nothing else moves them, since the sim's day table does not place
    // an agent the brain owns -- Agent::brainOwned, ADR-0442)
    scanPeople([&](AgentId who, uint8_t&) { return people[who].walk != WalkPhase::None && !people[who].heldByDirector; });
    for (const ScanBlock& sb : scanBlocks)
    for (const AgentId who : sb.who) {
        Person& p = people[who];
        Agent& a = agentOf(who);
        const brain::StateRow& state = table.states[machine->agent(who).state];
        bool arrived = false, blocked = false;
        if (p.walk == WalkPhase::Routed) {
            if (a.moving) continue;
            // the pavements have brought them as near as they go: the last steps are walked straight
            const Real off = (p.target - a.pos).length();
            if (engine::atOrBefore(off, kWalkArrivedWithin, engine::kSamePoint)) arrived = true;
            else if (engine::atOrBefore(off, kBoardReach, engine::kSamePoint)) p.walk = WalkPhase::Straight;
            else blocked = true;
        }
        if (p.walk == WalkPhase::Straight && !arrived && !blocked) {
            if (p.steps.empty()) p.steps = stepsOffThePaths(sim, p.agent, a.pos, p.target);
            if (p.steps.empty() || sim.stepAgentToward(p.agent, p.steps.front(), travel.modes[p.way].speed, dt)) {
                if (!p.steps.empty()) p.steps.erase(p.steps.begin());
                arrived = p.steps.empty();
            }
        }
        if (!arrived && !blocked) continue;
        const Real short_ = (p.target - a.pos).length();
        haltWalker(who);
        if (state.skill != "walk") {
            // A WALK LEFT RUNNING when they are no longer walking (seen on the island: 26 in two minutes, #338); its report
            // would be an event their state does not have. Not reported; the first few are logged to find the cause.
            ++counts.staleWalks;
            if (counts.staleWalks <= 5)
                LOG_WARN << "[brain] " << p.name << ": a walk finished while in " << state.name << " (" << (p.level == brain::Detail::Far ? "far" : "near")
                         << "); the states before: " << traceTail(who);
            continue;
        }
        if (arrived) {
            ++counts.walksArrived;
            machine->post(who, state.clock);        // the event the walking state's skill ends it by
        } else {
            ++counts.walksBlocked;
            LOG_WARN << "[brain] " << p.name << ": the pavements end " << fmt("%.1f m", short_)
                     << " from where the walk ends; reported as blocked";
            machine->post(who, state.raises[0]);    // ...and the one it says it cannot be done by
        }
    }
}

// ---- Driving: a household's car (ADR-0758; was LabDrive) -- the entity, its space held and let go, its driver getting
// in and out, the turn in and the back out -- round the brain's LaneDrivingSkill, which drives it on the lanes ---------
struct CityBrain::Impl::HouseholdDriving : brain::DriveSkill {
    explicit HouseholdDriving(Impl& i) : im(i) {}
    Impl& im;

    // The person who has the car gets in. The car stays in its space until its trip begins.
    bool pullOut(CarRef ref, PlaceRef space) override {
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider) return false;
        const AgentId holder = im.keptOf(c).heldBy;
        if (holder != brain::kNoAgent && !im.aboard(c) && !im.getIn(holder, c)) return false;
        if (im.onRoad(c)) return true;   // left in a lane by an earlier trip: it sets off from there
        driving::PathPoint front;
        return im.fronts->kerbLane(space, c, front);
    }
    bool beginTrip(CarRef ref, AgentId person, PlaceRef fromSpace, PlaceRef toSpace, Real fractionDone) override {
        const Car c = im.car(ref);
        driving::PathPoint to;
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider || !im.fronts->kerbLane(toSpace, c, to)) return false;
        CityCarKept& k = im.keptOf(c);
        // AWAY, ITS DRIVER RAISED MID-DRIVE (ADR-0518): put that far along its route (tickMachine does it before the
        // raise; one raised another way -- everyone near at once -- is put here), never back in the space it left
        if (k.phase == CarPhase::Away && !im.putOnRoute(c, fromSpace, toSpace, fractionDone)) return false;
        // (raised mid-drive, the driver is not in it yet: they get in where it stands)
        if (k.heldBy < im.people.size() && !im.aboard(c) && !im.getIn(k.heldBy, c)) return false;
        k.tripPerson = person;
        k.tripFrom = fromSpace;
        k.tripTo = toSpace;
        if (im.onRoad(c)) {
            im.setPhase(c, CarPhase::OnRoad);
            k.tripWanted = false;
            if (!im.skill->beginTrip(ref, person, fromSpace, toSpace, 0)) return false;
            ++im.counts.tripsBegun;
            return true;
        }
        // in its space: it is placed beside the kerb lane when the lane is clear, and the trip begins then (it drives
        // out of the space on the driving's curve). Still turning into a driveway's stall, it turns in first, then
        // waits to back out (tickManoeuvres, ADR-0743).
        k.tripWanted = true;
        if (k.phase == CarPhase::Standing) im.setPhase(c, CarPhase::WaitingForRoom);
        return true;
    }
    void endTrip(CarRef ref) override {
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider) return;
        CityCarKept& k = im.keptOf(c);
        k.tripWanted = false;
        if (k.phase == CarPhase::WaitingForRoom) im.setPhase(c, CarPhase::Standing);
        im.backIn(c);
        im.skill->endTrip(ref);
    }
    // THE CAR LEAVES THE ROAD FOR `space` (the world gave it the space just now: takeSpace), once, as parking begins:
    // where the driving left it pulled in, or turned in up a driveway from the lane (parkInSpace). A car already off the
    // road -- the world stood it in the space, or it is turning in -- is left where it is (ADR-0742: this was called
    // again at the parking's end, and put every parked car where a car in its space stands: a small pop for a car the
    // driving had pulled in, a jump into its stall for one still on its way up a driveway or a car park's aisles).
    void park(CarRef ref, PlaceRef space) override {
        const Car c = im.car(ref);
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider) return;
        im.keptOf(c).tripWanted = false;
        if (im.onRoad(c)) im.parkInSpace(c, space);
    }
    // The trip now ends beside `toSpace`. A car that has not left its space yet sets off for there when it does; one
    // still sliding out has its trip begun to there when the slide ends; one on the road has its trip's end changed.
    bool changeDestination(CarRef ref, PlaceRef toSpace) override {
        const Car c = im.car(ref);
        driving::PathPoint to;
        if (!c.valid() || im.keptOf(c).heldBy == kOutsider || !im.fronts->kerbLane(toSpace, c, to)) return false;
        CityCarKept& k = im.keptOf(c);
        if (k.tripWanted) {
            k.tripTo = toSpace;
            ++im.counts.redirected;
            return true;
        }
        if (!im.onRoad(c) || !im.skill->changeDestination(ref, toSpace)) return false;
        k.tripTo = toSpace;
        ++im.counts.redirected;
        return true;
    }
    brain::BrainTime waitingToSetOffSince(CarRef ref) const override {
        // (ON ITS WAY OUT it is driving, not waiting -- down a garage's ramps a minute and more: it waits only when
        // it stands giving way to the street at the end, tickManoeuvres)
        const Car c = im.car(ref);
        return c.valid() ? im.keptOf(c).waitingSince : brain::kNever;
    }
};

// THE PERSON WHO HAS THE CAR GETS IN: into its driver's seat, which nobody else is in.
bool CityBrain::Impl::getIn(AgentId who, Car c) {
    const Agent& a = agentOf(who);
    if (a.inCar >= 0 || linkOf(c).driver >= 0) return false;
    // NO WALK GOES ON IN THE CAR. A walk of no length (the person already beside the car) is ended by the machine on
    // the spot while the walk skill still has it; stepped on from inside the car, it "arrived" seconds later and its
    // report ended whatever state the person was in by then (pulling_out, 3.6 s into its two minutes). With the person
    // a driver of a sim vehicle (before ADR-0444) the sim refused to step them, which hid it.
    haltWalker(who);
    seat(people[who].agent, c);   // (aboard from now: its holder's agent is at its wheel)
    ++counts.boarded;
    return true;
}

// ...AND GETS OUT, leaving the car exactly where it stands: out on the kerb side.
void CityBrain::Impl::getOut(AgentId who, Car c) {
    if (!aboard(c) || who >= people.size()) return;
    people[who].leftCarIn = keptOf(c).standing;
    unseat(people[who].agent, c, outOf(c));
    ++counts.alighted;
}

// IN THE DRIVER'S SEAT: the person is in the car from now (Agent::inCar), not drawn on foot, and not one of the
// walkers anybody senses; their own place follows the car's from now (followCars).
void CityBrain::Impl::seat(int agent, Car c) {
    Agent& a = sim.agents_[static_cast<std::size_t>(agent)];
    a.inCar = static_cast<int>(numberOf(c));
    a.pos = carPos(c);
    a.heading = carFacing(c);
    a.tickFromPos = a.pos;   // (a placement, not a motion)
    a.tickFromHeading = a.heading;
    a.indoors = false;
    a.moving = false;
    a.speed = 0;
    a.route = engine::roads::WalkRoute{};
    a.leg = 0;
    a.distOnLeg = 0;
    a.directedPace = 0;
    a.directedRide = Ride::None;
    a.state = Agent::State::Waiting;
    linkOf(c).driver = agent;
    sim.book_->book(driverSpot(c), agent);   // (the driver's seat: the car is the group, ADR-0578)
    touchCar(c);
    sim.grid_.remove(agent);
}

void CityBrain::Impl::unseat(int agent, Car c, Vec2 out) {
    Agent& a = sim.agents_[static_cast<std::size_t>(agent)];
    a.inCar = -1;
    a.pos = out;
    a.heading = carFacing(c);
    a.tickFromPos = out;
    a.tickFromHeading = a.heading;
    a.moving = false;
    a.speed = 0;
    a.route = engine::roads::WalkRoute{};
    a.leg = 0;
    a.distOnLeg = 0;
    a.state = Agent::State::Resting;
    if (linkOf(c).driver == agent) {
        linkOf(c).driver = -1;
        touchCar(c);
    }
    sim.book_->release(driverSpot(c), agent);
    sim.grid_.place(agent, out);
}

Vec2 CityBrain::Impl::outOf(Car c) const {
    Vec2 out;
    const Vec2 at = carPos(c);
    // beside its space; or, left in a lane (or nowhere a space is), on the sidewalk beside the road there
    if (!onRoad(c) && doorPoint(keptOf(c).standing, out)) return out;
    if (kerbSideOf(at, out)) return out;
    // (no sidewalk near: a step to the car's side, clear of the lanes, as the sim stands anyone getting out)
    const Vec2 h = carFacing(c);
    return sim.pushPoseClearOfLanes(at + Vec2(h.y, -h.x) * 2.0, 1.0);
}

// THE CAR IS AT `pos`, POINTING ALONG `heading` (drawn sliding between its space and the lane, or put down). Its height
// is left as it was: off the road the drawing stands it on the ground under it.
void CityBrain::Impl::writeCarPose(Car c, Vec2 pos, Vec2 heading, Real deckY) {
    touchCar(c);
    engine::Transform& t = poseOf(c);
    const bool onDeck = !std::isnan(deckY);
    setCarPose(t, pos, heading, onDeck ? deckY : t.position.y);
    if (onDeck && !ecs->has<CityCarOnDeck>(c)) ecs->add<CityCarOnDeck>(c, CityCarOnDeck{});
    else if (!onDeck && ecs->has<CityCarOnDeck>(c)) ecs->remove<CityCarOnDeck>(c);
    keptOf(c).spaceFront = driving::PathPoint();   // (moved by hand: not where the driving left it)
}

// ...PUT DOWN THERE: drawn from there this tick too (its PrevTransform with it), not slid there from where it was.
void CityBrain::Impl::standAt(Car c, Vec2 pos, Vec2 heading, Real deckY) {
    writeCarPose(c, pos, heading, deckY);
    if (engine::PrevTransform* prev = ecs->get<engine::PrevTransform>(c)) prev->value = poseOf(c);
}

// The space is the car's: it leaves the driving where the driving left it. Its trip ended there: the driving drove it
// in on its curve across (Driving::beginTrip's pullInOffset) and it came to rest in the space, its front within the
// arrival distance of the space's own place; it stays exactly there, and pulls out from there (CityCarKept::spaceFront).
// A car not in the space -- a trip begun too near it to pull in ended in the lane (the driving's
// KerbMoveCounts::stoppedInLane) -- is put where a car in the space stands, and counted. (Only for a car on the road:
// HouseholdDriving::park, ADR-0742; a far drive's end is takeSpace's.)
void CityBrain::Impl::parkInSpace(Car c, PlaceRef space) {
    engine::KerbSpacePose pose;
    Vec2 kerbward;
    if (!spacePose(space, pose, kerbward)) return;
    CityCarKept& kept = keptOf(c);
    // INTO A DRIVEWAY (ADR-0731): its trip ended in the lane before it; off the road there, and turned in along its way
    if (drivewayOf(space)) {
        const driving::CarId id = idOf(c);
        Vec2 at = carPos(c), dir = pose.facing;
        if (const driving::Car* on = d->car(id)) {
            const driving::CarPose cp = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *on);
            at = Vec2((cp.front.x + cp.rear.x) * Real(0.5), (cp.front.z + cp.rear.z) * Real(0.5));
            const Vec2 b(cp.body.x, cp.body.z);
            if (b.length() > 1e-6) dir = b * (1 / b.length());
            CarRef ref;
            ref.id = id.index;
            skill->endTrip(ref);
            d->removeCar(id);
            syncLane(c);
        }
        kept.spaceFront = driving::PathPoint();   // (the space is its own since takeSpace)
        kept.manoeuvreAt = at;
        kept.manoeuvreDir = dir;
        kept.manoeuvred = 0;
        setPhase(c, CarPhase::TurningIn);
        ++counts.parkedInSpace;
        return;
    }
    const driving::CarId id = idOf(c);
    driving::PathPoint front;
    bool pulledIn = false;
    if (const driving::Car* on = d->car(id)) {
        pulledIn = std::fabs(on->offset - fronts->kerbOffset(space)) <= kInSpaceWithin;
        front.path = on->path;
        front.along = on->along;
        CarRef ref;
        ref.id = id.index;
        skill->endTrip(ref);   // (harmless: the trip ended when the driving reported "parked")
        d->removeCar(id);
        syncLane(c);
    }
    if (pulledIn) {
        keptOf(c).spaceFront = front;
    } else {
        counts.worstKerbHandOver = std::max(counts.worstKerbHandOver, (carPos(c) - pose.at).length());
        ++counts.putInSpace;
        writeCarPose(c, pose.at, pose.facing, deckYOf(space));
    }
    setPhase(c, CarPhase::Standing);
    ++counts.parkedInSpace;
}

// A WRECK CLEARED (sitting 7; two-drivers-meeting-design.md section 8): the driving has taken it off the road; the
// car is reset (Glenn, 2026-12-14) -- towed to the free kerb space nearest its household's home (a tow truck later),
// and its household is told. No home known: the space nearest where it stood. No free space near: it stands there,
// stranded.
void CityBrain::Impl::towAway(Car c) {
    syncLane(c);
    CityCarKept& k = keptOf(c);
    setPhase(c, CarPhase::Standing);
    k.tripWanted = false;
    k.outingOf = brain::kNoAgent;   // (towed home: nobody's outing)
    k.spaceFront = driving::PathPoint();
    if (standInSpaceNear(c, homeOfCar(c))) ++counts.towed;
    tellHousehold(c, brain::kNoAgent);
}

// Where the car's household lives (the first member's home marker with one); none known: where the car is.
Vec2 CityBrain::Impl::homeOfCar(Car c) const {
    const int household = linkOf(c).household;
    if (household >= 0)
        for (const AgentId m : households[static_cast<std::size_t>(household)].members)
            if (m < people.size() && people[m].homeMarker >= 0) return markers[static_cast<std::size_t>(people[m].homeMarker)].stand;
    return carPos(c);
}

// THE DRIVER OF A CLEARED WRECK BEGINS AGAIN (Glenn, 2026-12-14: "the agent should either restart at home or the
// hospital"): indoors, at the hospital nearest the crash by a seeded roll of brain.lua after_crash (none in
// town: home), else at home -- in their intent's arriving state, with no plan (Machine::placeAt), so their day carries on
// from there. False: nowhere to put them (they get up and go on from the wreck, brain.lua `got_up`).
bool CityBrain::Impl::beginAgainAfterCrash(AgentId who) {
    if (!machine || who >= people.size() || people[who].agent < 0) return false;
    Person& p = people[who];
    Agent& a = agentOf(who);
    int at = -1;
    const double share = machine->table().crashPlaceShare;
    if (places && share > 0 && engine::unit24(engine::hashPair(static_cast<uint32_t>(who), static_cast<uint32_t>(tickNumber))) < share) {
        const uint32_t hospital = sim.placeKinds().tag(machine->table().crashPlaceTag);
        PlaceId nearest = kNoPlace;
        Real best = 0;
        for (std::size_t i = 0; hospital != 0 && i < places->places().size(); ++i) {
            const Place& pl = places->places()[i];
            if ((pl.tags & hospital) == 0) continue;
            const Real far = (pl.door - a.pos).length();
            if (nearest == kNoPlace || far < best) {
                nearest = static_cast<PlaceId>(i);
                best = far;
            }
        }
        if (nearest != kNoPlace) at = markerForPlace(nearest);
    }
    const bool toHospital = at >= 0;
    if (at < 0) at = p.homeMarker;
    if (at < 0) return false;
    if (at != p.homeMarker) takeSpot(at, who);
    const PlaceRef there = markerPlace(at, who);
    if (!there.valid()) return false;
    const BrainMarker& m = markers[static_cast<std::size_t>(at)];
    a.pos = spotAt(m, spotFor(at, who));
    a.tickFromPos = a.pos;
    sim.grid_.place(p.agent, a.pos);
    machine->placeAt(who, kindAt(who, false), there);
    p.atMarker = at;
    showBody(who);
    ++(toHospital ? counts.crashToHospital : counts.crashToHome);
    return true;
}

// THE CAR STANDS IN THE FREE KERB SPACE NEAREST `at` (a wreck towed; a car away with its far driver, who gave the drive
// up; a stranded car tried again): where a car in that space stands. The space is found as a driver's next space is
// (freeSpaceNear: one the car's class can be driven from, in its part of the road, not someone else's driveway -- before
// ADR-0744 any kerb space near was taken, one no car of its class could leave). None anywhere: it stands at `at`,
// stranded (nobody can drive it from there), nobody's outing (its owner plans without it, and it is no longer kept
// for them), and tickCars tries again each kStrandedRetry. Its phase is Standing either way.
bool CityBrain::Impl::standInSpaceNear(Car c, Vec2 at) {
    CityCarKept& k = keptOf(c);
    setPhase(c, CarPhase::Standing);
    CarRef ref;
    ref.id = numberOf(c);
    PlaceRef space;
    engine::KerbSpacePose pose;
    Vec2 kerbward;
    if (freeSpaceNear(at, ref, brain::kNoAgent, PlaceRef(), space) > 0 && spacePose(space, pose, kerbward)) {
        standIn(c, space);
        standAt(c, pose.at, pose.facing, deckYOf(space));
        k.stranded = false;
        return true;
    }
    if (!k.stranded) {
        standIn(c, pointPlace(at));
        standAt(c, at, carFacing(c));
        k.stranded = true;
        ++counts.stranded;
    }
    k.outingOf = brain::kNoAgent;
    return false;
}

// AWAY (ADR-0516): its far driver has set off and the clock drives it. It leaves its kerb space (free for another car
// from now) and, left in a lane by an earlier trip, the road; nothing draws it or sees it until it stands again.
void CityBrain::Impl::tickFarCars() {
    carsOnClock = 0;
    if (!skill || !skill->roads()) return;
    const BrainTime t = now();
    for (std::pair<const uint32_t, FarDrive>& fd : farDrives) {
        CarRef ref;
        ref.id = fd.first;
        const Car c = car(ref);
        if (!c.valid()) continue;
        const AgentId who = keptOf(c).heldBy;
        const bool onClock = ecs->has<CityCarOnClock>(c);
        const brain::AgentBrain* b = who < people.size() ? &machine->agent(who) : nullptr;
        // (only while its driver is on the leg it drives: before the clock has them set off, or after the drive, it
        // is nowhere, as before)
        if (!b || !b->travelling() || b->car != fd.first || b->stateDue == brain::kNever || b->stateDue <= b->stateEntered) {
            setOnClock(*ecs, c, false);
            continue;
        }
        PlaceRef from = machine->legStartPlace(*b), to;
        if (!from.valid()) from = keptOf(c).standing;
        to.id = b->legEnd[b->legNow];
        FarDrive& d = fd.second;
        const bool fresh = !d.asked || d.from != from.id || d.to != to.id;
        if (fresh) {   // (a new leg, or the drive sent somewhere else)
            d.asked = true;
            d.from = from.id;
            d.to = to.id;
            d.route = driving::Route();
            const std::chrono::steady_clock::time_point r0 = std::chrono::steady_clock::now();
            skill->routeFor(bodyOf(c).vehicleClass, from, to, d.route);
            cost.farDriveRoutes.add(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count());
        }
        // DRAWN AS A FAR BUS IS (the far tier's one pose and marking, ADR-0747): its state's share done, along its route
        const Real done = machine->stateShareDone(*b, t);
        Vec2 at = carPos(c), heading = carHeading(poseOf(c));
        if (!driving::poseOnClock(d.route, *skill->roads(), done, at, heading)) {
            setOnClock(*ecs, c, false);   // (no route: nowhere, as before)
            continue;
        }
        // (put down on its first pose -- not slid there from the space it left -- and slid between ticks after)
        if (fresh || !onClock) standAt(c, at, heading);
        else writeCarPose(c, at, heading);
        setOnClock(*ecs, c, true, done < 1);
        ++carsOnClock;
    }
}

void CityBrain::Impl::sendAway(Car c) {
    const driving::CarId id = idOf(c);
    if (d && d->car(id)) {
        CarRef ref;
        ref.id = id.index;
        skill->endTrip(ref);
        d->removeCar(id);
        syncLane(c);
    }
    leaveSpace(c);
    CityCarKept& k = keptOf(c);
    setPhase(c, CarPhase::Away);
    k.tripWanted = false;
    k.stranded = false;
    k.spaceFront = driving::PathPoint();
    ++counts.drivenByClock;
}

bool CityBrain::Impl::placeAwayCar(AgentId who) {
    const brain::AgentBrain& b = machine->agent(who);
    const BrainTime t = now();
    // (the clock has the drive done already: raised, they are caught up into parking, where the car takes its space)
    if (!b.travelling() || b.stateDue == brain::kNever || b.stateDue <= t || b.stateDue <= b.stateEntered) return true;
    CarRef ref;
    ref.id = b.car;
    const Car c = car(ref);
    PlaceRef from = machine->legStartPlace(b), to;
    if (!from.valid()) from = keptOf(c).standing;
    to.id = b.legEnd[b.legNow];
    return putOnRoute(c, from, to, machine->stateShareDone(b, t));
}

bool CityBrain::Impl::putOnRoute(Car c, PlaceRef from, PlaceRef to, Real fraction) {
    CarRef ref;
    ref.id = numberOf(c);
    if (!skill->placeAlong(ref, bodyOf(c).vehicleClass, from, to, fraction)) return false;
    syncLane(c);
    // ITS POSE IS THE DRIVING'S from now: put there, drawn from there (no slide from the space it last stood in)
    if (const driving::Car* on = d->car(idOf(c))) {
        const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *on);
        const Vec3 mid = (pose.front + pose.rear) * 0.5;
        standAt(c, Vec2(mid.x, mid.z), Vec2(pose.front.x - pose.rear.x, pose.front.z - pose.rear.z));
        // (never back where the drive began: counted if it is, as a fault)
        Vec2 start;
        if (positionOf(from, start) && (Vec2(mid.x, mid.z) - start).length() < kAtStartWithin) ++counts.raisedAtStart;
    }
    CityCarKept& k = keptOf(c);
    setPhase(c, CarPhase::OnRoad);
    k.stranded = false;
    ++counts.raisedOnRoute;
    return true;
}

bool CityBrain::Impl::drivingAway(AgentId who) const {
    const brain::AgentBrain& b = machine->agent(who);
    CarRef ref;
    ref.id = b.car;
    const Car c = car(ref);
    return c.valid() && keptOf(c).heldBy == who && keptOf(c).phase == CarPhase::Away;
}

void CityBrain::Impl::tickCars() {
    const bool tryStranded = now() >= nextStrandedTry;
    if (tryStranded) nextStrandedTry = now() + kStrandedRetryMillis;
    for (const Car c : cars) {
        CityCarKept& k = keptOf(c);
        if (k.heldBy == kOutsider) continue;   // somebody else's to move
        // STRANDED, AND NOBODY HAS IT (ADR-0744): towed to the free space nearest home, now and then until one is free.
        // (Before, nothing ever moved it again, and its owner, whose outing it was, never drove again.)
        if (tryStranded && k.stranded && k.heldBy == brain::kNoAgent && !onRoad(c)) {
            k.outingOf = brain::kNoAgent;   // (towed home: nobody's outing)
            if (standInSpaceNear(c, homeOfCar(c))) {
                ++counts.strandedRecovered;
                tellHousehold(c, brain::kNoAgent);
            }
            continue;
        }
        const driving::CarId id = idOf(c);
        CarRef ref;
        ref.id = id.index;
        // OUT OF A DRIVEWAY (ADR-0731): it backs out along its way at once; it gives way to the street at its end
        if (k.phase == CarPhase::WaitingForRoom) {
            if (const engine::ModelDriveway* dw = drivewayOf(k.standing)) {
                // (out of a car park's stall only while nobody is on the way in: ADR-0752)
                if (dw->shared && !wayOpenToLeave(*dw, c)) {
                    ++counts.heldForCar;
                    continue;
                }
                if (!(dw->shared ? parkExitEnd(*dw, k.manoeuvreAt, k.manoeuvreDir) : drivewayLaneEnd(*dw, k.manoeuvreAt, k.manoeuvreDir))) continue;
                k.manoeuvred = 0;
                setPhase(c, CarPhase::BackingOut);
                continue;
            }
        }
        if (k.phase == CarPhase::WaitingForRoom) {
            driving::PathPoint front;
            const Real length = lengthOf(c);
            if (k.spaceFront.path.valid()) front = k.spaceFront;   // (where the driving left it, pulling in)
            else if (!fronts->kerbLane(k.standing, c, front)) continue;
            if (!room->clear(front, length, manoeuvre().pullOutRoomBehind, manoeuvre().pullOutRoomAhead)) {
                ++counts.waitedForRoom;
            } else if (d->placeCarInSpace(id, bodyOf(c).vehicleClass, front, fronts->kerbOffset(k.standing))) {
                // placed standing in its space beside the kerb lane: its trip begins at once, and it drives out on
                // the driving's curve across
                counts.worstKerbHandOver = std::max(counts.worstKerbHandOver, awayFromDriving(c, carPos(c)));
                const driving::PathPoint keptFront = k.spaceFront;
                k.spaceFront = driving::PathPoint();
                setOffFrom(c, keptFront);
            }
        }
    }
}

bool CityBrain::Impl::parkExitFront(Car c, const engine::ModelDriveway& dw, driving::PathPoint& front) const {
    const engine::KerbLanePlace lane = model->drivewayExitLane(dw);
    if (!lane.valid()) return false;
    driving::PathPoint mid;
    mid.path = lane.path;
    mid.along = lane.along;
    return fronts->frontAt(mid, lengthOf(c), front);
}

bool CityBrain::Impl::setOffFrom(Car c, const driving::PathPoint& keptFront) {
    CityCarKept& k = keptOf(c);
    const driving::CarId id = idOf(c);
    CarRef ref;
    ref.id = id.index;
    syncLane(c);
    leaveSpace(c);
    setPhase(c, CarPhase::OnRoad);
    ++counts.pulledOut;
    if (!k.tripWanted) return true;
    k.tripWanted = false;
    // (no route: the driving queues its own "no route" for the person, which the skill passes on)
    if (skill->beginTrip(ref, k.tripPerson, k.tripFrom, k.tripTo, 0)) {
        ++counts.tripsBegun;
        return true;
    }
    // REFUSED BEFORE IT MOVED: back into its space, off the road -- left placed, it stood half in its space and listed in
    // the kerb lane for good, and the cars behind waited for room behind it (river_town, #326: a car whose space began
    // 1.5 m past junction 11). Out of a driveway: back in its stall.
    d->removeCar(id);
    syncLane(c);
    standIn(c, k.standing);
    k.spaceFront = keptFront;
    if (const engine::ModelDriveway* dw = drivewayOf(k.standing)) standAt(c, dw->stall, dw->inward, deckYOf(k.standing));
    setPhase(c, CarPhase::Standing);
    ++counts.refusedInSpace;
    return false;
}

void CityBrain::Impl::backIn(Car c) {
    CityCarKept& k = keptOf(c);
    if (k.phase != CarPhase::BackingOut) return;
    const engine::ModelDriveway* dw = drivewayOf(k.standing);
    if (!dw) return;
    k.manoeuvred = std::max(Real(0), drivewayWay(k.manoeuvreAt, k.manoeuvreDir, *dw).length() - k.manoeuvred);
    setPhase(c, CarPhase::TurningIn);
}

// CARS TURNING INTO AND BACKING OUT OF DRIVEWAYS (ADR-0731): each along its way at its speed, drawn where it is on it.
// Backing out it gives way to the street before its rear reaches the lane (the room the kerb's pull-out asks); at the
// lane end it is put on the road, facing the traffic, and its trip begins there.
// WHERE A MANOEUVRING CAR IS on its way, and which way it is moving (ADR-0752). False: it has no way.
bool CityBrain::Impl::manoeuvreState(Car c, ManoeuvreAt& out) const {
    const CityCarKept& k = keptOf(c);
    const engine::ModelDriveway* dw = drivewayOf(k.standing);
    if (!dw) return false;
    const DrivewayWay way = drivewayWay(k.manoeuvreAt, k.manoeuvreDir, *dw);
    const Real m = k.manoeuvred, len = way.length();
    const bool in = k.phase == CarPhase::TurningIn;
    const Real tNow = way.tOf(in ? m : len - m);
    // (the way it is moving: toward the point half its length on -- a step of 0.3 m read the way's first bend backward)
    const Real look = std::max(Real(0.3), lengthOf(c) * 0.5);
    const Real tNext = way.tOf(in ? std::min(len, m + look) : std::max(Real(0), len - m - look));
    out.at = way.at(tNow);
    const Vec2 moving = way.at(tNext) - out.at;
    out.moving = moving.length() > 1e-6 ? moving * (1 / moving.length()) : way.dir(tNow) * (in ? 1 : -1);
    out.y = way.yAt(tNow);
    // (up a garage's ramps or on a deck above its ground floor: off the walks, ADR-0736)
    out.overGround = !std::isnan(out.y) && dw->decked() && out.y > dw->viaY.front() + manoeuvre().deckAboveGround;
    out.site = dw->site;
    out.shared = dw->shared;
    out.entering = in;
    out.half = lengthOf(c) * 0.5;
    out.halfWidth = d->vehicleClasses().at(bodyOf(c).vehicleClass).width * 0.5;
    return true;
}

// ANOTHER CAR ON THE SAME WAY, JUST AHEAD (ADR-0752; ADR-0736 said two cars on one ramp passed through each other): a
// manoeuvring car holds while another's body is within its own half length, the other's and the gap kept, ahead of its
// middle the way it is moving, at its level. Two cars each ahead of the other (met head on): the one leaving the car
// park goes on, then the lower number -- the start rules (wayOpenToEnter, wayOpenToLeave) keep that rare.
bool CityBrain::Impl::carAheadOnWay(Car c, const ManoeuvreAt& me) const {
    const auto ahead = [&](const ManoeuvreAt& a, const ManoeuvreAt& b) {
        const bool sameLevel = std::isnan(a.y) || std::isnan(b.y) ? a.overGround == b.overGround : std::abs(a.y - b.y) < 2.0;
        if (!sameLevel) return false;
        const Vec2 rel = b.at - a.at;
        const Real along = rel.x * a.moving.x + rel.y * a.moving.y;
        const Real across = std::abs(rel.x * a.moving.y - rel.y * a.moving.x);
        // (along 0, side by side or one on the other: ahead of both, and the tie below lets one go)
        return along >= 0 && along < a.half + b.half + manoeuvre().carGap && across < a.halfWidth + b.halfWidth;
    };
    for (const uint32_t number : manoeuvring) {
        const Car o = carNumbered(static_cast<int>(number));
        if (!o.valid() || o == c) continue;
        ManoeuvreAt other;
        if (!manoeuvreState(o, other) || !ahead(me, other)) continue;
        if (ahead(other, me)) {   // (head on: one goes on)
            const bool mine = me.entering != other.entering ? !me.entering : numberOf(c) < number;
            if (mine) continue;
        }
        return true;
    }
    return false;
}

// THE START RULES on a car park's shared ways (ADR-0752): a car entering waits at the mouth while any car is leaving
// through the same car park; a car leaving waits in its stall while any car is on its way in (past the mouth). The ways
// in and out cross the same aisles and ramps, and one drawn line has no room for two cars passing.
bool CityBrain::Impl::wayOpenToEnter(const engine::ModelDriveway& dw, Car except) const {
    for (const uint32_t number : manoeuvring) {
        const Car o = carNumbered(static_cast<int>(number));
        if (!o.valid() || o == except || keptOf(o).phase != CarPhase::BackingOut) continue;
        const engine::ModelDriveway* odw = drivewayOf(keptOf(o).standing);
        if (odw && odw->shared && sameCarPark(*odw, dw)) return false;
    }
    return true;
}
bool CityBrain::Impl::wayOpenToLeave(const engine::ModelDriveway& dw, Car except) const {
    for (const uint32_t number : manoeuvring) {
        const Car o = carNumbered(static_cast<int>(number));
        if (!o.valid() || o == except || keptOf(o).phase != CarPhase::TurningIn || keptOf(o).manoeuvred <= 0) continue;
        const engine::ModelDriveway* odw = drivewayOf(keptOf(o).standing);
        if (odw && odw->shared && sameCarPark(*odw, dw)) return false;
    }
    return true;
}

void CityBrain::Impl::tickManoeuvres(Real dt) {
    const BrainPeopleRules::Manoeuvre& mv = manoeuvre();
    // (a copy: a car done with its manoeuvre leaves the set as it is walked)
    const std::vector<uint32_t> numbers(manoeuvring.begin(), manoeuvring.end());
    for (const uint32_t number : numbers) {
        const Car c = carNumbered(static_cast<int>(number));
        if (!c.valid()) continue;
        CityCarKept& k = keptOf(c);
        if (k.phase != CarPhase::TurningIn && k.phase != CarPhase::BackingOut) continue;
        const engine::ModelDriveway* dw = drivewayOf(k.standing);
        if (!dw) {
            setPhase(c, CarPhase::Standing);
            continue;
        }
        const DrivewayWay way = drivewayWay(k.manoeuvreAt, k.manoeuvreDir, *dw);
        ManoeuvreAt me;
        if (!manoeuvreState(c, me)) continue;
        // SOMEONE ON FOOT IN THE WAY (a car park's aisles are walked: ADR-0734): a car turning in or backing out holds
        // while anyone stands or walks just past its leading end, the way it is moving. (Up a garage's ramps or on a
        // deck above its ground floor nobody is on foot: the walks reach only its ground floor, ADR-0736.)
        if (!me.overGround && walkerNear(me.at + me.moving * (me.half + mv.clear * 0.5), mv.clear)) {
            ++counts.heldForWalker;
            continue;
        }
        // ANOTHER CAR IN THE WAY, or a car park's way not yet open to it (ADR-0752)
        if (carAheadOnWay(c, me) || (k.phase == CarPhase::TurningIn && dw->shared && k.manoeuvred <= 0 && !wayOpenToEnter(*dw, c))) {
            ++counts.heldForCar;
            continue;
        }
        if (k.phase == CarPhase::TurningIn) {
            // up to its garage's doorway and no further while the door is down (its nose ahead of its middle)
            const Real step = mv.turnInSpeed * dt;
            if (!doorUp(*dw) && way.length() - (k.manoeuvred + step) < dw->garage + mv.doorwayNose) continue;
            k.manoeuvred += step;
            if (k.manoeuvred >= way.length()) {
                writeCarPose(c, dw->stall, dw->inward, deckYOf(k.standing));
                // IN ITS STALL WITH A TRIP WANTED (ADR-0743): a driver took it while it turned in (beginTrip leaves a
                // car turning in to finish): it waits to back out again, as a car given a trip in its stall does. (It
                // stood, its trip wanted, for good: nothing else sets a standing car off.)
                setPhase(c, k.tripWanted ? CarPhase::WaitingForRoom : CarPhase::Standing);
                ++counts.turnedIn;
            } else {
                const Real t = way.tOf(k.manoeuvred);
                writeCarPose(c, way.at(t), way.dir(t), way.yAt(t));
            }
            continue;
        }
        // BACKING OUT: `manoeuvred` metres from the stall -- out of its garage only under a door that is up. Out of a
        // car park's stall it backs only as far as its aisle, its nose swinging round to the way out, and drives out
        // forward through the gate into the lane past the entrance.
        if (!doorUp(*dw)) continue;
        driving::PathPoint front;
        const bool laneKnown = dw->shared ? parkExitFront(c, *dw, front) : fronts->kerbLane(k.standing, c, front);
        const Real left = way.length() - k.manoeuvred;
        if (left <= mv.giveWayAt && laneKnown && !room->clear(front, lengthOf(c), mv.pullOutRoomBehind, mv.pullOutRoomAhead)) {
            ++counts.waitedForRoom;   // (giving way to the street)
            if (k.waitingSince == brain::kNever) k.waitingSince = now();
            continue;
        }
        k.waitingSince = brain::kNever;
        const Real backOnly = dw->shared && !dw->via.empty() ? (dw->stall - dw->via.back()).length() : way.length();
        k.manoeuvred = std::min(way.length(), k.manoeuvred + (k.manoeuvred < backOnly ? mv.backOutSpeed : mv.turnInSpeed) * dt);
        const Real t = way.tOf(way.length() - k.manoeuvred);
        if (k.manoeuvred < backOnly) {   // (reversing: its nose toward the stall, swinging toward the way out)
            const Vec2 outNose = Vec2() - way.dir(way.tOf(way.length() - backOnly - Real(0.5)));
            Real a = dw->shared ? std::clamp(k.manoeuvred / std::max(backOnly, Real(1e-6)), Real(0), Real(1)) : 0;
            a = a * a * (3 - 2 * a);
            const Vec2 nose = way.dir(t) * (1 - a) + outNose * a;
            writeCarPose(c, way.at(t), nose.length() > 1e-6 ? nose * (1 / nose.length()) : way.dir(t), way.yAt(t));
        } else {
            writeCarPose(c, way.at(t), Vec2() - way.dir(t), way.yAt(t));   // (forward, out)
        }
        if (k.manoeuvred < way.length()) continue;
        if (!laneKnown) {   // (no lane to join: back in)
            standAt(c, dw->stall, dw->inward, deckYOf(k.standing));
            setPhase(c, CarPhase::Standing);
            continue;
        }
        if (d->placeCarInSpace(idOf(c), bodyOf(c).vehicleClass, front, 0)) {
            counts.worstKerbHandOver = std::max(counts.worstKerbHandOver, awayFromDriving(c, carPos(c)));
            ++counts.backedOut;
            setOffFrom(c, driving::PathPoint());
        } else {
            // REFUSED at the lane's end (ADR-0750, review P3-11): it waits there, and the wait reaches its driver as
            // `blocked` like any wait for room (it tried again for ever, its driver never told)
            ++counts.backOutRefused;
            if (k.waitingSince == brain::kNever) k.waitingSince = now();
        }
    }
}

// A DAY TABLE: once the person has been where they wanted to be for that stop's minutes, they want to be at the next.
void CityBrain::Impl::tickDay(AgentId who) {
    Person& p = people[who];
    if (!p.dayOn || p.day.empty()) return;
    const brain::AgentBrain& a = machine->agent(who);
    if (a.travelling() || a.state != table.intents[a.intentKind].arrive) return;
    const std::size_t at = p.dayAt < 0 ? p.day.size() - 1 : static_cast<std::size_t>(p.dayAt);
    if (now() - a.stateEntered < p.day[at].dwell) return;
    p.dayAt = static_cast<int>((at + 1) % p.day.size());
    PlaceRef next = p.day[static_cast<std::size_t>(p.dayAt)].place;
    // (a place they found no way to, while that still holds: the one of its kind they chose instead, ADR-0754)
    if (isMarker(next) && markerIndex(next) < markers.size())
        if (const int instead = insteadOf(who, markerIndex(next)); instead >= 0) {
            const PlaceRef there = markerPlace(instead, who);
            if (there.valid()) next = there;
        }
    machine->setIntent(who, p.intentKind, next);
}

// A MARKER, resolved against the road model (a level's, or one a role's day makes for a place).
int CityBrain::Impl::addMarker(const engine::CityMarker& spec) {
    const std::unordered_map<std::string, int>::const_iterator known = markerByName.find(spec.name);
    if (known != markerByName.end()) return known->second;
    if (markers.size() > kMarkerIndexMask) return -1;
    BrainMarker m;
    m.name = spec.name;
    m.kind = spec.kind;
    m.place = placeOfMarkerName(spec.name);
    m.stated = spec.stated;
    if (spec.stated) {
        for (std::size_t st = 0; st < model->streets.size(); ++st)
            if (model->streets[st].id == spec.street)
                m.frontage = model->frontageOn(engine::ModelStreetId(static_cast<uint32_t>(st)), spec.station, spec.dir);
    } else {
        m.frontage = model->frontageAt(Vec2(spec.x, spec.z));
    }
    if (!m.frontage.valid() || !m.frontage.street.valid() || !model->sidewalkBeside(m.frontage, m.stand)) return -1;
    // the post: beside the ring, half-way between away from the road and along the street (city_brain.h)
    const Vec2 away = unit(m.stand - m.frontage.on, Vec2(1, 0));
    m.post = m.stand + unit(away + engine::perp(away), away) * kMarkerPostOffset;
    markers.push_back(m);
    markerByName.emplace(m.name, static_cast<int>(markers.size() - 1));
    return static_cast<int>(markers.size() - 1);
}

int CityBrain::Impl::markerForPlace(PlaceId id) {
    if (!places || id == kNoPlace || static_cast<std::size_t>(id) >= places->places().size()) return -1;
    return addMarker(placeMarkerSpec((*places)[id], id, *model));
}

// A point of the sim's walking network (a corner, a path in a park): the frontage nearest it.
int CityBrain::Impl::markerForNode(int node) {
    if (node < 0 || node >= sim.walkPoints_.nodeCount()) return -1;
    engine::CityMarker m;
    m.name = "node_" + std::to_string(node);
    const Vec2 at = sim.walkPoints_.nodes[static_cast<std::size_t>(node)];
    m.x = at.x;
    m.z = at.y;
    return addMarker(m);
}

// THE LEVEL A PERSON SHOULD RUN AT (ADR-0493). Near: within the promote radius of the player, or someone the brain cannot
// yet run far -- anyone held by a director. Far: beyond the demote radius. Between: as they are. A driver is lowered and
// raised like anyone (ADR-0517: lowered, their car leaves the road and the clock drives the rest of the leg; ADR-0518:
// raised, it is put that far along its route first, tickMachine).
brain::Detail CityBrain::Impl::detailWanted(AgentId who) const {
    const Person& p = people[who];
    if (p.heldByDirector || static_cast<int>(who) == watched) return brain::Detail::Near;
    // (a far walker the crowd draws is where the crowd has them, on their route: judged by the straight line between
    // the leg's ends instead, a walk whose line passes inside the ring and whose route does not raised and lowered its
    // walker over and over)
    const Agent& body = sim.agents_[static_cast<std::size_t>(p.agent)];
    Vec2 at = p.level != brain::Detail::Far ? body.pos : body.farWalk ? farWalkPoint(body) : machine->whereIs(who, now());
    // (a far driver is where their car is drawn on its route, ADR-0738 -- judged so for the reason a far walker is)
    if (p.level == brain::Detail::Far) {
        const brain::AgentBrain& b = machine->agent(who);
        CarRef ref;
        ref.id = b.car;
        if (b.travelling() && b.car != CarRef::kNone) {
            const Car c = car(ref);
            if (c.valid() && keptOf(c).heldBy == who && ecs->has<CityCarOnClock>(c)) at = carPos(c);
        }
    }
    const Real away = (at - sim.tierCenter()).length();
    if (away < sim.pedPromoteRadius) return brain::Detail::Near;
    if (away > sim.pedDemoteRadius) return brain::Detail::Far;
    return p.level;
}

// A FAR PERSON'S BODY: where the brain says they are. On a leg they are not drawn (the sim's `indoors`: a far traveller
// is out of sight); at a place they stand at it, as a near person would.
// A FAR PERSON'S WALK, DRAWN (ADR-0495): when a far person's walking leg begins (or they are lowered on one), their
// agent is given the walk route from where they are to the leg's end, at the speed that arrives when the brain's clock
// says, from now: the GPU crowd moves and draws them along it (Agent::farWalk). Off it again when the leg ends or they
// are raised. Their body stays hidden; the sim does not move them.
void CityBrain::Impl::farWalkDrawn(AgentId who) {
    Person& p = people[who];
    Agent& a = agentOf(who);
    const brain::AgentBrain& b = machine->agent(who);
    const bool walking = b.travelling() && table.states[b.state].skill == "walk";
    if (!walking) {
        if (a.farWalk) {
            a.farWalk = false;
            a.route = engine::roads::WalkRoute{};
            sim.crowdChanged(p.agent);
        }
        return;
    }
    if (a.farWalk && p.farWalkSince == b.stateEntered) return;   // (this walk's route is given already)
    p.farWalkSince = b.stateEntered;
    Vec2 end;
    engine::WalkPoint from, to;
    engine::roads::WalkRoute r;
    if (machine->legEnd(b, end) && sim.walkJoin(a.pos, from) && sim.walkJoin(end, to)) {
        const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        r = engine::roads::findWalkRoute(*sim.roads(), sim.walker_, from, to);
        cost.farWalkRoutes.add(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    const Real left = b.stateDue == brain::kNever || b.stateDue <= now() ? Real(0) : static_cast<Real>(b.stateDue - now()) / kMillis;
    if (!r.found || r.steps.empty() || !(r.metres > 0) || !(left > 0)) {
        if (a.farWalk) sim.crowdChanged(p.agent);
        a.farWalk = false;
        a.route = engine::roads::WalkRoute{};
        return;
    }
    a.route = std::move(r);
    a.leadInLen = a.leadOutLen = 0;   // (out of sight: on and off at the route's own ends)
    a.leg = 0;
    a.distOnLeg = 0;
    a.speed = a.route.metres / left;
    a.vLastTick = sim.seconds();
    a.farWalk = true;
    sim.crowdChanged(p.agent);
}

// RAISED: the body where the brain has them -- along the route the crowd was drawing them on, else where the clock puts
// them -- and seen, and off the crowd.
void CityBrain::Impl::raiseBody(AgentId who) {
    Agent& a = agentOf(who);
    if (a.farWalk) {
        const Vec2 at = farWalkPoint(a);
        a.farWalk = false;
        a.route = engine::roads::WalkRoute{};
        a.speed = 0;
        sim.crowdChanged(people[who].agent);
        a.pos = at;
        a.tickFromPos = at;
        sim.grid_.place(people[who].agent, a.pos);
        a.moving = false;
    } else {
        placeFarBody(who);
        if (a.farWalk) {   // (they are near from now: their skill takes up the walk, not the crowd)
            a.farWalk = false;
            a.route = engine::roads::WalkRoute{};
            a.speed = 0;
            sim.crowdChanged(people[who].agent);
        }
    }
    a.indoors = false;
}

// Where a far walker drawn by the crowd is now: along their route at their speed since it began (farWalkDrawn).
Vec2 CityBrain::Impl::farWalkPoint(const Agent& a) const {
    Real go = std::max(Real(0), static_cast<Real>(sim.seconds() - a.vLastTick)) * a.speed;
    const engine::LaneGraph& G = sim.roads()->laneLevel;
    Vec2 last = a.pos;
    for (const engine::roads::WalkStep& s : a.route.steps) {
        const Real along = std::fabs(s.to - s.from);
        if (go <= along) return G.pointAt(s.walk, s.from + (s.forward ? go : -go));
        go -= along;
        last = G.pointAt(s.walk, s.to);
    }
    return last;
}

void CityBrain::Impl::placeFarBody(AgentId who, bool justLowered) {
    Person& p = people[who];
    Agent& a = agentOf(who);
    const brain::AgentBrain& b = machine->agent(who);
    // A FAR PERSON SITS IN NO CAR (ADR-0517): lowered at the wheel, they leave its seat (the car stays theirs, away or
    // in its space); the clock has them from here
    if (a.inCar >= 0) {
        const Car c = carNumbered(a.inCar);
        if (c.valid()) unseat(p.agent, c, a.pos);
        a.inCar = -1;
    }
    // (on a walk the crowd is drawing already, the body is left where the walk began: the crowd moves them; just
    // lowered part-way along a walk, they are where their near walk had got to, and the crowd goes on from there)
    const bool sameWalk = a.farWalk && p.farWalkSince == b.stateEntered && b.travelling();
    const bool walkingOn = justLowered && b.travelling() && table.states[b.state].skill == "walk";
    if (!sameWalk && !walkingOn && a.seatPhase == 0) {   // (one on a seat or in a group stays there, ADR-0512)
        const Vec2 at = machine->whereIs(who, now());
        if ((at - a.pos).length() > engine::kSamePoint) {
            a.pos = at;
            a.tickFromPos = at;
            sim.grid_.place(p.agent, a.pos);
        }
        a.moving = false;
        a.speed = 0;
    }
    a.indoors = b.travelling() || !table.states[b.state].seen;
    farWalkDrawn(who);
}

// A STATE THE PERSON IS OUT OF SIGHT IN (brain.lua `seen = false`: indoors): their body is not drawn while in it, and is
// again once they leave it (a walk, a far traveller's own rule, sets it as it goes on).
void CityBrain::Impl::showBody(AgentId who) {
    Person& p = people[who];
    const bool seen = table.states[machine->agent(who).state].seen;
    if (!seen) {
        agentOf(who).indoors = true;
        p.unseen = true;
    } else if (p.unseen) {
        p.unseen = false;
        if (!(p.level == brain::Detail::Far && machine->agent(who).travelling())) agentOf(who).indoors = false;
    }
}

void CityBrain::Impl::tickMachine() {
    const std::vector<AgentId>& answered = machine->answerEvents();
    // (an event can change a state -- an arrival indoors -- with no step to follow it: the body shown or hidden now; a
    // near person arrived indoors and stepped no more stood on their spot at the marker, on river_town in the road)
    for (const AgentId who : answered)
        if (who < people.size() && !farOf[who]) showBody(who);
    // A NEAR PERSON WITH NOTHING TO DO THIS TICK is not stepped (ADR-0496): their state has no work of its own each tick
    // and its clock is not due (Machine::step would only run that clock). The island's 7,000 near people cost 7.5 ms.
    const BrainTime t = now();
    const auto nearBusy = [&](AgentId who) {
        const brain::AgentBrain& b = machine->agent(who);
        if (table.states[b.state].fns.step) return true;
        const BrainTime due = machine->nextAttention(who);
        return due != brain::kNever && due <= t;
    };
    // HEADLESS (no player, no tier centre): everybody near, as before attention
    if (!sim.hasTierCenter()) {
        for (AgentId who = 0; who < people.size(); ++who) {
            if (!nearBusy(who)) continue;
            machine->step(who, brain::Detail::Near);
            showBody(who);
        }
        return;
    }
    // (the people an event was answered for: a far one is visited now, and their day read)
    for (const AgentId who : answered)
        if (who < people.size() && farOf[who]) {
            dueOf[who] = t;
            dayGateOf[who] = 0;
        }
    // ONE SHARE OF THE PEOPLE has their distance looked at this tick (every kDetailTurns-th, in turn), and is raised or
    // lowered; the scan below passes over whoever was (steppedNow)
    const uint32_t turn = detailTurn++ % kDetailTurns;
    changedNow.clear();
    // (each one's wanted level decided on the job pool, read-only, into its slot; the raises and lowers below, in person
    // order: ADR-0572)
    const std::size_t turnCount = people.size() > turn ? (people.size() - turn + kDetailTurns - 1) / kDetailTurns : 0;
    turnWanted.assign(turnCount, 0);
    engine::sim_phase::decide(static_cast<int>(turnCount), [&](int k) {
        turnWanted[static_cast<std::size_t>(k)] =
            static_cast<uint8_t>(detailWanted(static_cast<AgentId>(turn + static_cast<std::size_t>(k) * kDetailTurns)));
    });
    for (AgentId who = turn; who < people.size(); who += kDetailTurns) {
        Person& p = people[who];
        const brain::Detail level = static_cast<brain::Detail>(turnWanted[(who - turn) / kDetailTurns]);
        if (level == p.level) continue;
        if (level == brain::Detail::Near) {
            // A FAR DRIVER RAISED MID-DRIVE (ADR-0518): their car is put as far along its route as the clock has it first;
            // with no room there, they stay far, and are tried again at their next turn
            const std::chrono::steady_clock::time_point tRaise = std::chrono::steady_clock::now();
            const bool away = drivingAway(who);
            const bool awayNotPlaced = away && !placeAwayCar(who);
            if (away)
                cost.raisedCars.add(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tRaise).count());
            if (awayNotPlaced) {
                ++counts.raiseWaited;
                continue;
            }
            raiseBody(who);   // (raised: their body where the clock has them, then the skill takes up the leg)
            ++counts.raised;
        } else {
            ++counts.lowered;
        }
        machine->step(who, level);
        setLevel(who, level);
        if (level == brain::Detail::Far) {
            placeFarBody(who, true);
            dueOf[who] = machine->nextAttention(who);
        }
        showBody(who);
        changedNow.push_back(who);
    }
    // THE SCAN, over the compact arrays: near people with something to do this tick, far people whose clock is due --
    // found on the job pool (scanPeople, read-only), stepped below in person order (ADR-0572). (A step changes only the
    // stepped person's record and posts its events for the next tick's answers, so who is due is the same whether
    // asked before the steps or between them.)
    scanPeople([&](AgentId who, uint8_t& far) {
        if (std::binary_search(changedNow.begin(), changedNow.end(), who)) return false;   // (changedNow is in person order)
        if (!farOf[who]) return nearBusy(who);
        far = 1;
        return dueOf[who] != brain::kNever && dueOf[who] <= t;
    });
    for (const ScanBlock& sb : scanBlocks)
    for (std::size_t k = 0; k < sb.who.size(); ++k) {
        const AgentId who = sb.who[k];
        if (!sb.far[k]) {
            machine->step(who, brain::Detail::Near);
            showBody(who);
            continue;
        }
        machine->step(who, brain::Detail::Far);
        dayGateOf[who] = 0;
        ++counts.farVisits;
        placeFarBody(who);
        dueOf[who] = machine->nextAttention(who);
        showBody(who);
    }
}

// The level a person runs at, and its compact copy for the scans (farOf); their day is read again at once.
void CityBrain::Impl::setLevel(AgentId who, brain::Detail level) {
    people[who].level = level;
    farOf[who] = level == brain::Detail::Far ? 1 : 0;
    agentOf(who).brainFar = level == brain::Detail::Far;
    dayGateOf[who] = 0;
}

void CityBrain::Impl::weigh(AgentId who, const Agent& a, const std::string& want, const std::vector<int>& rows,
                            std::vector<double>& weights) {
    weights.assign(rows.size(), 0.0);
#ifdef RT_ENABLE_SCRIPTING
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    const engine::NeedsScore::Person p = needsPerson(who, a, want);
    std::string err;
    score.score(p, sim.activityCatalog(), rows, weights, &err);
    if (!err.empty() && !scoreFailed) {
        scoreFailed = true;
        LOG_WARN << "[citybrain] " << err << " (that choice, and any like it, goes unweighed: nowhere)";
    }
    ++cost.choices;
    cost.chooseMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
#else
    (void)who; (void)a; (void)want;
#endif
}

#ifdef RT_ENABLE_SCRIPTING
engine::NeedsScore::Person CityBrain::Impl::needsPerson(AgentId who, const Agent& a, const std::string& want) const {
    engine::NeedsScore::Person p;
    p.want = want;
    p.role = sim.roleName(a);
    p.hour = sim.clockHours_;
    const double now = sim.clockTotalHours_;
    const citysim::NeedsCatalog& c = needs.catalog();
    if (who >= needs.people()) return p;   // (a warm start: no meters yet)
    for (std::size_t n = 0; n < c.needs.size(); ++n) {
        p.meters.push_back({c.needs[n].name, needs.value(who, static_cast<int>(n), now)});
        p.lows.push_back({c.needs[n].name, c.needs[n].low});
    }
    for (std::size_t t = 0; t < c.traits.size(); ++t) p.traits.push_back({c.traits[t].name, needs.trait(who, static_cast<int>(t))});
    const CitySim::WeatherHere w = sim.weatherAt(a.pos);   // (the weather where they are: ADR-0728)
    p.weather = {{"feels_like", w.feelsLikeC}, {"rain", w.rainMmH}, {"sun", w.sun}, {"humidity", w.humidity}};
    // what they have done lately (ADR-0725): each row in their visits, minutes since they left it (the latest)
    const ActivityCatalog& cat = sim.activityCatalog();
    if (who < visits.size())
        for (uint32_t k = 0; k < std::min<uint32_t>(visitCount[who], kVisitsKept); ++k) {
            const uint32_t row = visitRow(visits[who][k]);
            if (row >= cat.defs.size()) continue;
            bool listed = false;
            for (const std::pair<std::string, float>& r : p.recent) listed = listed || r.first == cat.defs[row].name;
            if (listed) continue;
            const int since = minutesSinceLeft(who, [row](uint64_t v) { return visitRow(v) == row; });
            if (since >= 0) p.recent.push_back({cat.defs[row].name, static_cast<float>(since)});
        }
    return p;
}
#endif

bool CityBrain::Impl::keepsFirm(AgentId who, const Agent& a, const GoalState& s) {
#ifdef RT_ENABLE_SCRIPTING
    if (who >= needs.people() || !score.loaded()) return true;
    std::string err;
    const double chance = score.keep(needsPerson(who, a, goalWant(s).empty() ? std::string("work") : goalWant(s)),
                                     s.target == GoalTarget::Work ? "work" : "campus", 1.0, &err);
    if (!err.empty() && !scoreFailed) {
        scoreFailed = true;
        LOG_WARN << "[citybrain] " << err << " (firm entries are kept)";
    }
    // the roll: theirs for this hour of the sim (the same answer asked twice in an hour)
    const uint32_t hour = static_cast<uint32_t>(std::floor(sim.clockTotalHours_));
    const double roll = engine::unit24(engine::hashCell(static_cast<uint32_t>(who), hour, 0x6b656570u));   // ("keep")
    return roll < chance;
#else
    (void)who; (void)a; (void)s;
    return true;
#endif
}

std::string CityBrain::Impl::looseEnd(AgentId who, const Agent& a, Real freeHours) {
#ifdef RT_ENABLE_SCRIPTING
    if (who >= needs.people() || !score.loaded()) return std::string();
    // (only someone with a meter below its mark is asked: the rest have no loose end)
    const double now = sim.clockTotalHours_;
    bool low = false;
    for (std::size_t n = 0; n < needs.needCount() && !low; ++n) low = needs.low(who, static_cast<int>(n), now);
    if (!low) return std::string();
    engine::NeedsScore::Person p = needsPerson(who, a, "need");
    p.free = freeHours;
    std::string err;
    const std::string want = score.gap(p, &err);
    if (!err.empty() && !scoreFailed) {
        scoreFailed = true;
        LOG_WARN << "[citybrain] " << err << " (no loose ends)";
    }
    return want;
#else
    (void)who; (void)a; (void)freeHours;
    return std::string();
#endif
}

void CityBrain::Impl::refill(AgentId who, int activity) {
    const ActivityCatalog& cat = sim.activityCatalog();
    if (activity < 0 || activity >= static_cast<int>(cat.defs.size()) || who >= needs.people()) return;
    const double now = sim.clockTotalHours_;
    for (const std::pair<std::string, double>& r : cat.defs[static_cast<std::size_t>(activity)].refills) {
        const int n = needs.catalog().need(r.first);
        if (n >= 0) needs.set(who, n, needs.value(who, n, now) + static_cast<float>(r.second), now);
    }
}

// THEIR ROLE'S DAY (ADR-0491): the sim's own table for their role (roles.lua, buildDayTable), run here on the sim's
// clock with the sim's own reading of it (CitySim::restEvents: the work window, the evening, the stop's length) and the
// sim's own choosers (choosePickedNode: lunch, an outing, a campus break, an activity, the errand). A GoTo state is a
// marker they want to be at: Home is their home's, Work their job's place, a pick its venue's place or the frontage
// nearest its point. Arriving there is the state's Arrived; the brain finding no way there is its NoRoute.
// They do not take a pick's seat or join its group (#334): the pick's hold is let go and they stand at the marker.
void CityBrain::Impl::tickRoleDay(AgentId who, Real dtHours) {
    Person& p = people[who];
    if (!p.roleDay || !p.dayOn || p.heldByDirector) return;
    Agent& a = agentOf(who);
    const GoalTable& t = sim.tableFor(a);
    if (a.goal < 0 || a.goal >= t.stateCount()) return;
    const GoalState& s = t.state(a.goal);
    const brain::AgentBrain& b = machine->agent(who);
    if (s.action == GoalAction::GoTo) {
        ++cost.goToReads;
        // (a far person on their way: nothing changes for them but when the brain visits them; their day is not read
        // until then -- tickMachine opens the gate)
        struct GateAfter {
            CityBrain::Impl& im;
            AgentId who;
            ~GateAfter() {
                const Person& q = im.people[who];
                if (im.farOf[who] && q.dayMarker >= 0) im.dayGateOf[who] = std::numeric_limits<double>::infinity();
            }
        } gate{*this, who};
        if (p.dayMarker < 0) {
            // THE PLANNING BUDGET (ADR-0529): a day sets out in its turn -- the tick's planning budget not yet spent and
            // nobody waiting ahead of them -- or waits in the machine's one planning queue (near people first, then far
            // in the order they asked), their day not read meanwhile (the island's 115k all due out at once were each
            // read every tick, 5 ms of it); its choice of place is spent from the budget too. (Before: no more than 8
            // set-outs a tick, which the island met every tick.)
            if (!machine->planTurn(who)) {
                if (!p.waitingToSetOut) {
                    p.waitingToSetOut = true;
                    machine->queueHostPlan(who);
                }
                dayGateOf[who] = std::numeric_limits<double>::infinity();
                return;
            }
            p.waitingToSetOut = false;
            const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            // A LOOSE END'S STOP (ADR-0688): for the meter it was gone out for
            if (s.want == "need") {
                GoalState forIt = s;
                forIt.want = p.looseEnd >= 0 && p.looseEnd < static_cast<int>(needs.needCount())
                                 ? needs.catalog().needs[static_cast<std::size_t>(p.looseEnd)].name
                                 : std::string("any");
                setOut(who, forIt);
            } else {
                setOut(who, s);
            }
            const double setOutMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            cost.setOutMs += setOutMs;
            cost.worstSetOutMs = std::max(cost.worstSetOutMs, setOutMs);
            if (p.dayMarker >= 0) machine->promisePlan(who);   // (its plan in the same turn)
            return;
        }
        // (their place at the marker is asked only once they stand arrived somewhere: asked of everyone on their way it
        // was a search of the spots given out, 1,400 a tick on the island, ADR-0535)
        // (...and their intent answered: one still waiting their turn to plan is in the state they set out from, ADR-0529.
        // Asked of the machine: by the times instead -- entered since the intent began -- an intent answered with no leg
        // at the instant it was set was never taken for arrived, and that day stood still)
        if (!b.travelling() && b.state == table.intents[b.intentKind].arrive && !machine->intentPending(who) &&
            b.intentTarget == markerPlace(p.dayMarker, who).id) {
            ++counts.dayArrivals;
            if (p.dayVenue >= 0 && p.dayVenue < static_cast<int>(sim.venues_.size()) &&
                !sim.venues_[static_cast<std::size_t>(p.dayVenue)].openAt(sim.clockHours_))
                ++counts.dayArrivedShut;
            if (s.target == GoalTarget::Work && a.workPlace != kNoPlace) {
                ++counts.dayToWork;
                if (!sim.inWorkWindow(a)) ++counts.dayToWorkOffShift;
            }
            // HOW LONG THEY STAY: a visit's own length (CitySim::visitHours), a pause on a walk round the block, else
            // the state's
            a.restDwell = p.dayVenue >= 0 || a.tripActivity >= 0 ? static_cast<float>(sim.visitHours(a))
                          : s.target == GoalTarget::Outing    ? static_cast<float>(sim.jitterHours(a, 0.01, 0.04))
                                                              : 0.0f;
            a.atActivity = a.tripActivity;
            a.tripActivity = -1;
            a.outingTo = -1;
            p.atMarker = p.dayMarker;
            // OUT ON A LOOSE END, WITH WORK TO GO TO (ADR-0690): their commute is timed from here -- their own trip's
            // pace, over the straight line from here to work against home's -- so the stop is left in time for work
            if (s.want == "need" && a.home != a.work && a.commuteSeconds > 0) {
                Vec2 here;
                const Real fromHome = (a.workDoor - a.homeDoor).length();
                if (fromHome > 1.0 && positionOf(markerPlace(p.dayMarker, who), here))
                    a.awayCommuteSeconds = static_cast<float>(a.commuteSeconds * (a.workDoor - here).length() / fromHome);
            }
            refill(who, a.atActivity);
            noteActivity(who, p.dayMarker, a.atActivity);
            fireDay(who, GoalEvent::Arrived);
            // ON THE PICK'S SEAT, TRACK OR GROUP (ADR-0512): near, they walk onto it; far, they are put on it
            if (sim.beginSpotUse(a, p.level == brain::Detail::Far)) ++counts.daySpots;
        } else if (b.state == table.noPlan) {
            ++counts.dayNoWay;
            a.outingTo = -1;
            a.tripVenue = -1;
            fireDay(who, GoalEvent::NoRoute);
            // THE DAY HAS GIVEN UP ON IT: they want to be where they are again (else the brain goes on wanting a place
            // there is no way to, planning again every minute: 25 of river_town's 5115 did, 782 plans in 30 minutes)
            if (p.atMarker >= 0) {
                const PlaceRef here = markerPlace(p.atMarker, who);
                if (here.valid()) machine->setIntent(who, p.intentKind, here);
            }
        }
        return;
    }
    // ASLEEP: nothing in their day before their wake (the island's 100k resting people read the clock sixty times a
    // second otherwise); on waking, their time in the state is caught up
    const double total = sim.clockTotalHours_;
    if (p.dayAsleep) {
        if (total < p.dayWakeAt) {
            dayGateOf[who] = p.dayWakeAt;   // (woken early, by an event: back to the gate)
            return;
        }
        a.goalHours += total - p.daySleptAt;
        p.dayAsleep = false;
    } else {
        a.goalHours += dtHours;
    }
    if (total < p.dayRetryAt) return;
    // A GROUP'S PLAYER (ADR-0512): the group says when it ends (CitySim::stepSessions); read again in a game minute
    if (a.session >= 0) {
        dayGateOf[who] = total + 1.0 / 60.0;
        return;
    }
    ++cost.restReads;
    GoalEvent events[CitySim::kRestEvents];
    const int n = sim.restEvents(a, s, events);
    for (int e = 0; e < n; ++e) {
        const int next = t.onEvent(a.goal, events[e]);
        if (next < 0) continue;
        // A FIRM ENTRY (ADR-0688): kept now, or put off an hour (late for work; a skipped class)
        if (t.state(next).firm && !keepsFirm(who, a, t.state(next))) {
            ++counts.dayPutOff;
            p.dayAsleep = true;
            p.daySleptAt = total;
            p.dayWakeAt = total + kPutOffHours;
            dayGateOf[who] = p.dayWakeAt;
            return;
        }
        // (work from a loose end's stop further from work than home: left earlier than home would have been, ADR-0690)
        if (events[e] == GoalEvent::DepartWork && a.awayCommuteSeconds > a.commuteSeconds) ++counts.dayLeftStopForWork;
        fireDay(who, events[e]);
        return;
    }
    // A LOOSE END (ADR-0688): nothing in their day for a while, at home, and a meter wants seeing to
    const bool canGoOut = t.onEvent(a.goal, GoalEvent::Need) >= 0;
    if (canGoOut && total >= p.gapAskedAt + kGapAgainHours) {
        const std::string want = looseEnd(who, a, sim.hoursUntilRestEvent(a, s, false));
        if (!want.empty()) {
            p.looseEnd = static_cast<int8_t>(needs.catalog().need(want));
            ++counts.dayLooseEnds;
            fireDay(who, GoalEvent::Need);
            return;
        }
        p.gapAskedAt = total;
    }
    // NOTHING FIRED, AND NOTHING CAN UNTIL A KNOWN TIME (CitySim::hoursUntilRestEvent, the sim's own reckoning). With the
    // clock standing (a held sky) they sleep too: nothing they wait for can come while it stands, and they wake when it
    // runs or jumps past their hour. (They were read every tick instead: on the island with the sky held, 100k rests a
    // tick, the brain 4x dearer.)
    const Real until = sim.hoursUntilRestEvent(a, s);
    p.dayAsleep = true;
    p.daySleptAt = total;
    p.dayWakeAt = until >= CitySim::kNoRestEvent ? std::numeric_limits<double>::infinity() : total + until;
    // ...or when another meter runs low, where a loose end could take them out (the ones low already were just asked
    // about: they are asked again at the day's next wake, so a night's low energy wakes nobody every half hour)
    if (canGoOut && who < needs.people()) {
        double lowAt = std::numeric_limits<double>::infinity();
        for (std::size_t m = 0; m < needs.needCount(); ++m) {
            const double at = needs.lowAt(who, static_cast<int>(m), total);
            if (at > total) lowAt = std::min(lowAt, at);
        }
        p.dayWakeAt = std::min(p.dayWakeAt, std::max(lowAt, p.gapAskedAt + kGapAgainHours));
    }
    dayGateOf[who] = p.dayWakeAt;
}

// A GoTo STATE BEGINS: where it goes, as a marker, and they want to be there.
// WHERE A GoTo STATE GOES, as a marker (-1: nowhere): its pick (the venue, seat or group it holds, the park seat) or
// its fixed target. `outdoors`: the pick is out of doors (a park, a seat, a track, a group's area). Both a set-out and
// the day played forward at load (replayDay) ask it.
int CityBrain::Impl::destinationOf(AgentId who, const GoalState& s, bool& outdoors, bool weigh) {
    Person& p = people[who];
    Agent& a = agentOf(who);
    int marker = -1;
    p.dayVenue = -1;
    outdoors = false;
    // (a fixed place -- home, work, their own shop -- needs no pick: none of the search below, which a set-out to work
    // and the day played forward at load paid for every trip: the island's load spent seconds in nearestNode alone)
    const std::string want = goalWant(s);
    const bool fixed = want.empty() || (s.target == GoalTarget::Shop && sim.catalog_.find(want) < 0);
    if (fixed) {
        a.tripVenue = -1;
        a.outingTo = -1;
    }
    const int origin = fixed || sim.walkPoints_.empty() ? -1 : sim.walkPoints_.nearestNode(a.pos);
    // (weighed by their meters -- except at a warm start, set out before anyone's meters are begun: the plain weighing)
    Impl::Scorer scorer(*this, who);
    scorer.weighing = weigh;
    const ActivityScorer* weigher = &scorer;
    std::string why;
    const int picked = !fixed && origin >= 0 ? sim.choosePickedNode(a, origin, s, weigher, &why) : -1;
    if (!why.empty()) p.lastChoice = why;
    if (picked >= 0) {
        // (the pick's seat or place in a group, if it held one, is theirs from now: they go to it, ADR-0512)
        const int v = a.tripVenue;
        outdoors = a.tripSeat >= 0 || a.session >= 0 ||
                   !(v >= 0 && v < static_cast<int>(sim.venues_.size()) && placeIsIndoors(sim.venues_[static_cast<std::size_t>(v)].type));
        if (v >= 0 && v < static_cast<int>(sim.venues_.size()) && sim.venues_[static_cast<std::size_t>(v)].place != kNoPlace) {
            marker = markerForPlace(sim.venues_[static_cast<std::size_t>(v)].place);
            p.dayVenue = v;
        }
        // A PARK VISIT GOES INTO THE PARK (ADR-0539): a visit to a park with no seat or group of its own takes one of
        // the park's free seats (the picker's own: CitySim::pickSpot, the seats tagged `park`), as a bench pick does;
        // with none free, the visit is spent out of sight there, as at a place indoors. (They stood on the sidewalk at
        // the park's marker for the whole visit: 161 of river_town's 167 standing outside at 30 minutes.)
        if (outdoors && a.tripSeat < 0 && a.session < 0 && v >= 0 && v < static_cast<int>(sim.venues_.size()) &&
            sim.venues_[static_cast<std::size_t>(v)].type == PlaceType::Park) {
            ActivityQuery q;
            q.kinds = spotKindBit(SpotKind::Sit);   // (a park's lawns are its groups' areas: no Lie spot is tagged `park`)
            q.tags = spot_tag::kPark;
            q.exclude = spot_tag::kTransit;   // (not a bus shelter's bench by the park, ADR-0575)
            q.maxDist = kParkSeatReach;
            q.nearest = kParkSeatsWeighed;
            const int spot = sim.pickSpot(a, sim.venues_[static_cast<std::size_t>(v)].door, q);
            if (spot >= 0) {
                a.tripSeat = spot;
                ++counts.parkSeated;
            } else {
                outdoors = false;
                ++counts.parkOutOfSight;
            }
        }
        if (marker < 0) marker = markerForNode(picked);
    } else if (s.target == GoalTarget::Home) {
        marker = p.homeMarker;
    } else if (s.target == GoalTarget::Work) {
        marker = a.workPlace != kNoPlace ? markerForPlace(a.workPlace) : markerForNode(a.work);   // (a day out's park)
    } else if (s.target == GoalTarget::Shop) {
        marker = a.shopPlace != kNoPlace ? markerForPlace(a.shopPlace) : markerForNode(a.shop);
    }
    return marker;
}

// WHAT THEY WANT AT THE PLACE (ADR-0512): on the pick's seat or track (use_spot), in its group (join_group), outside at
// a park (be_outside_at); else their own intent, indoors at a place
brain::IntentKind CityBrain::Impl::kindAt(AgentId who, bool outdoors) const {
    const Agent& a = sim.agents_[static_cast<std::size_t>(people[who].agent)];
    if (a.session >= 0 && groupIntent >= 0) return static_cast<brain::IntentKind>(groupIntent);
    if (a.tripSeat >= 0 && spotIntent >= 0) return static_cast<brain::IntentKind>(spotIntent);
    if (outdoors && outsideIntent >= 0) return static_cast<brain::IntentKind>(outsideIntent);
    return people[who].intentKind;
}

// A GoTo STATE BEGINS: where it goes, as a marker, and they want to be there.
void CityBrain::Impl::setOut(AgentId who, const GoalState& s) {
    Person& p = people[who];
    Agent& a = agentOf(who);
    // (on their way: the commute is from home again once they get there, or is the trip they are now making)
    a.awayCommuteSeconds = 0;
    sim.releaseSeat(a);   // (off the seat or out of the group they were at: ADR-0512)
    bool outdoors = false;
    const int marker = destinationOf(who, s, outdoors);
    if (marker < 0) {
        ++counts.dayNowhere;
        a.outingTo = -1;
        a.tripVenue = -1;
        sim.releaseSeat(a);
        fireDay(who, GoalEvent::NoRoute);
        return;
    }
    takeSpot(marker, who);
    const PlaceRef to = markerPlace(marker, who);
    if (!to.valid()) {   // (more people use it than it has spots)
        ++counts.dayNowhere;
        fireDay(who, GoalEvent::NoRoute);
        return;
    }
    ++counts.daySetOut;
    // (their new intent is answered at the next tick: read again this tick they would seem to have arrived already)
    p.setOutTick = tickNumber;
    p.dayMarker = marker;
    a.activity = s.activity;
    needs.setActivity(who, a.activity, sim.clockTotalHours_, sim.weatherAt(a.pos).feelsLikeC);
    machine->setIntent(who, kindAt(who, outdoors), to);
}

// THE DAY PLAYED FORWARD TO THE START HOUR (ADR-0693, fluid days step 5; replaces ADR-0678). At load every role
// day begins at home at its first state. Their own day is run on a clock of its own from `replay_from_hour` (brain.lua)
// to the level's start, without moving anyone: a rest lasts until its day says (CitySim::hoursUntilRestEvent, then its
// events), a trip takes its estimate (their own commute's pace over the straight line, as ADR-0690's errand stop; walking
// pace with no commute), each arrival is read as tickRoleDay reads one (how long they stay). Places are chosen by the
// same picker as a set-out (destinationOf), but a stop of a kind (lunch, an outing) only for the one the start finds
// them at; one left before the start is spent as an estimate, not chosen. At the start: resting somewhere, they are put
// there arrived, the time spent there already counted; on a trip, at its end, arrived (a little early); only those who
// set out in the start's last minute set out live. Not played: meters (begun after, from what they are doing), and the
// firm entries' put-offs (everyone keeps them in the replay); a loose end wants "any". [ESTIMATES: the trip times, a
// skipped stop's 150-800 m and 15-75 minutes]
void CityBrain::Impl::replayDay(AgentId who) {
    if (table.replayFromHour < 0 || who >= people.size()) return;
    Person& p = people[who];
    Agent& a = agentOf(who);
    const GoalTable& t = sim.tableFor(a);
    const Real startHour = sim.clockHours_;
    const double startTotal = sim.clockTotalHours_;
    const double back = std::fmod(static_cast<double>(startHour) - table.replayFromHour + 48.0, 24.0);
    if (back < 1e-6 || p.homeMarker < 0) return;
    struct ClockBack {
        CitySim& s;
        Real hour;
        double total;
        ~ClockBack() {
            s.clockHours_ = hour;
            s.clockTotalHours_ = total;
        }
    } restore{sim, startHour, startTotal};
    // (the hour of day from the start's hour, not from the running total: at load the total need not agree with it --
    // 0 at a 13:00 start)
    const auto setClock = [this, startHour, startTotal](double total) {
        sim.clockTotalHours_ = total;
        Real h = static_cast<Real>(std::fmod(static_cast<double>(startHour) + (total - startTotal), 24.0));
        if (h < 0) h += 24;
        sim.clockHours_ = h;
    };
    double h = startTotal - back;
    int at = p.homeMarker;
    bool outdoors = false;
    bool settingOut = false;
    // A STOP OF A KIND (a pick: lunch, an outing) is not chosen while it is played over: only its estimate is spent
    // (kReplayPickMetres away, kReplayPickHours long unless its state says). The place is chosen, by the real picker,
    // only for the stop the start finds them at: `pendingPick`, its GoTo state. (Picking every stop of the morning for
    // real cost the island 16 s at load.)
    int pendingPick = -1;
    double pendingOwed = 0;   // (its trip's rest, still under way at the start: added to the stay there)
    for (int step = 0; step < kReplaySteps && h < startTotal; ++step) {
        setClock(h);
        if (a.goal < 0 || a.goal >= t.stateCount()) break;
        const GoalState& s = t.state(a.goal);
        if (s.action == GoalAction::GoTo) {
            pendingPick = -1;
            const int goTo = a.goal;
            GoalState forIt = s;
            if (s.want == "need") forIt.want = "any";   // (a loose end: whatever they would want; no meters in a replay)
            const std::string want = goalWant(forIt);
            const bool pick = !want.empty() && !(forIt.target == GoalTarget::Shop && sim.catalog_.find(want) < 0);
            int to = -1;
            double tripHours = 0;
            if (pick) {
                tripHours = replayTripHours(a, Vec2(0, 0), Vec2(static_cast<Real>(sim.jitterHours(a, kReplayPickMetresLo, kReplayPickMetresHi)), 0));
            } else {
                a.pos = markers[static_cast<std::size_t>(at)].stand;
                sim.releaseSeat(a);
                to = destinationOf(who, forIt, outdoors);
                if (to < 0) {
                    if (!fireDay(who, GoalEvent::NoRoute)) break;
                    h = std::max(h, p.dayRetryAt);
                    continue;
                }
                tripHours = replayTripHours(a, markers[static_cast<std::size_t>(at)].stand, markers[static_cast<std::size_t>(to)].stand);
            }
            if (h + kReplayLiveHours > startTotal) {
                // SETTING OUT AT THE START (left in its last minute): they set out live, from where they are. Anyone
                // further along is put at the trip's end, a little early -- set out live, everyone on their way at the
                // start (a half-way rule: 127 of ci_town's 1823 at 13:00) all leave in its first minute, a backlog
                a.outingTo = -1;
                a.tripVenue = -1;
                a.tripActivity = -1;
                p.dayVenue = -1;
                sim.releaseSeat(a);
                settingOut = true;
                ++counts.replaySettingOut;
                break;
            }
            // (a trip still under way at the start is put at its end early: the rest of it is added to the stay there,
            // so they leave it when they would have -- else a stroller's two-minute pause, begun early, ended in the
            // start's first minute for every stroller on the island)
            const double owed = std::max(0.0, h + tripHours - startTotal);
            h = std::min(h + tripHours, startTotal);
            setClock(h);
            ++counts.replayTrips;
            if (pick) {
                pendingPick = goTo;
                pendingOwed = owed;
                if (!fireDay(who, GoalEvent::Arrived)) break;
                a.restDwell = t.state(a.goal).dwellHours > 0 ? 0.0f : static_cast<float>(sim.jitterHours(a, kReplayPickHoursLo, kReplayPickHoursHi));
                continue;
            }
            // ARRIVED at a fixed place, read as tickRoleDay reads an arrival: how long they stay
            a.restDwell = s.target == GoalTarget::Outing ? static_cast<float>(sim.jitterHours(a, 0.01, 0.04)) : 0.0f;
            a.atActivity = -1;
            a.tripActivity = -1;
            a.outingTo = -1;
            at = to;
            fireDay(who, GoalEvent::Arrived);
            const Real stayThere = a.restDwell > 0 ? a.restDwell : t.state(a.goal).dwellHours;
            if (owed > 0 && stayThere > 0) a.restDwell = static_cast<float>(stayThere + owed);
            continue;
        }
        // RESTING: what is due now fires, as a live tick reads it (an arrival's next tick; a boundary just reached)
        GoalEvent events[CitySim::kRestEvents];
        const int n = sim.restEvents(a, s, events);
        bool fired = false;
        for (int e = 0; e < n && !fired; ++e) fired = fireDay(who, events[e]);
        if (fired) continue;
        // ...else on to their day's next turn of the clock (CitySim::hoursUntilRestEvent; no noon look -- that is for
        // loose ends, not played). A stay already over with nowhere to go yet (DwellDone with no way out of the state
        // until a window opens) is left out: its end is now, every time asked
        const float dwellWas = a.restDwell;
        const Real stay = a.restDwell > 0 ? a.restDwell : s.dwellHours;
        GoalState noStay = s;
        if (stay > 0 && a.goalHours >= stay) {
            noStay.dwellHours = 0;
            a.restDwell = 0;
        }
        const Real until = sim.hoursUntilRestEvent(a, noStay, false);
        a.restDwell = dwellWas;
        if (until >= CitySim::kNoRestEvent) {
            a.goalHours += static_cast<float>(startTotal - h);
            h = startTotal;
            break;
        }
        // (at least a minute on: a boundary met to the second fires on the next pass, as on a live tick)
        const double wait = std::min(std::max(static_cast<double>(until), 1.0 / 60.0), startTotal - h);
        h += wait;
        a.goalHours += static_cast<float>(wait);
    }
    setClock(startTotal);
    if (pendingPick >= 0 && !settingOut) {
        // THE STOP OF A KIND THE START FINDS THEM AT, chosen now from where they set out for it, and its own length;
        // the time spent there so far is the same share of the real length as it was of the estimate (else a visit
        // shorter than the estimate is over at once, and they all leave in the first minute)
        const double estimated = a.restDwell > 0 ? a.restDwell : t.state(a.goal).dwellHours;
        const double share = estimated > 0 ? std::min(1.0, a.goalHours / estimated) : 0.0;
        a.pos = markers[static_cast<std::size_t>(at)].stand;
        sim.releaseSeat(a);
        GoalState forIt = t.state(pendingPick);
        if (forIt.want == "need") forIt.want = "any";
        // (the plain weighing: nobody's meters are begun at load, ADR-0693)
        const int to = destinationOf(who, forIt, outdoors, false);
        if (to >= 0) {
            a.restDwell = p.dayVenue >= 0 || a.tripActivity >= 0 ? static_cast<float>(sim.visitHours(a))
                          : forIt.target == GoalTarget::Outing ? static_cast<float>(sim.jitterHours(a, 0.01, 0.04))
                                                               : 0.0f;
            a.atActivity = a.tripActivity;
            a.tripActivity = -1;
            a.outingTo = -1;
            at = to;
            const double real = a.restDwell > 0 ? a.restDwell : t.state(a.goal).dwellHours;
            if (real > 0) a.goalHours = static_cast<float>(share * real);
            if (real > 0 && pendingOwed > 0) a.restDwell = static_cast<float>(real + pendingOwed);
        }
    }
    p.dayRetryAt = 0;
    if (at == p.homeMarker) {   // (at home, as they began: the body and the brain are there already)
        a.pos = spotAt(markers[static_cast<std::size_t>(at)], spotFor(at, who));
        return;
    }
    // WHERE THE DAY LEFT THEM: on their spot at the marker, arrived there (setting out from it, when on their way)
    takeSpot(at, who);
    const PlaceRef there = markerPlace(at, who);
    if (!there.valid()) return;
    const BrainMarker& m = markers[static_cast<std::size_t>(at)];
    a.pos = spotAt(m, spotFor(at, who));
    a.tickFromPos = a.pos;
    a.heading = unit(m.frontage.on - m.stand, a.heading);
    a.tickFromHeading = a.heading;
    sim.grid_.place(p.agent, a.pos);
    machine->placeAt(who, settingOut ? p.intentKind : kindAt(who, outdoors), there);
    p.atMarker = at;
    ++counts.warmStarted;
    // ON THE PICK'S SEAT, TRACK OR GROUP (ADR-0512): put on it
    if (!settingOut && sim.beginSpotUse(a, true)) ++counts.daySpots;
}

// A TRIP'S TIME IN THE REPLAY: their own commute's pace over the straight line (ADR-0690's rule for an errand's stop),
// else a walk's (5 km/h over 1.4 times the straight line: travel.lua walk's speed and detour). Hours.
double CityBrain::Impl::replayTripHours(const Agent& a, Vec2 from, Vec2 to) const {
    const Real metres = (to - from).length();
    const Real fromHome = (a.workDoor - a.homeDoor).length();
    if (a.commuteSeconds > 0 && fromHome > 1.0) return a.commuteSeconds * metres / fromHome / 3600.0;
    return metres * 1.4 / (5000.0 / 3600.0) / 3600.0;
}

// THE PLACE CHOSEN AGAIN NEAR THE END (fluid days step 4). Their day chose a place of a kind at setting out (a cafe, a
// shop: the venue the pick named). Nearing it on the trip's last leg they look again: still open, with someone on
// shift (Venue::openAt), and they go on. Closed since -- its hours ended or its staff went home on the way -- and
// another site of the same activity is chosen from where they are now (the same picker, CitySim::tryActivity, with the
// closed one left out), and it is their new place. A seat or a group the pick held is theirs already, and a home or a
// workplace is not chosen: nothing to look at again. (Venues have no room count: open is the whole test.)
bool CityBrain::Impl::placeAgain(AgentId who, PlaceRef& out) {
    if (who >= people.size()) return false;
    Person& p = people[who];
    const int v = p.dayVenue;
    if (v < 0 || v >= static_cast<int>(sim.venues_.size())) return false;
    Agent& a = agentOf(who);
    if (a.tripSeat >= 0 || a.session >= 0 || a.tripActivity < 0) return false;
    if (sim.venues_[static_cast<std::size_t>(v)].openAt(sim.clockHours_)) return false;
    ++counts.placesClosedNear;
    const int origin = sim.walkPoints_.empty() ? -1 : sim.walkPoints_.nearestNode(a.pos);
    if (origin < 0) return false;
    const int activity = a.tripActivity;
    a.tripVenue = -1;
    const int node = sim.tryActivity(a, origin, activity, v, false, nullptr);
    if (node < 0 || a.tripVenue < 0) {
        a.tripVenue = v;   // (none other open near: they go on to the closed one, as they would have)
        a.tripActivity = activity;
        return false;
    }
    const int nv = a.tripVenue;
    const PlaceId place = sim.venues_[static_cast<std::size_t>(nv)].place;
    const int marker = place != kNoPlace ? markerForPlace(place) : markerForNode(node);
    if (marker < 0) return false;
    takeSpot(marker, who);
    const PlaceRef to = markerPlace(marker, who);
    if (!to.valid()) return false;
    a.outingTo = node;
    p.dayVenue = nv;
    p.dayMarker = marker;
    out = to;
    return true;
}

// The event moves their goal state, when their table has a row for it.
bool CityBrain::Impl::fireDay(AgentId who, GoalEvent e) {
    Agent& a = agentOf(who);
    const GoalTable& t = sim.tableFor(a);
    const int next = t.onEvent(a.goal, e);
    if (next < 0) return false;
    a.goal = next;
    a.goalHours = 0;
    a.activity = t.state(next).activity;
    needs.setActivity(who, a.activity, sim.clockTotalHours_, sim.weatherAt(a.pos).feelsLikeC);
    people[who].dayMarker = -1;
    people[who].dayAsleep = false;
    dayGateOf[who] = 0;
    // nowhere to go, or no way there: the day tries again no sooner than kDayRetryHours from now
    if (e == GoalEvent::NoRoute) people[who].dayRetryAt = sim.clockTotalHours_ + kDayRetryHours;
    return true;
}

// ANOTHER PLACE OF THE SAME KIND (ADR-0446). A person who has no way to the place they want after a way of getting there
// was found not to work (a leg of it could not be done, so it is ruled out: the brain's `ruledOut`) judges that place
// out of reach: they remember it, and choose the nearest place of the same kind (engine::CityMarker::kind, a data
// name) they have not found out of reach, in a straight line from where they stand (ties: the lower marker number), and
// want to be there instead; their day goes there in place of the old one while the refusal holds. Not a time limit and
// not a count of tries: the judgement is made the moment the plan fails that way, once per place -- and it holds only
// while the FACTS it was made under do (ADR-0754, review P3-8; it held for ever): the same day, setting out from the
// same place, with the same car. A new day, a start from somewhere else, or a car come or gone, and the place is tried
// again. A place of no kind, or no other place of its kind left: nothing changes, and they wait and try again as before
// (brain.lua `no_way`).
bool CityBrain::Impl::refusalHolds(const Person::NoWay& n, const brain::AgentBrain& a) const {
    return n.day == static_cast<int64_t>(std::floor(sim.clockTotalHours_ / 24.0)) && n.fromX == a.originX &&
           n.fromZ == a.originZ && n.car == a.car;
}
int CityBrain::Impl::insteadOf(AgentId who, uint32_t marker) {
    Person& p = people[who];
    const brain::AgentBrain& a = machine->agent(who);
    // (refusals whose facts no longer hold are forgotten as they are met)
    p.noWay.erase(std::remove_if(p.noWay.begin(), p.noWay.end(), [&](const Person::NoWay& n) { return !refusalHolds(n, a); }),
                  p.noWay.end());
    for (const Person::NoWay& n : p.noWay)
        if (n.marker == marker) return n.instead;
    return -1;
}
void CityBrain::Impl::tickChoice(AgentId who) {
    const brain::AgentBrain& a = machine->agent(who);
    if (a.state != table.noPlan || a.ruledOut == 0) return;
    PlaceRef wanted;
    wanted.id = a.intentTarget;
    if (!isMarker(wanted) || markerIndex(wanted) >= markers.size()) return;
    const uint32_t from = markerIndex(wanted);
    const std::string& kind = markers[from].kind;
    if (kind.empty()) return;
    Person& p = people[who];
    insteadOf(who, from);   // (forgets what no longer holds)
    Person::NoWay refused;
    refused.marker = from;
    refused.day = static_cast<int64_t>(std::floor(sim.clockTotalHours_ / 24.0));
    refused.fromX = a.originX;
    refused.fromZ = a.originZ;
    refused.car = a.car;
    const auto isRefused = [&](uint32_t m) {
        if (m == from) return true;
        for (const Person::NoWay& n : p.noWay)
            if (n.marker == m) return true;
        return false;
    };
    const Vec2 here = agentOf(who).pos;
    int best = -1;
    Real bestAway = 0;
    for (uint32_t m = 0; m < markers.size(); ++m) {
        if (markers[m].kind != kind || isRefused(m)) continue;
        const Real away = (markers[m].stand - here).length();
        if (best >= 0 && !engine::strictlyPast(bestAway, away, engine::kSamePoint)) continue;
        best = static_cast<int>(m);
        bestAway = away;
    }
    if (best < 0) return;
    takeSpot(best, who);
    const PlaceRef to = markerPlace(best, who);
    if (!to.valid()) return;
    refused.instead = best;
    p.noWay.erase(std::remove_if(p.noWay.begin(), p.noWay.end(), [&](const Person::NoWay& n) { return n.marker == from; }),
                  p.noWay.end());
    p.noWay.push_back(refused);
    LOG_INFO << "[brain] " << p.name << ": no way to " << markers[from].name << ", so " << markers[static_cast<std::size_t>(best)].name
             << " instead (the nearest " << kind << " not found out of reach, " << fmt("%.0f m", bestAway) << ")";
    ++counts.otherPlaces;
    machine->setIntent(who, p.intentKind, to);
}

// (EACH PERSON KEEPS THEIR LAST kTraceKept STATES, ADR-0748, review P2-8: every state ever entered was kept -- 30-60 a
// person a sim day, 50-100 MB a day on the island. Past kTraceKept + kTraceSlack the oldest go, so the trim is seldom.)
void CityBrain::Impl::shareOutTrace() {
    for (const brain::Transition& t : traceAll) {
        if (t.agent >= people.size()) continue;
        std::vector<brain::Transition>& tr = people[t.agent].trace;
        tr.push_back(t);
        if (tr.size() > kTraceKept + kTraceSlack) tr.erase(tr.begin(), tr.end() - static_cast<std::ptrdiff_t>(kTraceKept));
    }
    traceAll.clear();
}

// ---- Somebody the brain does not own, and a household's car (ADR-0443) --------------------------------------------------

// AN OUTSIDER HAS THE CAR FROM NOW: it leaves every table. No space is its, it is off the driving's road, no trip is
// wanted of it, and nobody of the household can take it or plan with it until it is left again. `lost`: the player has
// it as a physical car of their own, so it is not drawn here (CityCarLink::away) until it is handed back. Otherwise
// the outsider is the sim agent at its wheel (CityCarLink::driver, seated first).
void CityBrain::Impl::outsiderTook(Car c, bool lost) {
    const driving::CarId id = idOf(c);
    if (onRoad(c)) {
        CarRef ref;
        ref.id = id.index;
        skill->endTrip(ref);
        d->removeCar(id);
        syncLane(c);
    }
    standIn(c, PlaceRef());
    linkOf(c).away = lost;
    touchCar(c);
    CityCarKept& k = keptOf(c);
    k.heldBy = kOutsider;
    k.stranded = false;
    setPhase(c, CarPhase::Standing);
    k.tripWanted = false;
    tellHousehold(c, brain::kNoAgent);
}

// THE OUTSIDER HAS LEFT IT where it now stands. In a kerb space when its middle is within kLeftInSpaceWithin of where
// a car in one stands and no other car is in that space. Otherwise at a point: on the road (no farther than
// kLeftOnRoadWithin beyond the kerb line) it is put into the kerb lane beside that point, so the driving knows it is
// there and a resident can drive it away; anywhere else it is stranded, and nobody plans with it.
void CityBrain::Impl::outsiderLeft(Car c) {
    const Vec2 at = carPos(c);
    const driving::CarId id = idOf(c);
    CarRef ref;
    ref.id = id.index;
    linkOf(c).away = false;
    touchCar(c);
    CityCarKept& k = keptOf(c);
    k.heldBy = brain::kNoAgent;
    setPhase(c, CarPhase::Standing);
    k.tripWanted = false;
    k.stranded = false;
    const engine::KerbSpaceNear near = model->nearestKerbSpace(at, kLeftInSpaceWithin);
    const PlaceRef space = near.space.valid() ? spaces->placeOf(near.space) : PlaceRef();
    const std::map<uint32_t, uint32_t>::const_iterator in = space.valid() ? occupant.find(space.id) : occupant.end();
    if (space.valid() && (in == occupant.end() || in->second == ref.id)) {
        standIn(c, space);
    } else {
        standIn(c, pointPlace(at));
        const engine::RoadFrontage frontage = model->frontageAt(at);
        const engine::KerbLanePlace lane = frontage.valid() && frontage.street.valid() ? model->kerbLaneBeside(frontage)
                                                                                         : engine::KerbLanePlace();
        const bool onTheRoad = frontage.valid() && lane.valid() &&
                               engine::atOrBefore(frontage.distance, frontage.section->carriagewayHalfWidth() + kLeftOnRoadWithin,
                                                  engine::kSamePoint);
        driving::PathPoint mid, front;
        mid.path = lane.path;
        mid.along = lane.along;
        if (!onRoad(c) && onTheRoad && fronts->frontAt(mid, lengthOf(c), front) && room->clear(front, lengthOf(c), kLeftRoom, kLeftRoom))
            d->placeCar(id, bodyOf(c).vehicleClass, front);
        syncLane(c);
        k.stranded = !onRoad(c);
    }
    ++counts.leftAgain;
    LOG_INFO << "[brain] " << carLine(c);
    tellHousehold(c, brain::kNoAgent);
}

std::string CityBrain::Impl::carLine(Car c) const {
    static const char* const kPhase[] = {"standing", "waiting in its space for the kerb lane to be clear", "on the road",
                                         "away, its far driver's drive run by the clock",
                                         "turning in off the lane to its driveway's stall", "backing out of its driveway's stall"};
    static_assert(std::size(kPhase) == static_cast<std::size_t>(CarPhase::BackingOut) + 1, "a name for every car phase");
    const CityCarLink& link = linkOf(c);
    const CityCarKept& k = keptOf(c);
    std::string s = "the car of household " +
                    (link.household >= 0 ? households[static_cast<std::size_t>(link.household)].name : std::string("?")) +
                    " (car " + std::to_string(numberOf(c)) + ") ";
    if (k.heldBy == kOutsider) {
        s += link.driver >= 0 ? "has been taken by somebody else (sim agent " + std::to_string(link.driver) + ")"
                              : std::string("has been taken by the player");
        return s + ": it is not free, and stands nowhere a resident could take it from";
    }
    s += std::string("is ") + kPhase[static_cast<int>(k.phase)] +
         (k.phase == CarPhase::OnRoad && !aboard(c) ? " (left there)" : "") + ", " +
         ((onRoad(c) || k.phase == CarPhase::Away) && isSpace(k.standing) ? "last in " : isPoint(k.standing) ? "left at " : "in ") + placeName(k.standing);
    if (k.stranded) s += ", off the road: nobody can drive it from there";
    if (k.heldBy < people.size()) s += ", " + people[k.heldBy].name + " has it";
    else s += ", free";
    if (const driving::Car* placed = d->car(idOf(c))) s += ", " + fmt("%.1f m/s", placed->speed);
    if (ecs->has<CityCarOnClock>(c)) s += ", drawn on its way at " + fmt("%.1f", carPos(c).x) + " " + fmt("%.1f", carPos(c).y);
    return s;
}

// ---- CityBrain ----------------------------------------------------------------------------------------------------------

CityBrain::CityBrain(CitySim& sim) : impl_(std::make_unique<Impl>(sim)) {}
CityBrain::~CityBrain() = default;

void CityBrain::setPlaces(const PlaceMap* places) { impl_->places = places; }

bool CityBrain::start(engine::World& world, const std::vector<engine::CityMarker>& markerSpecs,
                      const std::vector<engine::CityResident>& residents, const std::vector<engine::CityHousehold>& householdSpecs,
                      const std::vector<int>& agentOf, const std::vector<int>& classOfSlot, std::string* report,
                      bool drivableSpacesOnly) {
    Impl& im = *impl_;
    CitySim& sim = im.sim;
    im.drivableSpacesOnly = drivableSpacesOnly;
    const auto refuse = [&](const std::string& why) {
        if (report) *report = why;
        for (const Impl::Car c : im.cars) world.destroy(c);   // (nothing is left behind)
        im.cars.clear();
        return false;
    };
    // WITH NO DRIVING (ADR-0494: a level that names no citysim.drivingRules -- the island, the metros), the brain's
    // people walk and ride, and no household has a car: there is nothing to drive one on. The old sim's people had none
    // there either (ADR-0461).
    const bool driven = sim.driving_ && sim.driving_->roads() && sim.driving_->hasRules() && sim.drivingHost_.active();
    if (!sim.roads() || !sim.roads()->built || sim.walker_.open.empty()) return refuse("the city's road model has no walks");
    im.d = driven ? &*sim.driving_ : nullptr;
    im.model = driven ? im.d->model() : sim.roads();
    im.ecs = &world;
    {
        // the cars of a brain made before (the city built again on the same world) go: their numbers and their people
        // are the old city's (the cars that drive round for ever are the hand-over's, made for this city already)
        std::vector<engine::Entity> old;
        world.each<CityCarBody>([&](engine::Entity e, CityCarBody&) {
            if (!world.has<CityCarRoams>(e)) old.push_back(e);
        });
        for (const engine::Entity e : old) world.destroy(e);
    }

    // THE DATA: the ways of travelling and the states
#ifdef RT_ENABLE_SCRIPTING
    {
        const std::string code = engine::loadScriptCode("travel.lua", "");
        engine::ScriptVM vm;
        std::string err;
        if (code.empty() || !vm.doString(code, &err) || !engine::loadTravelCatalog(vm, im.travel, &err))
            return refuse("travel.lua: " + (code.empty() ? std::string("not found") : err));
    }
    {   // THE METERS (needs.lua, ADR-0679)
        const std::string code = engine::loadScriptCode("needs.lua", "");
        engine::ScriptVM vm;
        std::string err;
        citysim::NeedsCatalog cat;
        if (code.empty() || !vm.doString(code, &err) || !engine::loadNeedsCatalog(vm, cat, &err))
            return refuse("needs.lua: " + (code.empty() ? std::string("not found") : err));
        // ...every meter a row refills is one of them (activities.lua `refills`)
        for (const ActivityDef& d : sim.activityCatalog().defs)
            for (const std::pair<std::string, double>& r : d.refills)
                if (cat.need(r.first) < 0) return refuse("activities." + d.name + ".refills: no meter `" + r.first + "` in needs.lua");
        // ...and how a person weighs a choice by them (`score`), with the activities to read
        const std::string acts = engine::loadScriptCode("activities.lua", "");
        if (acts.empty() || !im.score.load(acts, code, &err))
            return refuse("needs.lua score: " + (acts.empty() ? std::string("activities.lua not found") : err));
        im.placeAgainAfter = static_cast<int>(im.score.number("choosing", "place_again_after", im.placeAgainAfter));
        im.needs.setCatalog(std::move(cat));
    }
    brain::BrainSpec spec;
    {
        const std::string code = engine::loadScriptCode("brain.lua", "");
        engine::ScriptVM vm;
        std::string err;
        if (code.empty() || !vm.doString(code, &err) || !brain::loadBrainSpec(vm, spec, &err))
            return refuse("brain.lua: " + (code.empty() ? std::string("not found") : err));
    }
    std::string err;
    brain::registerBehaviours(im.behaviours);
    if (!brain::compileBrainTable(spec, im.behaviours, im.table, &err) || !brain::bindWays(im.travel, im.table, &err))
        return refuse(err);
#else
    return refuse("the brain's states and the ways of travelling are Lua files: this build has no scripting");
#endif
    im.spotIntent = im.table.intent("use_spot");
    im.groupIntent = im.table.intent("join_group");
    im.outsideIntent = im.table.intent("be_outside_at");
    // the events this class posts itself
    const auto eventNamed = [&](const char* name, brain::EventId& into) {
        const int e = im.table.event(name);
        if (e >= 0) into = static_cast<brain::EventId>(e);
        return e >= 0;
    };
    if (!eventNamed(kVehicleGone, im.vehicleGone) || !eventNamed(kPossessed, im.possessed) || !eventNamed(kReleased, im.released))
        return refuse(im.table.file + ": events lacks one of `" + kVehicleGone + "`, `" + kPossessed + "`, `" + kReleased +
                      "`, which the city's side of the brain posts");

    // THE MARKERS, each resolved against the road model
    std::string left;
    for (const engine::CityMarker& spec : markerSpecs)
        if (im.addMarker(spec) < 0) left += (left.empty() ? "" : ", ") + spec.name;
    if (!left.empty())
        LOG_WARN << "[brain] markers left out (no such street, or no sidewalk beside it): " << left;
    im.spaces = std::make_unique<brain::RoadPlaces>(*im.model, kSpaceTag);
    im.drivewayOfMarker.assign(im.markers.size(), -1);
    im.markerOfDriveway.assign(im.model->driveways.size(), -1);
    if (im.places)
        for (std::size_t m = 0; m < im.markers.size(); ++m) {
            const PlaceId p = im.markers[m].place;
            if (p == kNoPlace || p >= static_cast<PlaceId>(im.places->size())) continue;
            const int dw = im.model->drivewayAt((*im.places)[p].site);
            if (dw < 0 || im.markerOfDriveway[static_cast<std::size_t>(dw)] >= 0) continue;
            im.drivewayOfMarker[m] = dw;
            im.markerOfDriveway[static_cast<std::size_t>(dw)] = static_cast<int>(m);
        }
    im.workOutDrivableParts();
    std::string line = std::to_string(im.markers.size()) + " markers";
    if (residents.empty()) {
        if (report) *report = line + ", no resident";
        return true;
    }
    // EACH PERSON'S SPOT AT EVERY MARKER THEY USE, in the level's order: their home, then their day's stops
    for (std::size_t r = 0; r < residents.size(); ++r) {
        im.takeSpot(markerNamed(residents[r].home), static_cast<AgentId>(r));
        for (const engine::CityResident::Stop& stop : residents[r].day) im.takeSpot(markerNamed(stop.at), static_cast<AgentId>(r));
    }

    // THE RESIDENTS, checked before anything is made: each the sim's agent who is them (the city's own households,
    // ADR-0490), or a walker the level made, in the order it made them (hand-written residents)
    std::vector<int> agents;
    if (!agentOf.empty()) {
        if (agentOf.size() != residents.size())
            return refuse(std::to_string(residents.size()) + " residents and " + std::to_string(agentOf.size()) + " agents for them");
        std::vector<bool> taken(sim.agents_.size(), false);
        for (const int i : agentOf) {
            if (i < 0 || i >= static_cast<int>(sim.agents_.size()) || taken[static_cast<std::size_t>(i)])
                return refuse("resident's agent " + std::to_string(i) + " is not one of the sim's, or is two residents");
            const Agent& a = sim.agents_[static_cast<std::size_t>(i)];
            if (a.released || a.playerControlled) return refuse("resident's agent " + std::to_string(i) + " is somebody else's");
            taken[static_cast<std::size_t>(i)] = true;
            agents.push_back(i);
        }
    } else {
        for (std::size_t i = 0; i < sim.agents_.size() && agents.size() < residents.size(); ++i) {
            const Agent& a = sim.agents_[i];
            if (!a.released && !a.playerControlled) agents.push_back(static_cast<int>(i));
        }
    }
    if (agents.size() < residents.size())
        return refuse("the level states " + std::to_string(residents.size()) + " residents and made " + std::to_string(agents.size()) +
                      " walkers (citysim.pedestrians must be at least the number of residents)");
    struct Made {
        int home = -1;
        brain::IntentKind intent = 0;
        uint8_t traits = 0;
    };
    std::vector<Made> made;
    for (std::size_t r = 0; r < residents.size(); ++r) {
        const engine::CityResident& resident = residents[r];
        const std::string at = "resident \"" + resident.name + "\"";
        if (!im.personByName.emplace(resident.name, static_cast<int>(r)).second) return refuse(at + " is listed twice");
        Made m;
        m.home = markerNamed(resident.home);
        if (m.home < 0) return refuse(at + ": home \"" + resident.home + "\" is not one of the level's markers");
        const int intent = im.table.intent(resident.intent);
        if (intent < 0) return refuse(at + ": intent \"" + resident.intent + "\" is not an intent of brain.lua");
        m.intent = static_cast<brain::IntentKind>(intent);
        for (const std::string& name : resident.traits) {
            const int t = im.travel.trait(name);
            if (t < 0) return refuse(at + ": trait \"" + name + "\" is not a trait of travel.lua");
            m.traits = static_cast<uint8_t>(m.traits | (1u << t));
        }
        made.push_back(m);
        Impl::Person person;
        person.agent = agents[r];
        person.name = resident.name;
        person.drives = resident.drives;
        person.roleDay = resident.roleDay;
        person.homeMarker = m.home;
        person.atMarker = m.home;
        person.intentKind = m.intent;
        if (person.agent >= 0) {
            if (im.personByAgent.size() <= static_cast<std::size_t>(person.agent)) im.personByAgent.resize(static_cast<std::size_t>(person.agent) + 1, -1);
            im.personByAgent[static_cast<std::size_t>(person.agent)] = static_cast<int>(im.people.size());
        }
        im.people.push_back(person);
    }

    im.world = std::make_unique<Impl::CityWorld>(im);
    im.planner = std::make_unique<Impl::NotingPlanner>(im, TripNetwork{sim.roads(), &sim.walker_, im.d, &sim.transit_, &sim.walkParts_},
                                                       im.travel, *im.world);
    im.fronts = std::make_unique<Impl::FrontPoints>(im);
    if (im.d) im.room = std::make_unique<brain::LaneRoom>(*im.d);

    // THE HOUSEHOLDS AND THEIR CARS, each car standing in the free kerb space nearest (on foot) the marker it states
    std::size_t carsNotMade = 0;   // (no driving: none is)
    for (const engine::CityHousehold& hs : householdSpecs) {
        Impl::Household h;
        h.name = hs.name;
        const int index = static_cast<int>(im.households.size());
        for (const std::string& member : hs.members) {
            const int who = residentNamed(member);
            if (who < 0 || member != im.people[static_cast<std::size_t>(who)].name)
                return refuse("household \"" + hs.name + "\": member \"" + member + "\" is not one of the level's residents");
            if (im.people[static_cast<std::size_t>(who)].household >= 0)
                return refuse("household \"" + hs.name + "\": \"" + member + "\" is already in another household");
            im.people[static_cast<std::size_t>(who)].household = index;
            h.members.push_back(static_cast<AgentId>(who));
        }
        if (!im.d && !hs.cars.empty()) carsNotMade += hs.cars.size();
        for (const engine::CityHousehold::Car& cs : im.d ? hs.cars : std::vector<engine::CityHousehold::Car>{}) {
            const std::string at = "household \"" + hs.name + "\": a car near \"" + cs.near + "\"";
            const int marker = markerNamed(cs.near);
            if (marker < 0) return refuse(at + ": that is not one of the level's markers");
            // THE CAR IS ONE ENTITY (city_car.h), numbered on from the last car number in use, and drawn as the fleet
            // slot the sim would deal a vehicle of that number (CitySim::ambientSlotFor)
            // (in a row: the brain finds a car from its number by where it is in im.cars)
            const uint32_t number = sim.nextCarNumber(world);
            if (im.cars.empty()) im.firstCar = number;
            if (number != im.firstCar + im.cars.size())
                return refuse(at + ": car number " + std::to_string(number) + " does not follow the household cars before it");
            // THE SPACE IT WAS DEALT, by its numbers (ADR-0755); a level file's space by the name it writes, read once
            PlaceRef dealt;
            int dealtDriveway = cs.driveway;
            engine::KerbSpace dealtKerb;
            if (dealtDriveway < 0 && cs.kerbStreet < 0 && !cs.space.empty() &&
                !im.model->spaceNamed(cs.space, dealtDriveway, dealtKerb))
                return refuse(at + ": the road model has no space \"" + cs.space + "\"");
            if (cs.kerbStreet >= 0) {
                dealtKerb.street = engine::ModelStreetId(static_cast<uint32_t>(cs.kerbStreet));
                dealtKerb.dir = cs.kerbDir;
                dealtKerb.index = cs.kerbIndex;
            }
            if (dealtDriveway >= 0) dealt = im.spaces->placeOfDriveway(static_cast<std::size_t>(dealtDriveway));
            else if (dealtKerb.valid()) dealt = im.spaces->placeOf(dealtKerb);
            // (kept under a garage's deck, ADR-0740: a body that fits under it)
            Real tallest = 0;
            if (dealtDriveway >= 0 && static_cast<std::size_t>(dealtDriveway) < im.model->driveways.size())
                tallest = im.model->driveways[static_cast<std::size_t>(dealtDriveway)].headroom;
            const int slot = sim.ambientSlotFor(static_cast<int>(number), tallest, true);   // (a household's: ADR-0741)
            const VehicleBody& body = sim.fleetBody(slot);
            const int cls = slot >= 0 && slot < static_cast<int>(classOfSlot.size()) ? classOfSlot[static_cast<std::size_t>(slot)] : -1;
            const uint32_t drivenAs = cls >= 0 && cls < static_cast<int>(im.d->vehicleClasses().size()) ? static_cast<uint32_t>(cls) : 0u;
            // ...standing in the space it was dealt, free; none dealt: the free kerb space nearest the marker on foot that
            // it can drive from
            PlaceRef chosen;
            const bool given = dealtDriveway >= 0 || dealtKerb.valid();
            if (given && dealt.valid() && im.occupant.count(dealt.id) == 0) chosen = dealt;
            for (const PlaceRef space : given ? std::vector<PlaceRef>{} : im.spacesFor(im.markerPlace(marker, 0), drivenAs, kAnyTripPart)) {
                if (im.occupant.count(space.id) > 0) continue;
                chosen = space;
                break;
            }
            engine::KerbSpacePose pose;
            Vec2 kerbward;
            if (!chosen.valid() || !im.spacePose(chosen, pose, kerbward))
                return refuse(at + (given ? std::string(" in its space") : std::string()) +
                              ": no such free parking space" + (given ? std::string() : " within " + fmt("%.0f m", sim.people().brain.parkingReach) + " on foot of the marker"));
            CityCarBody carBody;
            carBody.id = number;
            carBody.slot = slot;
            carBody.type = body.type;
            carBody.length = body.length;
            carBody.width = body.width;
            carBody.height = body.height;
            carBody.vehicleClass = drivenAs;
            CityCarLink link;
            link.household = index;
            CityCarKept kept;
            engine::Transform where;
            const Real deckY = im.deckYOf(chosen);   // (a garage's stall: on its deck)
            setCarPose(where, pose.at, pose.facing, std::isnan(deckY) ? Real(0) : deckY);
            const Impl::Car c = world.create();
            if (!std::isnan(deckY)) world.add<CityCarOnDeck>(c, CityCarOnDeck{});
            world.add<engine::Transform>(c, where);
            world.add<engine::PrevTransform>(c, engine::PrevTransform{where});
            world.add<CityCarBody>(c, carBody);
            world.add<CityCarLink>(c, link);
            world.add<CityCarKept>(c, kept);
            im.cars.push_back(c);
            im.standIn(c, chosen);
            h.cars.push_back(number);
            line += "; household " + hs.name + "'s car (car " + std::to_string(number) + ", a " +
                    im.d->vehicleClasses().at(carBody.vehicleClass).name + ") stands in " + im.placeName(chosen);
        }
        im.households.push_back(h);
    }
    if (carsNotMade > 0) line += "; no driving on this level: " + std::to_string(carsNotMade) + " household cars not made";
    if (im.d) im.skill = std::make_unique<brain::LaneDrivingSkill>(*im.d, *im.fronts);
    // (the hand-over copies the driving's pose into each car entity while the driving has it: it has the world since
    // the driving began, startDriving)
    if (im.skill && !im.skill->bindEvents(im.table, &err)) return refuse(err);
    im.walk = std::make_unique<Impl::CityWalking>(im);
    if (im.d) im.drive = std::make_unique<Impl::HouseholdDriving>(im);
    im.machine = std::make_unique<brain::Machine>(im.table, *im.world, *im.planner, im.walk.get(), im.drive.get());
    im.ride = std::make_unique<Impl::CityRiding>(im);
    im.farOf.assign(residents.size(), 0);
    im.dueOf.assign(residents.size(), brain::kNever);
    im.dayGateOf.assign(residents.size(), 0.0);

    im.machine->setRide(im.ride.get());
    im.machine->traceTo(&im.traceAll);

    // THE PEOPLE, each standing on their own spot at their home marker, the brain's to move from now on
    double replayMs = 0;   // (the days played forward: step 5)
    for (std::size_t r = 0; r < residents.size(); ++r) {
        const engine::CityResident& resident = residents[r];
        Impl::Person& person = im.people[r];
        const AgentId id = static_cast<AgentId>(r);
        const BrainMarker& homeMarker = im.markers[static_cast<std::size_t>(made[r].home)];
        const PlaceRef homePlace = im.markerPlace(made[r].home, id);
        CarRef carRef;
        if (person.drives && person.household >= 0 && !im.households[static_cast<std::size_t>(person.household)].cars.empty())
            carRef.id = im.households[static_cast<std::size_t>(person.household)].cars.front();
        {
            Agent& a = sim.agents_[static_cast<std::size_t>(person.agent)];
            sim.setAgentDirected(person.agent, true);
            a.brainOwned = true;
            a.pos = im.spotAt(homeMarker, im.spotFor(made[r].home, id));
            a.tickFromPos = a.pos;
            a.heading = unit(homeMarker.frontage.on - homeMarker.stand, a.heading);
            a.tickFromHeading = a.heading;
            a.indoors = false;
            a.moving = false;
            a.speed = 0;
            a.route = engine::roads::WalkRoute{};
            a.state = Agent::State::Resting;
            sim.grid_.place(person.agent, a.pos);
        }
        const AgentId who = im.machine->addAgent(homePlace, person.intentKind, made[r].traits, carRef, brain::Detail::Near);
        person.trace.push_back(brain::Transition{who, im.machine->agent(who).state, im.now()});
        // THEIR DAY
        for (const engine::CityResident::Stop& stop : resident.day) {
            const int at = markerNamed(stop.at);
            if (at < 0) {
                LOG_WARN << "[brain] resident " << resident.name << ": day stop \"" << stop.at
                         << "\" is not one of the level's markers -- left out";
                continue;
            }
            Impl::Stop s;
            s.place = im.markerPlace(at, id);
            s.dwell = static_cast<BrainTime>(std::llround(stop.minutes * kSecondsPerMinute * kMillis));
            person.day.push_back(s);
        }
        person.dayOn = !person.day.empty() || person.roleDay;
        if (person.roleDay) {
            // THEIR ROLE'S DAY from the start of it, at home (whatever the sim's day placed them at, ADR-0491); the
            // sim's goal layer never runs it (they are directed), the brain does (tickRoleDay)
            Agent& a = sim.agents_[static_cast<std::size_t>(person.agent)];
            sim.releaseSeat(a);
            a.goal = sim.tableFor(a).entry();
            a.goalHours = 0;
            a.restDwell = 0;
            a.outingTo = -1;
            a.tripVenue = -1;
            a.tripActivity = -1;
            a.activity = Agent::Activity::AtHome;
            // A DAY ALREADY UNDER WAY: played forward to the start hour, and begun where it left them (step 5)
            const std::chrono::steady_clock::time_point r0 = std::chrono::steady_clock::now();
            im.replayDay(id);
            replayMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count();
        }
        line += "; " + resident.name + " is the sim's agent " + std::to_string(person.agent) + ", at home at \"" + resident.home + "\"" +
                (person.household >= 0 ? " in household " + im.households[static_cast<std::size_t>(person.household)].name
                                       : std::string(" in no household")) +
                (person.roleDay ? std::string(", their role's day")
                 : person.day.empty() ? std::string(", no day table") : ", a day of " + std::to_string(person.day.size()) + " stops");
    }
    // EACH BODY SHOWN OR HIDDEN BY THE STATE IT BEGINS IN (indoors at home: hidden). It was done by each tick's step of
    // everybody; since ADR-0496 a person at home with nothing to do is never stepped, and stood on their spot all day.
    for (AgentId who = 0; who < im.people.size(); ++who) im.showBody(who);
    // THEIR METERS, from who they are (the same person, the same start), doing what their day begins with
    im.needs.resize(im.people.size());
    for (AgentId who = 0; who < im.people.size(); ++who) {
        if (im.people[who].agent < 0) {
            im.needs.begin(who, static_cast<uint32_t>(who), sim.clockTotalHours_, Agent::Activity::AtHome);
            continue;
        }
        const Agent& a = im.agentOf(who);
        im.needs.begin(who, a.brain, sim.clockTotalHours_, a.activity);
    }
    if (im.counts.warmStarted > 0)
        LOG_INFO << "[brain] " << im.counts.warmStarted << " of " << im.people.size()
                 << " residents begin where their day, played forward to the start hour, left them (fluid days step 5; "
                 << im.counts.replayTrips << " trips played in " << static_cast<int>(replayMs) << " ms)";
    if (report) *report = line;
    return true;
}

void CityBrain::tick(Real dt) {
    Impl& im = *impl_;
    if (!im.machine) return;
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    {
        const std::chrono::steady_clock::time_point tf = std::chrono::steady_clock::now();
        im.followCars();   // (the driving has moved the cars on the road: their people with them, before anyone plans)
        im.cost.followCars.add(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tf).count());
    }
    // the driving's reports for the households' cars, taken from the hand-over (which drains the driving's events)
    std::vector<driving::Event> events = im.d ? im.sim.drivingHost_.takeGuestEvents() : std::vector<driving::Event>{};
    for (std::vector<driving::Event>::iterator e = events.begin(); e != events.end();) {
        if (e->kind == driving::EventKind::Parked) ++im.counts.parkedReports;
        if (e->kind == driving::EventKind::WreckCleared) {   // (the car towed home, its driver begun again elsewhere)
            CarRef ref;
            ref.id = e->car.index;
            if (const Impl::Car c = im.car(ref); c.valid()) im.towAway(c);
            // (placed: they are no longer in a crash, so the event that would get them up is not theirs to have)
            if (e->person < im.people.size() &&
                static_cast<int>(im.machine->agent(static_cast<AgentId>(e->person)).state) == im.table.crashState &&
                im.beginAgainAfterCrash(static_cast<AgentId>(e->person))) {
                e = events.erase(e);
                continue;
            }
        }
        ++e;
    }
    if (im.skill) im.skill->report(*im.machine, events);
    im.tickRides();
    using Clock = std::chrono::steady_clock;
    const auto msSince = [](Clock::time_point at) { return std::chrono::duration<double, std::milli>(Clock::now() - at).count(); };
    Clock::time_point part = Clock::now();
    im.tickWalks(dt);
    im.cost.walksMs += msSince(part);
    part = Clock::now();
    ++im.tickNumber;   // (before the machine: a day set out by the planning queue's turn is not read again this tick)
    im.tickMachine();
    im.cost.machineMs += msSince(part);
    part = Clock::now();
    im.tickCars();
    im.cost.tickCars.add(msSince(part));
    im.tickFarCars();
    im.tickManoeuvres(dt);
    part = Clock::now();
    im.followCars();   // (...and the cars sliding between a space and the lane)
    im.cost.followCars.add(msSince(part));
    const Real dtHours = dt * im.sim.hoursPerSecond();
    part = Clock::now();
    const double total = im.sim.clockTotalHours_;
    for (AgentId who = 0; who < im.people.size(); ++who) {
        // (not to be read before its gate: asleep in a rest, or far on their way, ADR-0496 -- the island's 100k. Asked
        // first, of the compact gates: asking each person's record first read 113,000 records a tick, ADR-0535)
        if (total < im.dayGateOf[who]) continue;
        if (im.people[who].setOutTick == im.tickNumber) continue;   // (set out by the queue this tick)
        ++im.cost.dayReads;
        im.tickChoice(who);
        im.tickDay(who);
        im.tickRoleDay(who, dtHours);
    }
    im.cost.daysMs += msSince(part);
    {   // (the planning queue, for the cost line: ADR-0529)
        const brain::BrainCounts& mc = im.machine->counts();
        im.cost.planQueueNow = im.machine->planQueueLength();
        im.cost.planQueueMost = mc.planQueueMost;
        im.cost.planServed = mc.planServed;
        im.cost.planWaitWorstS = static_cast<double>(std::max(mc.planWaitWorst, im.machine->planQueueOldest())) / kMillis;
        im.cost.planWaitWorstNearS = static_cast<double>(mc.planWaitWorstNear) / kMillis;
    }
    im.shareOutTrace();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ++im.cost.ticks;
    im.cost.ms += ms;
    if (ms > im.cost.worstMs) im.cost.worstTick = im.tickNumber;   // (which tick: the first ones are the load's)
    im.cost.worstMs = std::max(im.cost.worstMs, ms);
    if (im.tickNumber > kSettledTicks) im.cost.worstSettledMs = std::max(im.cost.worstSettledMs, ms);
}

const std::vector<BrainMarker>& CityBrain::markers() const { return impl_->markers; }

std::string CityBrain::attentionText() const {
    const Impl& im = *impl_;
    if (!im.machine) return "no brain";
    int far = 0, held = 0, car = 0, inRing = 0, between = 0;
    const Vec2 c = im.sim.tierCenter();
    for (AgentId who = 0; who < im.people.size(); ++who) {
        const Impl::Person& p = im.people[who];
        if (p.level == brain::Detail::Far) { ++far; continue; }
        const Agent& a = im.sim.agents_[static_cast<std::size_t>(p.agent)];
        if (p.heldByDirector) ++held;
        else if ((a.pos - c).length() < im.sim.pedPromoteRadius) ++inRing;
        else ++between;
        car += a.inCar >= 0 ? 1 : 0;
    }
    return std::to_string(far) + " far; near: " + std::to_string(inRing) + " within " + fmt("%.0f m", im.sim.pedPromoteRadius) +
           ", " + std::to_string(between) + " not yet lowered, " + std::to_string(held) + " held by a director; " +
           std::to_string(car) + " of the near in a car";
}

std::string CityBrain::measuresText() const {
    const Impl& im = *impl_;
    if (!im.machine) return "no brain";
    const brain::Machine& m = *im.machine;
    // PEOPLE NOW: on their way (a leg under way), waiting (to set out in their turn, for a plan, or with no way), staying
    int moving[2] = {}, waiting[2] = {}, staying[2] = {};
    for (AgentId who = 0; who < im.people.size(); ++who) {
        const Impl::Person& p = im.people[who];
        const int far = p.level == brain::Detail::Far ? 1 : 0;
        const brain::AgentBrain& b = m.agent(who);
        if (b.travelling()) ++moving[far];
        else if (p.waitingToSetOut || m.intentPending(who) || b.state == im.table.noPlan) ++waiting[far];
        else ++staying[far];
    }
    const double n = std::max<double>(1.0, static_cast<double>(im.people.size()));
    const auto pct = [n](int a, int b) { return fmt("%.1f%%", 100.0 * (a + b) / n); };
    std::string s = "people moving " + pct(moving[0], moving[1]) + " (near " + std::to_string(moving[0]) + "), waiting " +
                    pct(waiting[0], waiting[1]) + " (near " + std::to_string(waiting[0]) + "), staying " + pct(staying[0], staying[1]);
    // TRIPS
    const CityBrainCounts& c = im.counts;
    s += " | trips set out " + std::to_string(c.daySetOut) + ", arrived " + std::to_string(c.dayArrivals) + ", no way " +
         std::to_string(c.dayNoWay) + ", nowhere " + std::to_string(c.dayNowhere);
    // NEAR LEGS AGAINST THEIR PLAN, by state: how many, the median bin's upper edge, and the share 1.5x and 3x or more
    const brain::BrainCounts& mc = m.counts();
    s += " | near legs vs plan:";
    for (std::size_t st = 0; st < im.table.states.size() && st < brain::kMaxStates; ++st) {
        uint64_t total = 0, over15 = 0, over3 = 0;
        for (int b = 0; b < brain::BrainCounts::kLegTimeBins; ++b) {
            total += mc.legTime[st][b];
            if (b >= 4) over15 += mc.legTime[st][b];
            if (b >= 6) over3 += mc.legTime[st][b];
        }
        if (total == 0) continue;
        uint64_t run = 0;
        int median = 0;
        while (median < brain::BrainCounts::kLegTimeBins - 1 && (run += mc.legTime[st][median]) * 2 < total) ++median;
        const std::string edge = median < brain::BrainCounts::kLegTimeBins - 1 ? fmt("<%.2gx", brain::kLegTimeEdges[median]) : std::string(">=3x");
        s += " " + im.table.states[st].name + " " + std::to_string(total) + " median " + edge + ", " +
             fmt("%.0f%%", 100.0 * static_cast<double>(over15) / static_cast<double>(total)) + " >=1.5x, " +
             fmt("%.0f%%", 100.0 * static_cast<double>(over3) / static_cast<double>(total)) + " >=3x;";
    }
    // CHANGES ON THE WAY: late (and of those, another way), spaces moved near the end, places changed near the door, trips
    // given a new end, places of a kind chosen again for no way there
    uint64_t late = 0;
    for (std::size_t st = 0; st < brain::kMaxStates; ++st) late += mc.lateIn[st];
    s += " | late " + std::to_string(late) + " (another way " + std::to_string(mc.lateWayChanged) + "), spaces moved near " +
         std::to_string(mc.spacesMovedNear) + ", places changed near " + std::to_string(mc.placesChangedNear) + ", redirected " +
         std::to_string(c.redirected) + ", another place for no way " + std::to_string(c.otherPlaces);
    if (!im.noWayWhy.empty()) {
        std::vector<std::pair<uint32_t, std::string>> why;
        for (const std::pair<const std::string, uint32_t>& e : im.noWayWhy) why.push_back({e.second, e.first});
        std::sort(why.rbegin(), why.rend());
        s += " | no way, why:";
        for (std::size_t i = 0; i < why.size() && i < 4; ++i) s += " " + std::to_string(why[i].first) + " \"" + why[i].second + "\"";
    }
    const CityBrainCost& k = im.cost;
    s += " | brain " + fmt("%.3f", k.ms / std::max<double>(1.0, static_cast<double>(k.ticks))) + " ms a tick, worst settled " +
         fmt("%.1f", k.worstSettledMs);
    return s;
}

std::string CityBrain::needsText() const {
    const Impl& im = *impl_;
    if (!im.machine) return "no brain";
    return im.needs.census(im.sim.clockTotalHours_);
}

std::string CityBrainCost::describe() const {
    const double n = static_cast<double>(std::max<uint64_t>(1, ticks));
    return fmt("%.3f ms a tick", ms / n) + " (worst " + fmt("%.3f", worstMs) + " at tick " + std::to_string(worstTick) +
           "; past the first " + std::to_string(kSettledTicks) + " ticks " + fmt("%.3f", worstSettledMs) + "): walks " + fmt("%.3f", walksMs / n) +
           ", machine " + fmt("%.3f", machineMs / n) + " (planning " + fmt("%.3f", planMs / n) + ", " +
           fmt("%.0f plans", static_cast<double>(plans)) + ", the worst " + fmt("%.1f ms", worstPlanMs) + "), days " + fmt("%.3f", daysMs / n) + " (setting out " +
           fmt("%.3f", setOutMs / n) + "; " + fmt("%.0f", static_cast<double>(dayReads) / n) + " days read a tick, " +
           fmt("%.0f", static_cast<double>(goToReads) / n) + " on their way, " + fmt("%.0f", static_cast<double>(restReads) / n) +
           " rests read; the worst setting out " + fmt("%.1f ms", worstSetOutMs) + "; " + fmt("%.0f", static_cast<double>(choices)) +
           " choices weighed in Lua, " + fmt("%.3f ms", chooseMs) + " all told), the rest " + fmt("%.3f", (ms - walksMs - machineMs - daysMs) / n) +
           "; waiting to plan " + fmt("%.0f", static_cast<double>(planQueueNow)) + " (at most " + fmt("%.0f", static_cast<double>(planQueueMost)) +
           ", the longest wait " + fmt("%.1f s", planWaitWorstS) + ", a near person's " + fmt("%.1f s", planWaitWorstNearS) + ", " + fmt("%.1f", static_cast<double>(planServed) / n) + " served a tick)";
}

void CityBrain::insidePlaces(std::unordered_map<PlaceId, PlaceInside>& out) const {
    out.clear();
    const Impl& im = *impl_;
    for (std::size_t who = 0; who < im.people.size(); ++who) {
        const Impl::Person& p = im.people[who];
        if (p.atMarker < 0 || p.atMarker >= static_cast<int>(im.markers.size())) continue;
        const PlaceId place = im.markers[static_cast<std::size_t>(p.atMarker)].place;
        if (place == kNoPlace) continue;
        const brain::AgentBrain& b = im.machine->agent(static_cast<AgentId>(who));
        if (b.travelling() || im.table.states[b.state].seen) continue;   // (on the way, or outside it: not in)
        const Agent& a = im.sim.agents_[static_cast<std::size_t>(p.agent)];
        PlaceInside& in = out[place];
        ++in.people;
        in.staff += a.workPlace == place && a.activity == Agent::Activity::AtWork;
    }
}

int CityBrain::farCount() const {
    int n = 0;
    for (const Impl::Person& p : impl_->people) n += p.level == brain::Detail::Far ? 1 : 0;
    return n;
}

std::map<std::string, std::pair<int, int>> CityBrain::standingWhy() const {
    std::map<std::string, std::pair<int, int>> out;
    const Impl& im = *impl_;
    if (!im.machine) return out;
    const int standing = im.table.state("standing");
    for (AgentId who = 0; who < im.people.size(); ++who) {
        if (static_cast<int>(im.machine->agent(who).state) != standing) continue;
        const Impl::Person& p = im.people[who];
        const Agent& a = im.agentOf(who);
        const int v = p.dayVenue;
        std::string why = v >= 0 && v < static_cast<int>(im.sim.venues_.size())
                              ? std::string("at a ") + placeTypeName(im.sim.venues_[static_cast<std::size_t>(v)].type)
                              : std::string("no place (a walk point)");
        const GoalTable& t = im.sim.tableFor(a);
        why += a.goal >= 0 && a.goal < t.stateCount() ? ", day state " + t.state(a.goal).name : std::string();
        std::pair<int, int>& c = out[why];
        (p.level == brain::Detail::Far ? c.second : c.first) += 1;
    }
    return out;
}

bool CityBrain::residentFar(int who) const {
    return who >= 0 && static_cast<std::size_t>(who) < impl_->people.size() &&
           impl_->people[static_cast<std::size_t>(who)].level == brain::Detail::Far;
}

int CityBrain::markerNamed(const std::string& name) const {
    const std::unordered_map<std::string, int>::const_iterator it = impl_->markerByName.find(name);
    return it == impl_->markerByName.end() ? -1 : it->second;
}

int CityBrain::residentCount() const { return impl_->machine ? static_cast<int>(impl_->people.size()) : 0; }

int CityBrain::residentNamed(const std::string& nameOrNumber) const {
    const Impl& im = *impl_;
    const std::unordered_map<std::string, int>::const_iterator it = im.personByName.find(nameOrNumber);
    if (it != im.personByName.end()) return it->second;
    if (nameOrNumber.empty() || nameOrNumber.find_first_not_of("0123456789") != std::string::npos) return -1;
    const long n = std::strtol(nameOrNumber.c_str(), nullptr, 10);
    return n >= 0 && n < static_cast<long>(im.people.size()) ? static_cast<int>(n) : -1;
}

std::string CityBrain::residentName(int who) const {
    return impl_->isPerson(who) ? impl_->people[static_cast<std::size_t>(who)].name : std::string();
}

std::string CityBrain::householdName(int who) const {
    const Impl& im = *impl_;
    if (!im.isPerson(who) || im.people[static_cast<std::size_t>(who)].household < 0) return "";
    return im.households[static_cast<std::size_t>(im.people[static_cast<std::size_t>(who)].household)].name;
}

std::vector<int> CityBrain::householdOf(int who) const {
    const Impl& im = *impl_;
    std::vector<int> out;
    if (!im.isPerson(who)) return out;
    const int h = im.people[static_cast<std::size_t>(who)].household;
    if (h < 0) return {who};
    for (const AgentId m : im.households[static_cast<std::size_t>(h)].members) out.push_back(static_cast<int>(m));
    return out;
}

int CityBrain::residentAgent(int who) const {
    return residentCount() > 0 && impl_->isPerson(who) ? impl_->people[static_cast<std::size_t>(who)].agent : -1;
}
void CityBrain::setWatched(int who) { impl_->watched = who; }

int CityBrain::residentOfAgent(int agent) const { return impl_->machine ? impl_->personOfAgent(agent) : -1; }

int CityBrain::residentCar(int who) const {
    const Impl& im = *impl_;
    if (residentCount() == 0 || !im.isPerson(who)) return -1;
    CarRef ref;
    ref.id = im.machine->agent(static_cast<AgentId>(who)).car;
    return im.car(ref).valid() ? static_cast<int>(ref.id) : -1;
}

std::vector<int> CityBrain::cars() const {
    std::vector<int> out;
    for (const Impl::Car c : impl_->cars) out.push_back(static_cast<int>(impl_->numberOf(c)));
    return out;
}

engine::Entity CityBrain::carEntity(int car) const { return impl_->carNumbered(car); }

bool CityBrain::carPose(int car, Vec2& pos, Vec2& heading) const {
    const Impl::Car c = impl_->carNumbered(car);
    if (!c.valid() || impl_->linkOf(c).away) return false;
    pos = impl_->carPos(c);
    heading = impl_->carFacing(c);
    return true;
}

bool CityBrain::inCar(int who) const { return impl_->isPerson(who) && impl_->agentOf(static_cast<AgentId>(who)).inCar >= 0; }

std::vector<int> CityBrain::membersOfCar(int car) const {
    const Impl& im = *impl_;
    std::vector<int> out;
    const Impl::Car c = im.carNumbered(car);
    if (!c.valid() || im.linkOf(c).household < 0) return out;
    for (const AgentId m : im.households[static_cast<std::size_t>(im.linkOf(c).household)].members)
        out.push_back(static_cast<int>(m));
    return out;
}

CarHolder CityBrain::carHolder(int car) const {
    const Impl::Car c = impl_->carNumbered(car);
    if (!c.valid() || impl_->keptOf(c).heldBy == brain::kNoAgent) return CarHolder::Nobody;
    return impl_->keptOf(c).heldBy == kOutsider ? CarHolder::Outsider : CarHolder::Resident;
}

std::string CityBrain::describeCar(int car) const {
    const Impl::Car c = impl_->carNumbered(car);
    return c.valid() ? impl_->carLine(c) : std::string("no household's car is car ") + std::to_string(car);
}

const std::vector<brain::Transition>& CityBrain::trace(int who) const {
    static const std::vector<brain::Transition> kNone;
    return impl_->isPerson(who) ? impl_->people[static_cast<std::size_t>(who)].trace : kNone;
}
const brain::Machine* CityBrain::machine() const { return impl_->machine.get(); }
const CityBrainCounts& CityBrain::counts() const { return impl_->counts; }
const CityBrainCost& CityBrain::cost() const { return impl_->cost; }
bool CityBrain::takeTouchedCars(std::vector<engine::Entity>& out) {
    out.insert(out.end(), impl_->touched.begin(), impl_->touched.end());
    impl_->touched.clear();
    const bool all = impl_->touchedOverflow;
    impl_->touchedOverflow = false;
    return !all;
}
brain::BrainTime CityBrain::now() const { return impl_->now(); }
bool CityBrain::dayOn(int who) const { return impl_->isPerson(who) && impl_->people[static_cast<std::size_t>(who)].dayOn; }
void CityBrain::setDay(bool on) {
    for (int who = 0; who < static_cast<int>(impl_->people.size()); ++who) setDay(who, on);
}
void CityBrain::setDay(int who, bool on) {
    if (!impl_->isPerson(who)) return;
    Impl::Person& p = impl_->people[static_cast<std::size_t>(who)];
    p.dayOn = on && (p.roleDay || !p.day.empty());
    if (static_cast<std::size_t>(who) < impl_->dayGateOf.size()) impl_->dayGateOf[static_cast<std::size_t>(who)] = 0;
}

std::string CityBrain::stateName(int who) const {
    return residentCount() > 0 && impl_->isPerson(who) ? impl_->table.states[impl_->machine->agent(static_cast<AgentId>(who)).state].name
                                                       : std::string();
}

std::string CityBrain::stateLabel(int who) const {
    return residentCount() > 0 && impl_->isPerson(who) ? impl_->table.states[impl_->machine->agent(static_cast<AgentId>(who)).state].label
                                                       : std::string();
}

std::string CityBrain::planReason(int who) const {
    return impl_->isPerson(who) ? impl_->people[static_cast<std::size_t>(who)].reason : std::string();
}

std::string CityBrain::markerTitle(int marker) const {
    const Impl& im = *impl_;
    if (marker < 0 || static_cast<std::size_t>(marker) >= im.markers.size()) return std::string();
    return im.placeTitle(im.markers[static_cast<std::size_t>(marker)].place);
}

int CityBrain::wantedMarker(int who) const {
    const Impl& im = *impl_;
    if (residentCount() == 0 || !im.isPerson(who)) return -1;
    PlaceRef target;
    target.id = im.machine->agent(static_cast<AgentId>(who)).intentTarget;
    return Impl::isMarker(target) && Impl::markerIndex(target) < im.markers.size() ? static_cast<int>(Impl::markerIndex(target)) : -1;
}

Vec2 CityBrain::standSpot(int who, int marker) const {
    const Impl& im = *impl_;
    if (marker < 0 || marker >= static_cast<int>(im.markers.size()) || who < 0) return Vec2(0, 0);
    return im.spotAt(im.markers[static_cast<std::size_t>(marker)], im.spotFor(marker, static_cast<AgentId>(who)));
}

std::string CityBrain::standingAt(int who) const {
    if (residentCount() == 0 || !impl_->isPerson(who)) return "";
    const Impl& im = *impl_;
    const Agent& body = im.agentOf(static_cast<AgentId>(who));
    if (body.inCar >= 0) return "";
    for (std::size_t i = 0; i < im.markers.size(); ++i) {
        const BrainMarker& m = im.markers[i];
        if (engine::atOrBefore((body.pos - im.spotAt(m, im.spotFor(static_cast<int>(i), static_cast<AgentId>(who)))).length(),
                               kWalkArrivedWithin, engine::kSamePoint))
            return m.name;
    }
    return "";
}

std::string CityBrain::planText(int who) const {
    if (residentCount() == 0 || !impl_->isPerson(who)) return "";
    const Impl& im = *impl_;
    const brain::AgentBrain& a = im.machine->agent(static_cast<AgentId>(who));
    std::string s;
    for (int i = 0; i < a.legCount; ++i) {
        PlaceRef end;
        end.id = a.legEnd[i];
        const brain::WayId way = a.legWay(i);
        s += (i ? ", " : "") + (way < im.table.ways.size() ? im.table.ways[way].name : std::string("?")) + ">" + im.placeName(end);
    }
    return s;
}

std::string CityBrain::traceText(int who) const {
    const Impl& im = *impl_;
    std::string s;
    for (const brain::Transition& t : trace(who))
        s += (s.empty() ? "" : " ") + im.table.states[t.state].name + "@" + std::to_string(t.at);
    return s;
}

void CityBrain::watchPlans(PlanWatch watch) { impl_->planWatch = std::move(watch); }

std::string CityBrain::describe(int who) const {
    const Impl& im = *impl_;
    if (residentCount() == 0) return std::to_string(im.markers.size()) + " markers, no resident with the agent brain on this level";
    if (!im.isPerson(who)) return "no resident " + std::to_string(who);
    const AgentId id = static_cast<AgentId>(who);
    const Impl::Person& person = im.people[id];
    const brain::AgentBrain& a = im.machine->agent(id);
    const Agent& body = im.agentOf(id);
    std::string s = person.name + (person.household >= 0 ? " of household " + im.households[static_cast<std::size_t>(person.household)].name
                                                         : std::string()) +
                    " = " + im.machine->describe(id);
    // the places it names, in words
    std::vector<uint32_t> named;
    named.push_back(a.intentTarget);
    for (int i = 0; i < a.legCount; ++i) named.push_back(a.legEnd[i]);
    std::sort(named.begin(), named.end());
    named.erase(std::unique(named.begin(), named.end()), named.end());
    s += " | places:";
    for (const uint32_t place : named) {
        PlaceRef p;
        p.id = place;
        s += " " + std::to_string(place) + " = " + im.placeName(p) + ";";
    }
    // WHERE THEY HAVE BEEN (ADR-0723): their last visits, oldest first
    if (id < im.visits.size() && im.visitCount[id] > 0) {
        const uint32_t n = im.visitCount[id], kept = std::min<uint32_t>(n, Impl::kVisitsKept);
        s += " | visits:";
        for (uint32_t k = n - kept; k < n; ++k) {
            const uint64_t v = im.visits[id][k % Impl::kVisitsKept];
            PlaceRef p;
            p.id = kMarkerTag | Impl::visitMarker(v);
            const uint32_t at = im.minuteOfDay(Impl::visitArrived(v)), stay = Impl::visitStay(v), way = Impl::visitWay(v);
            char clock[16];
            std::snprintf(clock, sizeof clock, " %02u:%02u ", at / 60, at % 60);
            s += clock + im.placeName(p);
            s += way == Impl::kVisitNoWay ? " (already there"
                 : way < im.travel.modes.size() ? " (by " + im.travel.modes[way].name : std::string(" (?");
            if (const uint32_t row = Impl::visitRow(v); row < im.sim.activityCatalog().defs.size())
                s += ", " + im.sim.activityCatalog().defs[row].name;
            s += stay == Impl::kVisitOpen ? std::string(", still there);") : ", " + std::to_string(stay) + " min);";
        }
    }
    const Vec2 where = body.pos;   // (in a car: the car's place, followCars)
    s += " | the person (sim agent " + std::to_string(person.agent) + ") is at " + fmt("%.1f", where.x) + " " +
         fmt("%.1f", where.y) + (body.inCar >= 0 ? " in the car" : " on foot") +
         (person.heldByDirector ? ", moved by a director" : "");
    if (person.household >= 0)
        for (const uint32_t carId : im.households[static_cast<std::size_t>(person.household)].cars) {
            CarRef ref;
            ref.id = carId;
            if (const Impl::Car c = im.car(ref); c.valid()) s += " | " + im.carLine(c);
        }
    else
        s += " | no household, no car";
    const std::map<AgentId, uint32_t>::const_iterator h = im.held.find(id);
    if (h != im.held.end()) {
        PlaceRef p;
        p.id = h->second;
        s += " | held for them: " + im.placeName(p);
    }
    if (person.roleDay) {
        // their role's day: the goal state they are in (ADR-0491)
        const Agent& agent = impl_->sim.agents_[static_cast<std::size_t>(person.agent)];
        const GoalTable& t = impl_->sim.tableFor(agent);
        s += std::string(" | role day ") + (person.dayOn ? "on" : "off (brain day on)") + ", " +
             (agent.goal >= 0 && agent.goal < t.stateCount() ? t.state(agent.goal).name : std::string("?"));
        // ...and the stop the one chooser gave them (ADR-0680): on the way to, or at
        const ActivityCatalog& cat = impl_->sim.activityCatalog();
        const auto rowName = [&](int i) { return i >= 0 && i < static_cast<int>(cat.defs.size()) ? cat.defs[static_cast<std::size_t>(i)].name : std::string(); };
        if (agent.tripActivity >= 0) s += " (choosing " + rowName(agent.tripActivity) + ")";
        else if (agent.atActivity >= 0) s += " (at " + rowName(agent.atActivity) + ")";
        if (!person.lastChoice.empty()) s += " | last choice: " + person.lastChoice;
    } else {
        s += std::string(" | day table ") + (person.day.empty() ? "none" : person.dayOn ? "on" : "off (brain day on)");
    }
    uint8_t bit = 0;
    std::string has;
    for (const std::string& name : im.travel.traits) {
        if ((a.traits >> bit) & 1u) has += (has.empty() ? "" : ", ") + name;
        ++bit;
    }
    s += " | traits: " + (has.empty() ? std::string("none") : has);
    s += " | needs: " + im.needs.line(static_cast<std::size_t>(who), im.sim.clockTotalHours_);
    if (im.machine->counts().errors > 0) s += std::string(" | last error: ") + im.machine->lastError();
    if (!person.reason.empty()) s += " | planned because: " + person.reason;
    return s;
}

std::vector<BrainPlanLeg> CityBrain::planLegs(int who) const {
    std::vector<BrainPlanLeg> out;
    if (residentCount() == 0 || !impl_->isPerson(who)) return out;
    const Impl& im = *impl_;
    const brain::AgentBrain& a = im.machine->agent(static_cast<AgentId>(who));
    Vec2 from(brain::fromCentimetres(a.originX), brain::fromCentimetres(a.originZ));
    for (int i = 0; i < a.legCount; ++i) {
        BrainPlanLeg leg;
        PlaceRef end;
        end.id = a.legEnd[i];
        leg.from = from;
        if (!im.walkTarget(end, leg.to)) leg.to = from;
        const brain::WayId way = a.legWay(i);
        if (way < im.travel.modes.size()) {
            leg.colour = im.travel.modes[way].colour;
            leg.way = im.travel.modes[way].name;
        }
        leg.underWay = i == a.legNow;
        leg.done = i < a.legNow;
        out.push_back(leg);
        from = leg.to;
    }
    return out;
}

bool CityBrain::goTo(int who, const std::string& marker, std::string* why) {
    Impl& im = *impl_;
    if (residentCount() == 0 || !im.isPerson(who)) {
        if (why) *why = residentCount() == 0 ? "this level has no resident with the agent brain" : "no such resident";
        return false;
    }
    const int at = markerNamed(marker);
    if (at < 0) {
        std::string names;
        for (const BrainMarker& m : im.markers) names += (names.empty() ? "" : ", ") + m.name;
        if (why) *why = "no marker \"" + marker + "\" (the markers: " + names + ")";
        return false;
    }
    Impl::Person& p = im.people[static_cast<std::size_t>(who)];
    p.dayOn = false;
    im.takeSpot(at, static_cast<AgentId>(who));
    const PlaceRef place = im.markerPlace(at, static_cast<AgentId>(who));
    if (!place.valid()) {
        if (why) *why = "marker \"" + marker + "\" has no spot left";
        return false;
    }
    im.machine->setIntent(static_cast<AgentId>(who), p.intentKind, place);
    return true;
}

bool CityBrain::setTrait(int who, const std::string& name, bool on, std::string* why) {
    Impl& im = *impl_;
    const int t = im.travel.trait(name);
    if (residentCount() == 0 || !im.isPerson(who) || t < 0) {
        std::string names;
        for (const std::string& n : im.travel.traits) names += (names.empty() ? "" : ", ") + n;
        if (why) *why = residentCount() == 0 ? "this level has no resident with the agent brain"
                        : !im.isPerson(who) ? "no such resident"
                                            : "no trait \"" + name + "\" in travel.lua (the traits: " + names + ")";
        return false;
    }
    const AgentId id = static_cast<AgentId>(who);
    im.machine->setTraits(id, static_cast<uint8_t>(on ? im.machine->agent(id).traits | (1u << t) : im.machine->agent(id).traits & ~(1u << t)));
    return true;
}

engine::KerbSpace CityBrain::carSpace(int who) const {
    engine::KerbSpace space;
    const Impl& im = *impl_;
    const Impl::Car c = im.carNumbered(residentCar(who));
    if (!c.valid()) return space;
    const CityCarKept& k = im.keptOf(c);
    if (!im.onRoad(c) && k.heldBy != kOutsider && im.isSpace(k.standing)) im.spaces->spaceOf(k.standing, space);
    return space;
}

int CityBrain::carOuting(int who) const {
    const int car = residentCar(who);
    if (car < 0) return -1;
    CarRef ref;
    ref.id = static_cast<uint32_t>(car);
    const Impl::Car c = impl_->car(ref);
    if (!c.valid()) return -1;
    const AgentId o = impl_->keptOf(c).outingOf;
    return o == brain::kNoAgent ? -1 : static_cast<int>(o);
}

std::size_t CityBrain::carsOnClock() const { return impl_->carsOnClock; }

int CityBrain::carsOnOutings() const {
    int n = 0;
    for (const Impl::Car c : impl_->cars)
        if (c.valid() && impl_->keptOf(c).outingOf != brain::kNoAgent) ++n;
    return n;
}

std::size_t CityBrain::carsInDriveways() const {
    std::size_t n = 0;
    for (const Impl::Car c : impl_->cars)
        if (c.valid() && !impl_->onRoad(c) && impl_->drivewayOf(impl_->keptOf(c).standing) &&
            impl_->keptOf(c).phase != CityCarPhase::Away)
            ++n;
    return n;
}

std::size_t CityBrain::drivewayCount() const { return impl_->model ? impl_->model->driveways.size() : 0; }

bool CityBrain::garageDoorAt(int driveway, Vec2& at) const {
    if (!impl_->model || driveway < 0 || static_cast<std::size_t>(driveway) >= impl_->model->driveways.size()) return false;
    const engine::ModelDriveway& d = impl_->model->driveways[static_cast<std::size_t>(driveway)];
    if (d.garage <= 0) return false;
    at = d.garageDoor();
    return true;
}

// A GARAGE DOOR IS WANTED UP while a car of this driveway is getting ready to back out, turning in or backing out, or
// on the road within reach of its mouth (coming home, or just gone): the door is up before the car is at it, and down
// again once it has gone or is in.
bool CityBrain::garageDoorWanted(int driveway) const {
    if (!impl_->model || driveway < 0 || static_cast<std::size_t>(driveway) >= impl_->model->driveways.size()) return false;
    const engine::ModelDriveway& d = impl_->model->driveways[static_cast<std::size_t>(driveway)];
    if (d.garage <= 0) return false;
    for (const Impl::Car c : impl_->cars) {
        if (!c.valid()) continue;
        const CityCarKept& k = impl_->keptOf(c);
        // (on the road: coming home to it, or just gone from it)
        if (k.phase == CityCarPhase::OnRoad && (impl_->drivewayOf(k.standing) == &d || impl_->drivewayOf(k.tripTo) == &d) &&
            (impl_->carPos(c) - d.mouth).length() < impl_->manoeuvre().doorReach)
            return true;
        if (impl_->drivewayOf(k.standing) != &d) continue;
        if (k.phase == CityCarPhase::WaitingForRoom || k.phase == CityCarPhase::TurningIn || k.phase == CityCarPhase::BackingOut) return true;
    }
    return false;
}

void CityBrain::setGarageDoorUp(int driveway, bool up) {
    if (driveway < 0) return;
    if (impl_->garageDoorUp.size() <= static_cast<std::size_t>(driveway)) impl_->garageDoorUp.resize(static_cast<std::size_t>(driveway) + 1, 0);
    impl_->garageDoorUp[static_cast<std::size_t>(driveway)] = up ? 1 : 0;
}

bool CityBrain::garageDoorIsUp(int driveway) const {
    return driveway >= 0 && static_cast<std::size_t>(driveway) < impl_->garageDoorUp.size() && impl_->garageDoorUp[static_cast<std::size_t>(driveway)] != 0;
}

std::string CityBrain::drivewaysLine() const {
    if (!impl_->model) return "no road model";
    static const char* const kPhase[] = {"standing", "waiting for room", "on the road", "away", "turning in", "backing out"};
    static_assert(std::size(kPhase) == static_cast<std::size_t>(CityCarPhase::BackingOut) + 1, "a name for every car phase");
    std::string out = std::to_string(impl_->model->driveways.size()) + " driveways";
    for (std::size_t i = 0; i < impl_->model->driveways.size(); ++i) {
        const engine::ModelDriveway& d = impl_->model->driveways[i];
        char buf[200];
        std::snprintf(buf, sizeof buf, "; %zu at %.1f %.1f%s", i, d.stall.x, d.stall.y,
                      d.garage > 0 ? (garageDoorIsUp(static_cast<int>(i)) ? " garage, door up" : " garage, door down") : "");
        out += buf;
        if (d.decked()) {   // (a garage's stall: its deck's height)
            std::snprintf(buf, sizeof buf, " on a deck at %.1f", d.stallY);
            out += buf;
        }
        for (std::size_t n = 0; n < impl_->cars.size(); ++n) {
            const Impl::Car c = impl_->cars[n];
            if (!c.valid() || impl_->drivewayOf(impl_->keptOf(c).standing) != &d) continue;
            const CityCarKept& k = impl_->keptOf(c);
            const int holder = k.heldBy == brain::kNoAgent || k.heldBy == kOutsider ? -1 : static_cast<int>(k.heldBy);
            std::snprintf(buf, sizeof buf, ", car %zu %s, held by resident %d, its household's residents", n, kPhase[static_cast<int>(k.phase)], holder);
            out += buf;
            if (impl_->d && impl_->bodyOf(c).vehicleClass < impl_->d->vehicleClasses().size())   // (what it is: ADR-0740)
                out.insert(out.find(", car ", out.size() - std::strlen(buf)) + 6 + std::to_string(n).size(),
                           " (" + impl_->d->vehicleClasses().at(impl_->bodyOf(c).vehicleClass).name + ")");
            for (int r = 0; r < residentCount(); ++r)
                if (residentCar(r) == static_cast<int>(impl_->idOf(c).index)) out += " " + std::to_string(r);
            if (k.phase == CityCarPhase::TurningIn || k.phase == CityCarPhase::BackingOut || impl_->ecs->has<CityCarOnDeck>(c)) {
                const engine::Vec3 at = impl_->poseOf(c).position;   // (where it is now, its height on a deck)
                std::snprintf(buf, sizeof buf, " (at %.1f %.1f %.1f%s)", at.x, at.y, at.z, impl_->ecs->has<CityCarOnDeck>(c) ? ", on a deck" : "");
                out += buf;
            }
        }
    }
    return out;
}

std::string CityBrain::carSpaceName(int who) const {
    const engine::KerbSpace space = carSpace(who);
    return space.valid() ? impl_->model->kerbSpaceName(space) : std::string();
}

engine::KerbSpace CityBrain::heldSpace(int who) const {
    engine::KerbSpace space;
    if (!impl_->isPerson(who)) return space;
    const std::map<AgentId, uint32_t>::const_iterator h = impl_->held.find(static_cast<AgentId>(who));
    if (h == impl_->held.end()) return space;
    PlaceRef p;
    p.id = h->second;
    impl_->spaces->spaceOf(p, space);
    return space;
}

engine::KerbSpace CityBrain::drivingTo(int who) const {
    engine::KerbSpace space;
    if (!impl_->isPerson(who)) return space;
    const brain::AgentBrain& a = impl_->machine->agent(static_cast<AgentId>(who));
    for (int i = a.legNow; i < a.legCount; ++i)
        if (a.legHandle(i) != brain::kNoHandle) {
            PlaceRef p;
            p.id = a.legEnd[i];
            impl_->spaces->spaceOf(p, space);
            return space;
        }
    return space;
}

bool CityBrain::holdsSound(std::string* why) const {
    const Impl& im = *impl_;
    const auto fault = [&](const std::string& what) {
        if (why) *why = what;
        return false;
    };
    for (std::map<AgentId, uint32_t>::const_iterator h = im.held.begin(); h != im.held.end(); ++h) {
        PlaceRef space;
        space.id = h->second;
        if (h->first >= im.people.size()) return fault("somebody who is no resident holds " + im.placeName(space));
        const std::string& name = im.people[h->first].name;
        for (std::map<AgentId, uint32_t>::const_iterator other = std::next(h); other != im.held.end(); ++other)
            if (other->second == h->second)
                return fault(name + " and " + im.people[other->first].name + " both hold " + im.placeName(space));
        // the hold belongs to a leg of their plan that is still to be driven and ends in that space
        const brain::AgentBrain& a = im.machine->agent(h->first);
        bool legEndsThere = false;
        for (int i = a.legNow; i < a.legCount; ++i)
            legEndsThere = legEndsThere || (a.legHandle(i) != brain::kNoHandle && a.legEnd[i] == h->second);
        if (!legEndsThere) return fault(name + " holds " + im.placeName(space) + ", where no leg left in their plan ends a drive");
    }
    return true;
}

bool CityBrain::carsSound(std::string* why) const {
    const Impl& im = *impl_;
    const auto fault = [&](const std::string& what) {
        if (why) *why = what;
        return false;
    };
    const auto inSpace = [&](Impl::Car c) {
        const CityCarKept& k = im.keptOf(c);
        return k.heldBy != kOutsider && k.phase != CityCarPhase::Away && k.phase != CityCarPhase::OnRoad && !im.onRoad(c);
    };
    for (const std::pair<const uint32_t, uint32_t>& o : im.occupant) {
        if (o.second == kTestCar) continue;
        PlaceRef space;
        space.id = o.first;
        CarRef ref;
        ref.id = o.second;
        const Impl::Car c = im.car(ref);
        if (!c.valid()) return fault(im.placeName(space) + " holds car " + std::to_string(o.second) + ", which is no household car");
        if (im.keptOf(c).standing != space)
            return fault(im.placeName(space) + " holds car " + std::to_string(o.second) + ", which stands in " + im.placeName(im.keptOf(c).standing));
        if (!inSpace(c)) return fault(im.placeName(space) + " holds car " + std::to_string(o.second) + ", which is on the road or away");
    }
    for (const Impl::Car c : im.cars) {
        const PlaceRef s = im.keptOf(c).standing;
        if (!inSpace(c) || !im.isSpace(s)) continue;
        const std::map<uint32_t, uint32_t>::const_iterator it = im.occupant.find(s.id);
        if (it == im.occupant.end() || it->second != im.numberOf(c))
            return fault("car " + std::to_string(im.numberOf(c)) + " stands in " + im.placeName(s) + ", which does not hold it");
    }
    // NO DRIVE ENDS IN SOMEBODY ELSE'S DRIVEWAY (ADR-0748, review P2-9): every leg still to drive ends in a space the
    // car may be left in
    for (std::size_t who = 0; who < im.people.size(); ++who) {
        const brain::AgentBrain& a = im.machine->agent(static_cast<AgentId>(who));
        if (!a.travelling()) continue;
        CarRef ref;
        ref.id = a.car;
        for (int i = a.legNow; i < a.legCount; ++i) {
            PlaceRef end;
            end.id = a.legEnd[i];
            if (a.legHandle(i) == brain::kNoHandle || !im.isSpace(end) || im.drivewayIndex(end) < 0) continue;
            if (!im.drivewayIsFor(end, ref))
                return fault(im.people[who].name + "'s drive ends in " + im.placeName(end) + ", another household's driveway");
        }
    }
    return true;
}

void CityBrain::occupyForTest(const engine::KerbSpace& space) {
    const PlaceRef place = impl_->spaces->placeOf(space);
    if (place.valid()) impl_->occupant[place.id] = kTestCar;
}

bool CityBrain::turnInForTest(int car, int driveway) {
    Impl& im = *impl_;
    const Impl::Car c = im.carNumbered(car);
    if (!c.valid() || driveway < 0 || static_cast<std::size_t>(driveway) >= im.model->driveways.size()) return false;
    CityCarKept& k = im.keptOf(c);
    if (k.phase != CityCarPhase::Standing || k.heldBy != brain::kNoAgent || im.onRoad(c)) return false;
    const PlaceRef stall = im.spaces->placeOfDriveway(static_cast<std::size_t>(driveway));
    CarRef ref;
    ref.id = static_cast<uint32_t>(car);
    if (!stall.valid() || !im.spaceFree(stall, ref, brain::kNoAgent)) return false;
    const engine::ModelDriveway& dw = im.model->driveways[static_cast<std::size_t>(driveway)];
    const Vec2 toward = dw.via.empty() ? dw.stall - dw.mouth : dw.via.front() - dw.mouth;
    im.standIn(c, stall);
    k.manoeuvreAt = dw.mouth;
    k.manoeuvreDir = toward.length() > 1e-6 ? toward * (1 / toward.length()) : dw.inward;
    k.manoeuvred = 0;
    k.tripWanted = false;
    im.writeCarPose(c, dw.mouth, k.manoeuvreDir);
    im.setPhase(c, CityCarPhase::TurningIn);
    return true;
}

// ---- Somebody the brain does not own (ADR-0443) ---------------------------------------------------------------------------

int CityBrain::nearestFreeCar(Vec2 p, Real radius) const {
    const Impl& im = *impl_;
    int best = -1;
    Real bestD = radius;
    for (const Impl::Car c : im.cars) {
        const CityCarLink& link = im.linkOf(c);
        if (link.driver >= 0 || link.away) continue;
        const Real d = (im.carPos(c) - p).length();
        if (d > bestD) continue;
        bestD = d;
        best = static_cast<int>(im.numberOf(c));
    }
    return best;
}

bool CityBrain::board(int agent, int car) {
    Impl& im = *impl_;
    const Impl::Car c = im.machine ? im.carNumbered(car) : Impl::Car{};
    if (!c.valid() || agent < 0 || agent >= static_cast<int>(im.sim.agents_.size())) return false;
    const Agent& a = im.sim.agents_[static_cast<std::size_t>(agent)];
    if (a.inCar >= 0) return false;
    // (nobody gets into a car with somebody at its wheel; and one of the brain's own people gets in by their plan,
    // unless a director has them)
    if (im.linkOf(c).driver >= 0 || im.linkOf(c).away || im.keptOf(c).heldBy == kOutsider) return false;
    const int who = im.personOfAgent(agent);
    if (who >= 0 && !im.people[static_cast<std::size_t>(who)].heldByDirector) return false;
    LOG_INFO << "[brain] household car (car " << car << ") taken where it stood by sim agent " << agent;
    im.seat(agent, c);
    im.outsiderTook(c, false);
    ++im.counts.takenStanding;
    return true;
}

bool CityBrain::alight(int agent) {
    Impl& im = *impl_;
    if (!im.machine || agent < 0 || agent >= static_cast<int>(im.sim.agents_.size())) return false;
    const Impl::Car c = im.carNumbered(im.sim.agents_[static_cast<std::size_t>(agent)].inCar);
    // (an outsider in the car is at its wheel)
    if (!c.valid() || im.keptOf(c).heldBy != kOutsider || im.linkOf(c).driver != agent) return false;
    im.unseat(agent, c, im.outOf(c));
    im.outsiderLeft(c);
    return true;
}

bool CityBrain::takenByPlayer(int car) {
    Impl& im = *impl_;
    const Impl::Car c = im.machine ? im.carNumbered(car) : Impl::Car{};
    if (!c.valid() || im.keptOf(c).heldBy == kOutsider) return false;
    const int who = im.aboard(c) ? static_cast<int>(im.keptOf(c).heldBy) : -1;
    if (who >= 0) {
        // THE DRIVER IS PUT OUT ON THE KERB SIDE of where the car is, and told the car is gone; what they do next is
        // their state's row to say
        const AgentId id = static_cast<AgentId>(who);
        Vec2 out;
        if (!im.kerbSideOf(im.carPos(c), out)) out = im.outOf(c);
        im.unseat(im.people[id].agent, c, out);
        ++im.counts.putOut;
        im.machine->post(id, im.vehicleGone);
    }
    LOG_INFO << "[brain] household car (car " << car << ") taken by the player"
             << (who >= 0 ? " with " + im.people[static_cast<std::size_t>(who)].name + " at its wheel" : std::string());
    im.outsiderTook(c, true);
    ++im.counts.takenDriven;
    return true;
}

bool CityBrain::carLeftAt(int car, Vec2 pos, Vec2 heading) {
    Impl& im = *impl_;
    const Impl::Car c = im.machine ? im.carNumbered(car) : Impl::Car{};
    // (a car the player took with the key is a physical Vehicle on this entity, VehicleSystem's to move: the near tier
    // retires the Vehicle first, then gives it back, CitySim::playerLeftCar)
    if (!c.valid() || im.keptOf(c).heldBy != kOutsider || im.ecs->has<engine::Vehicle>(c)) return false;
    engine::Transform& t = im.poseOf(c);
    setCarPose(t, pos, unit(heading, carHeading(t)), t.position.y);
    im.outsiderLeft(c);
    return true;
}

bool CityBrain::directorHolds(int agent, bool on) {
    Impl& im = *impl_;
    const int who = im.machine ? im.personOfAgent(agent) : -1;
    if (who < 0) return false;
    const AgentId id = static_cast<AgentId>(who);
    Impl::Person& p = im.people[id];
    if (on == p.heldByDirector) return true;
    p.heldByDirector = on;
    if (on) {
        // the brain's own walk stops being stepped at once (the director may send them somewhere this very frame)
        p.walk = Impl::WalkPhase::None;
        p.steps.clear();
        Agent& a = im.agentOf(id);
        a.directedPace = 0;
        a.directedRide = Ride::None;
        ++im.counts.held;
        im.machine->post(id, im.possessed);
    } else {
        // let go: still the brain's (the possession channel has just handed them back to a day they do not keep)
        im.sim.setAgentDirected(agent, true);
        // out of the household's car the director had them in
        if (im.agentOf(id).inCar >= 0) alight(agent);
        im.haltWalker(id);
        ++im.counts.letGo;
        im.machine->post(id, im.released);
    }
    return true;
}

// ---- The city sim's calls (declared in city_sim.h) ---------------------------------------------------------------------

bool CitySim::startBrain(engine::World& world, const std::vector<engine::CityMarker>& markers,
                         const std::vector<engine::CityResident>& residents, const std::vector<engine::CityHousehold>& households,
                         const std::vector<int>& agentOf, const std::vector<int>& classOfSlot, std::string* report,
                         bool drivableSpacesOnly, const PlaceMap* places) {
    std::shared_ptr<CityBrain> made = std::make_shared<CityBrain>(*this);
    made->setPlaces(places);
    if (!made->start(world, markers, residents, households, agentOf, classOfSlot, report, drivableSpacesOnly)) return false;
    brain_ = std::move(made);
    return true;
}

void CitySim::tickBrain(Real dt) { brain_->tick(dt); }
void CitySim::brainNoteHeld(int agent, bool on) {
    if (brain_) brain_->directorHolds(agent, on);
}

}  // namespace citysim
