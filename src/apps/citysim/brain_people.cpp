#include "brain_people.h"

#include "city_brain.h"   // kMarkerSpots
#include "city_sim.h"
#include "households.h"
#include "places.h"

#include "../../engine/procgen/city/roads/road_model.h"
#include "../../proc_rng.h"

#include <algorithm>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>

namespace citysim {

namespace {

// One place's marker, made once: where its door fronts the road, the point a person stands at, and how many people
// use it so far.
struct PlaceMarker {
    bool tried = false, resolved = false;
    int walkPart = -1;   // the part of the walks its stand joins (-1: none)
    engine::RoadFrontage frontage;
    engine::CityMarker marker;
    std::size_t users = 0;
};

}  // namespace

std::string BrainPeople::walkPartsText() const {
    // (the households in each part of the walks, most first: the first few named, the rest summed)
    constexpr std::size_t kNamed = 12;
    std::string t = std::to_string(householdsByWalkPart.size()) + " parts of the walks, households in each:";
    int rest = 0;
    for (std::size_t i = 0; i < householdsByWalkPart.size(); ++i) {
        if (i < kNamed) t += (i ? ", " : " ") + std::to_string(householdsByWalkPart[i].second);
        else rest += householdsByWalkPart[i].second;
    }
    if (householdsByWalkPart.size() > kNamed)
        t += " and " + std::to_string(rest) + " in the other " + std::to_string(householdsByWalkPart.size() - kNamed);
    return t + "; " + std::to_string(homesOffTheWalks) + " households in a home on no walk";
}

std::string BrainPeople::describe() const {
    return std::to_string(residents.size()) + " people in " + std::to_string(households.size()) + " households, " +
           std::to_string(cars) + " cars, " + std::to_string(workers) + " with a job to go to, " +
           std::to_string(markers.size()) + " homes (" + walkPartsText() + "); left out: " + std::to_string(homesUnusable) +
           " households whose home has no street beside it, " + std::to_string(carsNoSpace) + " cars with no kerb space (" +
           std::to_string(spacesHeld) + " of the " + std::to_string(kerbSpaces) + " kerb spaces held)" +
           byHomeText();
}

std::string BrainPeople::byHomeText() const {
    std::string t;
    for (const ByHome& h : byHome)
        t += "; " + h.home + ": " + std::to_string(h.households) + " households, " + std::to_string(h.carsMade) + " of " +
             std::to_string(h.carsAsked) + " cars made, " +
             std::to_string(static_cast<int>(h.carsMade > 0 ? h.walkMetres / h.carsMade + 0.5 : 0)) + " m from home on average, " +
             std::to_string(h.carsFar) + " beyond 200 m";
    return t;
}

engine::CityMarker placeMarkerSpec(const Place& p, PlaceId id, const engine::RoadModel& model) {
    engine::CityMarker m;
    m.name = placeMarkerName(id);
    // (a home or a job is the person's own: no other place of a kind is the same to them, CityMarker::kind)
    bool known = false;
    if (p.frontage.onStreet())
        for (const engine::ModelStreet& s : model.streets)
            if (s.id == p.frontage.street) { known = true; break; }
    if (known) {
        m.stated = true;
        m.street = p.frontage.street;
        m.station = p.frontage.station;
        m.dir = p.frontage.dir;
    } else {
        m.x = p.entrance.x;
        m.z = p.entrance.y;
    }
    return m;
}

std::string placeMarkerName(PlaceId id) { return "place_" + std::to_string(id); }

PlaceId placeOfMarkerName(const std::string& name) {
    static const std::string kPrefix = "place_";
    if (name.size() <= kPrefix.size() || name.compare(0, kPrefix.size(), kPrefix) != 0) return kNoPlace;
    PlaceId id = 0;
    for (std::size_t i = kPrefix.size(); i < name.size(); ++i) {
        if (name[i] < '0' || name[i] > '9') return kNoPlace;
        id = id * 10 + static_cast<PlaceId>(name[i] - '0');
    }
    return id;
}

std::unordered_map<std::string, uint32_t> streetIndex(const engine::RoadModel& model) {
    std::unordered_map<std::string, uint32_t> streetOf;
    for (uint32_t s = 0; s < model.streets.size(); ++s) streetOf.emplace(model.streets[s].id, s);
    return streetOf;
}

engine::RoadFrontage placeFrontage(const Place& p, PlaceId id, const engine::RoadModel& model,
                                   const std::unordered_map<std::string, uint32_t>& streetOf) {
    const engine::CityMarker m = placeMarkerSpec(p, id, model);
    if (m.stated) {
        const std::unordered_map<std::string, uint32_t>::const_iterator s = streetOf.find(m.street);
        if (s != streetOf.end()) return model.frontageOn(engine::ModelStreetId(s->second), m.station, m.dir);
        return engine::RoadFrontage{};
    }
    return model.frontageAt(Vec2(m.x, m.z));
}

bool brainPeopleFromHouseholds(const CitySim& sim, const PlaceMap& places, const engine::RoadModel& model, int most,
                               const BrainPlaceWalkPart& walkPart, uint32_t seed,
                               BrainPeople& out, std::string* why, const std::vector<std::string>& firstKinds) {
    out = BrainPeople{};
    const PeopleCatalog& people = sim.people();
    const BrainPeopleRules& rules = people.brain;
    if (!rules.given) {
        if (why) *why = "people.lua has no `people.brain`: what the brain's people own and do";
        return false;
    }
    engine::ProcRng rng(seed, 0xB4A1F0E5ull);

    // EACH HOUSEHOLD'S MEMBERS, the sim's agents in their order
    const HouseholdPlan& plan = sim.households();
    std::vector<std::vector<int>> members(plan.households.size());
    const std::vector<Agent>& agents = sim.agents();
    for (std::size_t i = 0; i < agents.size(); ++i) {
        const int h = agents[i].household;
        if (h >= 0 && h < static_cast<int>(members.size())) members[static_cast<std::size_t>(h)].push_back(static_cast<int>(i));
    }

    // THE STREETS BY ID (a place's door states its street by the road file's id)
    const std::unordered_map<std::string, uint32_t> streetOf = streetIndex(model);
    std::vector<PlaceMarker> placeMarker(places.places().size());
    const auto markerOf = [&](PlaceId id) -> PlaceMarker& {
        PlaceMarker& pm = placeMarker[static_cast<std::size_t>(id)];
        if (pm.tried) return pm;
        pm.tried = true;
        const Place& p = places[id];
        engine::CityMarker& m = pm.marker;
        m = placeMarkerSpec(p, id, model);
        pm.frontage = placeFrontage(p, id, model, streetOf);
        engine::Vec2 stand;
        if (!pm.frontage.valid() || !pm.frontage.street.valid() || !model.sidewalkBeside(pm.frontage, stand)) return pm;
        pm.resolved = true;
        pm.walkPart = walkPart ? walkPart(stand, pm.frontage) : 0;
        return pm;
    };
    const auto use = [&](PlaceMarker& pm, std::size_t people) {
        if (pm.users == 0) out.markers.push_back(pm.marker);
        pm.users += people;
    };

    // THE HOUSEHOLDS, whole, in a seeded order, until `most` people. (Not the plan's own order: it fills the halls' beds
    // first, so its head is all students.)
    std::vector<std::size_t> order(plan.households.size());
    for (std::size_t h = 0; h < order.size(); ++h) order[h] = h;
    for (std::size_t i = order.size(); i > 1; --i) std::swap(order[i - 1], order[static_cast<std::size_t>(rng.below(static_cast<int>(i)))]);
    // ...the kinds the level asks for first, in the order it names them (day_lab: a family, then a couple), each kind's
    // households still in the seeded order
    if (!firstKinds.empty()) {
        const std::vector<HouseholdType>& kinds = sim.people().households;
        const auto rank = [&](std::size_t h) {
            const uint16_t t = plan.households[h].type;
            if (t >= kinds.size()) return firstKinds.size();
            return static_cast<std::size_t>(std::find(firstKinds.begin(), firstKinds.end(), kinds[t].name) - firstKinds.begin());
        };
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return rank(a) < rank(b); });
    }
    std::map<int, int> byPart;   // households by their home's walk part
    using SpaceKey = std::tuple<uint32_t, int, uint32_t>;
    std::set<SpaceKey> heldSpaces;
    std::vector<engine::KerbSpace> holdingSpaces;
    for (const std::size_t h : order) {
        const Household& hh = plan.households[h];
        const std::vector<int>& who = members[h];
        if (who.empty() || hh.place == kNoPlace) continue;
        if (static_cast<int>(out.residents.size() + who.size()) > most) continue;   // (a smaller one may still fit)
        // the draws for this household come first, whether it is taken or not, so one left out moves nobody else's
        int drivers = 0;
        for (const int a : who) {
            const int st = agents[static_cast<std::size_t>(a)].stage;
            drivers += st >= 0 && !people.stages[static_cast<std::size_t>(st)].walks ? 1 : 0;
        }
        // (no space finder: no driving on the level, so no household has a car; the draw is made all the same, so the
        // seeded stream is the one it would be)
        // (the cars it owns, drawn with the households by its kind of home: CitySim::assignPlaces, ADR-0573)
        const BrainPeopleRules::HomeCars* kind = rules.carsFor(places[hh.place].dwellingCount);
        // (its cars' spaces, dealt with the households: CitySim::assignPlaces, ADR-0573)
        const std::vector<engine::KerbSpaceNear>& dealt = plan.carSpaces.size() > h ? plan.carSpaces[h] : std::vector<engine::KerbSpaceNear>{};
        // (...and its own driveway, its first car's: ADR-0731)
        const int driveway = plan.carDriveway.size() > h ? plan.carDriveway[h] : -1;
        // (...and the car park stalls its other cars hold: ADR-0732)
        const std::vector<int>& stalls = plan.carStalls.size() > h ? plan.carStalls[h] : std::vector<int>{};
        const int cars = std::min(static_cast<int>(hh.cars), static_cast<int>(dealt.size() + stalls.size()) + (driveway >= 0 ? 1 : 0));
        const int kerbCars = std::min(static_cast<int>(dealt.size()), cars - (driveway >= 0 ? 1 : 0));
        const int stallCars = std::max(0, cars - (driveway >= 0 ? 1 : 0) - kerbCars);
        BrainPeople::ByHome* tally = nullptr;
        if (kind) {
            const std::size_t k = static_cast<std::size_t>(kind - rules.cars.data());
            if (out.byHome.size() < rules.cars.size()) {
                out.byHome.resize(rules.cars.size());
                for (std::size_t i = 0; i < rules.cars.size(); ++i) out.byHome[i].home = rules.cars[i].home;
            }
            tally = &out.byHome[k];
        }
        PlaceMarker& home = markerOf(hh.place);
        if (!home.resolved) {   // (no street beside its door: the brain has nowhere to put them)
            ++out.homesUnusable;
            continue;
        }
        if (home.walkPart < 0) ++out.homesOffTheWalks;   // (they live there all the same; their trips find no way)
        else ++byPart[home.walkPart];
        // ITS CARS, each holding a free kerb space near home (fewer when there are not enough)
        // (the nearest free ones first, as far as people.lua's brain.parking walk: a block of flats' near kerbs fill, and
        // its later households' cars stand a street or two away, ADR-0573)
        std::vector<SpaceKey> holding;
        holdingSpaces.clear();
        double walked = 0;
        int far = 0;
        for (int c = 0; c < kerbCars; ++c) {
            const engine::KerbSpaceNear& found = dealt[static_cast<std::size_t>(c)];
            const engine::KerbSpace& s = found.space;
            holding.push_back(SpaceKey{s.street.index, s.dir, s.index});
            holdingSpaces.push_back(s);
            walked += found.distance;
            far += found.distance > 200.0 ? 1 : 0;
        }
        heldSpaces.insert(holding.begin(), holding.end());
        if (tally) {
            ++tally->households;
            tally->carsAsked += hh.carsAsked;
            tally->carsMade += static_cast<int>(holding.size()) + stallCars + (driveway >= 0 && cars > 0 ? 1 : 0);
            tally->carsFar += far;
            tally->walkMetres += walked;
        }
        use(home, who.size());
        engine::CityHousehold made;
        made.name = "h" + std::to_string(h);
        // (each car gives the space it holds by its numbers, so the brain stands it in exactly that one: ADR-0755)
        const auto inDriveway = [&](int dw) {
            engine::CityHousehold::Car c;
            c.near = home.marker.name;
            c.driveway = dw;
            return c;
        };
        if (driveway >= 0 && cars > 0) made.cars.push_back(inDriveway(driveway));
        for (const engine::KerbSpace& sp : holdingSpaces) {
            engine::CityHousehold::Car c;
            c.near = home.marker.name;
            c.kerbStreet = static_cast<int>(sp.street.index);
            c.kerbDir = sp.dir;
            c.kerbIndex = sp.index;
            made.cars.push_back(c);
        }
        for (int k = 0; k < stallCars; ++k) made.cars.push_back(inDriveway(stalls[static_cast<std::size_t>(k)]));
        out.cars += static_cast<int>(holding.size()) + stallCars + (driveway >= 0 && cars > 0 ? 1 : 0);
        // ITS PEOPLE, each the agent who is them
        for (const int a : who) {
            const Agent& agent = agents[static_cast<std::size_t>(a)];
            engine::CityResident r;
            r.name = "r" + std::to_string(a);
            r.home = home.marker.name;
            r.intent = rules.intent;
            r.drives = agent.stage < 0 || !people.stages[static_cast<std::size_t>(agent.stage)].walks;
            for (const std::pair<std::string, double>& t : rules.traits)
                if (rng.next() < t.second) r.traits.push_back(t.first);
            // THEIR DAY is their role's, run by the brain on the sim's clock (ADR-0491)
            r.roleDay = true;
            if (agent.workPlace != kNoPlace && agent.workPlace != hh.place) ++out.workers;
            made.members.push_back(r.name);
            out.residents.push_back(r);
            out.agents.push_back(a);
        }
        out.households.push_back(made);
    }
    out.carsNoSpace = plan.carsNoSpace;
    out.kerbSpaces = static_cast<int>(engine::kerbSpaceCounts(model).spaces);
    out.spacesHeld = static_cast<int>(heldSpaces.size());
    for (const std::pair<const int, int>& kv : byPart) out.householdsByWalkPart.push_back(kv);
    std::stable_sort(out.householdsByWalkPart.begin(), out.householdsByWalkPart.end(),
                     [](const std::pair<int, int>& a, const std::pair<int, int>& b) { return a.second > b.second; });
    return true;
}

}  // namespace citysim
