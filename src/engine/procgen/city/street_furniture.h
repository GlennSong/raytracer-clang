#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_STREET_FURNITURE_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_STREET_FURNITURE_H

#include "road_mesh.h"      // RoadDeckField: where the asphalt really is
#include "road_network.h"   // RoadClass
#include "polygon.h"
#include "../../../rt_math.h"
#include <cstdint>
#include <functional>
#include <vector>

namespace engine {

struct RoadModel;

// Build-time street furniture (device: "place the stop lights when we build
// the city instead of during the simulation ... The simulation should use it
// but it shouldn't be responsible for where they are"). The city build plans
// WHERE every signal pole and street lamp stands, from the level's road model
// (its streets' centre lines and cross-sections, its junctions' arms and stated
// controls; #306: the street map it was planned on went); the sim animates the
// lenses and reacts to the phases but never invents a pole.

// A model arm as one key: its city (an index into LevelRoadModel::cities), junction and arm.
inline int64_t packFurnitureArm(int city, int junction, int arm) {
    return (static_cast<int64_t>(city) << 40) | (static_cast<int64_t>(junction) << 16) | static_cast<int64_t>(arm);
}

// One signalled approach: the pole foot on the near-right junction corner and
// the direction the three-lamp head faces (toward its approaching traffic), and
// the road-model arm it governs.
struct SignalSpot {
    Vec3 base;
    Vec3 face;
    int64_t arm = -1;   // packFurnitureArm(city, junction, arm)
    int city = -1, junction = -1, armIndex = -1;
};

// One city's road model, for the planner: the model and its index in LevelRoadModel::cities.
struct FurnitureCity {
    const RoadModel* model = nullptr;
    int city = 0;
};
// A lamp's street: its city and the model street it lights (-1: none).
struct LampStreet {
    int city = -1;
    int street = -1;
};

// WHAT A STREET IS LIKE, for its planting (Glenn: "some have trees, some don't, some have them spaced differently ...
// a way to denote suburbs vs downtown, poor vs wealthy areas, newly developed areas vs old areas"). The city build
// answers it from its lots and the ground; planStreetFurniture picks each street's planting from it.
struct StreetCharacter {
    enum Kind : uint8_t { Residential, Downtown, Commercial, Industrial, OldTown, Rural };
    Kind kind = Residential;
    Real wealth = 0.5;     // 0 poor .. 1 well off
    Real age = 0.5;        // 0 just built .. 1 the oldest streets in town
    bool coastal = false;  // low ground by the sea
    Real highland = 0;     // 0 below the upland line .. 1 at the mountain line: a hill town's streets (no palms; conifers)
};

// The street trees' kinds (the loader models each from real_tree.h): the forest's broadleaves and the island's own.
enum class StreetSpecies : uint8_t { Maple, Oak, Beech, RoyalPalm, CoconutPalm, Monkeypod, Poinciana, Jacaranda, Plumeria, Pine, Spruce, Birch, Count };
const char* streetSpeciesName(StreetSpecies s);   // its real_tree.h name ("royal_palm", ...)

// ONE STREET'S PLANTING: nothing; an avenue of one kind at a close even spacing; a mix; a few survivors with gaps; a
// row of young saplings; palms. Spacing, size and gaps by the scheme.
struct StreetPlanting {
    enum Scheme : uint8_t { None, Avenue, Mixed, Sparse, Saplings, Palms, Flowering };
    Scheme scheme = Mixed;
    StreetSpecies species[3] = {StreetSpecies::Maple, StreetSpecies::Oak, StreetSpecies::Beech};
    int kinds = 3;           // how many of species[] it draws from
    Real spacing = 9.0;      // metres along one kerb
    Real scaleLo = 0.75, scaleHi = 1.1;   // of each kind's street height
    Real gaps = 0.0;         // the share of pits left empty (a tree lost, never replaced)
    bool oneSide = false;    // only the one kerb
};
const char* plantingSchemeName(StreetPlanting::Scheme s);
// The planting a street of this character and class gets; `u`, `v` its own draws in [0,1) (the same street, the same
// planting along its length).
StreetPlanting choosePlanting(const StreetCharacter& c, RoadClass klass, Real u, Real v);

// THE KERB LINE as a query: how deep a point stands inside the drawn driving surface (RoadBandDebug::loops,
// outers and holes alike, even-odd), 0 outside; distances are found within `reach` of the point. The furniture
// planner walks its placements off it, and the level gates measure them against it -- one surface, not a model.
class KerbLine {
public:
    explicit KerbLine(const std::vector<Poly2>* loops, Real reach = 40);
    bool empty() const { return !loops_ || loops_->empty(); }
    Real depth(const Vec2& at) const;
private:
    struct Box { Real x0, z0, x1, z1; };
    const std::vector<Poly2>* loops_ = nullptr;
    std::vector<Box> box_;
    Real reach_ = 40;
};

struct StreetFurnitureParams {
    // Sidewalk band width (RoadLook::sidewalk): the junction PAD spans
    // verge-to-verge, i.e. carriageway half-width + THIS, so a pole placed
    // without it stands on the pad's asphalt — the "stoplight in the middle
    // of the road". The kerb-corner pole must back off past the pad mouth —
    // and, at an ACUTE corner, further still, until it clears the
    // neighbouring arm's carriageway too (the metro's organic grid put a
    // pole inside the neighbour's ribbon at every corner under ~75 degrees).
    Real sidewalkWidth = 3.5;
    // THE ASPHALT THAT WAS ACTUALLY DRAWN. Every placement here reasons from nav link
    // WIDTHS, and a link's width is its own road's — so a pole clears the street it
    // belongs to and stands on the junction pad, or on the freeway crossing behind it
    // (metro_v2_test: 50 of 2057 lamps and 3 of 288 poles inside a carriageway; the
    // lattice metro has shipped that way). The deck field is the one thing that cannot
    // be wrong about where the road is: given it, a placement that lands on asphalt is
    // walked out along its own kerb normal. Null = width-only, as before.
    const RoadDeckField* deck = nullptr;
    // ...and its KERB LINE (RoadBandDebug::loops, even-odd): the boundary of the whole driving surface. A lane
    // city's deck field holds each road at its carriageway width, so the asphalt FILLING A JUNCTION'S CORNERS --
    // no one road's carriageway -- read as clear, and a corner pole stood on it, past the end of the sidewalk
    // (metro_v2_test, 2026-10-20: 7 of 280 poles, the worst 3.75 m in, at a wedge between two streets). Given
    // the loops, a placement is walked off them too. Null = the deck alone.
    const std::vector<Poly2>* kerbLoops = nullptr;
    // 26 m between lamps: close enough that the 34 m pools OVERLAP rather
    // than leaving a dark gap between every pair (device: "it's pretty dark
    // in the city at night").
    Real lampSpacing = 26.0;       // metres between lamps along one direction
    Real lampVerge = 1.2;          // beyond the kerb, matching ped verge
    // The gate that left every ARTERIAL dark. Its comment said "no lamps on
    // freeway-width carriageways", but freeways and ramps are already
    // excluded by road CLASS above — so all this actually did was reject
    // arterials, whose carriageway is 17 m in the metro recipe against this
    // 16 m bar. The main roads of the city had no street lighting at all.
    // Kept as a real guard for anything genuinely wider than a city street.
    Real maxLampRoadWidth = 26.0;
    Real curbGap = 0.8;            // pole stands this far beyond the kerb
    Real lampHeight = 4.6;         // = street_kit LampParams.height (head Y)
    // 10 m, not 12: junction corners are exactly where a pedestrian wants
    // light. Still clear of the signal poles, which stand ~9.6 m out.
    Real junctionClear = 10.0;     // no lamps this close to a junction corner
    // KERB LIFE (the city's next ten #3): street trees in pits along every city street with a pavement, a litter
    // bin at each corner, bike racks and newspaper boxes along the main streets. Off = lamps and signals only.
    bool kerbLife = true;
    Real treeSpacing = 9.0;        // metres between street trees along one kerb
    Real treeVerge = 1.5;          // the pit's centre beyond the kerb
    Real treeJunctionClear = 13.0; // sightlines: no tree this close to a junction
    Real propSpacing = 55.0;       // a bike rack or a pair of news boxes every this many metres of main-street kerb
    // The character of the street at a point (null: every street planted the one way, the three broadleaves at
    // treeSpacing, as before)
    std::function<StreetCharacter(Vec2)> character;
    // THE KERB PROPS THAT ARE DATA (street_props.lua, ADR-0354): each placed along the kerbs in a pass after the
    // planner's own, every `every` metres a side, `verge` out onto the pavement, `junction` clear of a corner. Their
    // KerbProps carry kind kFirstDataKind + their index here.
    struct KerbKind {
        Real every = 90.0;
        Real verge = 0.55;
        Real junction = 6.0;
        bool mainOnly = false;
        bool atBusStops = false;   // one at each bus stop of the roads' lines (ADR-0485), on the stop's kerb, `verge` out
        // ...the first such kind whose room the stop's pavement has: at least this wide, or this at a regional line's
        // stop (ADR-0575; 0: any)
        Real minPavement = 0, minPavementRegional = 0;
    };
    std::vector<KerbKind> kerbKinds;
    // HOW MANY TREES, AND HOW BIG, BY THE STREET'S WIDTH (street_props.lua `street_trees`, ADR-0779; Glenn, 2026-12-22:
    // "Maybe wider streets could have trees. For residentials and close buildings we could have narrower or smaller
    // trees ... some streets can also have their trees removed"): laid over what the street's character plants. As
    // declared here it changes nothing.
    struct TreeRule {
        Real bare = 0;       // the share of streets with no trees at all
        Real spacing = 1;    // times the planting's own
        Real crown = 0;      // the widest a tree may reach from its trunk, metres (0: as it grows)
        std::vector<StreetSpecies> kinds;     // what may grow here (empty: any)...
        std::vector<StreetSpecies> instead;   // ...and what takes the place of the rest, a street one kind for one
    };
    Real wideFrom = 0;       // a carriageway this wide is a wide street
    TreeRule wide, narrow;
    // A key the same along one stated street run (the trees' "same street": LevelRoadModel::runKey), 0: none (the
    // bearing key then).
    std::function<uint64_t(int city, int street)> streetRun;
    // Every junction's stated control is read (junctionLit: one pole per arm of a lit junction). False: the road file
    // states no controls, and a junction of four arms or more is lit.
    bool controlsStated = true;
};

// A street tree (its pit's centre, on the pavement), its size and which of the tree kit's varieties it is.
struct StreetTree { Vec3 base; Real scale = 1; uint32_t variety = 0; StreetSpecies species = StreetSpecies::Maple;
                    Real yaw = 0;      // its turn: set when it is fitted beside the buildings (tree_room.h)
                    Real crown = 0; }; // the widest it may reach from its trunk (TreeRule; 0: as it grows)
// A small kerb piece: where it stands, the street's direction there (+X of the prototype), and what it is.
// `toPavement`: from the street's centre out to the piece (the prototype's +Z), so it faces the right way whichever
// side of its link the pavement is.
struct KerbProp {
    enum Kind : uint8_t { Bin, BikeRack, NewsBoxes };
    static constexpr uint8_t kFirstDataKind = 3;   // kerbKinds[kind - 3] (street_props.lua)
    Vec3 base;
    Vec2 toPavement{0, 1};
    uint8_t kind = Bin;
    // AT A BUS STOP (ADR-0575): the lines that call there, by their ids in the road file, for its timetable
    std::vector<std::string> lines;
};

struct StreetFurniturePlan {
    std::vector<SignalSpot> signals;
    // Signalled approaches that got NO pole (both kerb corners buried in asphalt): the
    // junction each one enters. The driving still phases them; this names where the
    // drawn city is missing a light (Glenn: "the stoplights aren't showing up in some
    // places").
    std::vector<Vec2> unpoledApproaches;
    int unarmedApproaches = 0;     // arms of a lit junction with no street or no mouth: phased, no pole
    std::vector<Vec3> lampBases;   // pole feet (instance translations)
    std::vector<Vec3> lampHeads;   // bulb positions (night point lights)
    std::vector<LampStreet> lampStreets;   // the street each lamp lights, beside lampBases (ADR-0421)
    std::vector<StreetTree> trees; // kerb life (StreetFurnitureParams::kerbLife)
    std::vector<KerbProp> props;
    int planted[8] = {0};          // street pieces by StreetPlanting::Scheme (with a character)
};

// Plan every pole from the road model: a signal per arriving arm of every lit junction (junctionLit, its stated
// control), standing at the arm's mouth on the kerb corner; lamps, street trees and kerb props marching along each
// kerb of each street that has a sidewalk there. `ground` is the road surface height, so every base sits on it.
StreetFurniturePlan planStreetFurniture(
    const std::vector<FurnitureCity>& cities, const std::function<Real(Real, Real)>& ground,
    const StreetFurnitureParams& params = {});

}  // namespace engine

#endif
