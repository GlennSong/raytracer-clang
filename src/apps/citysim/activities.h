#ifndef RAYTRACER_CITYSIM_ACTIVITIES_H
#define RAYTRACER_CITYSIM_ACTIVITIES_H

// ACTIVITY SPOTS (the behaviour plan, step 2; Glenn: "do they use existing tech? Or do you need to build a system to
// define npc behavior?"). The world ADVERTISES what a body can do where -- a bench to sit on, a stand to watch from,
// a lab bench to stand at, a track to run, a pitch to play on -- and a goal state asks for "an activity of these kinds,
// with these tags" instead of naming a C++ target. The seats people already sit on (the furniture library, M5) are the
// first kind; new behaviours are new kinds and new spots, data on top of one reservation registry.
//
//   kind   what the body does there (and so how it is drawn)
//   tags   where it is, for a goal to filter on: on the campus, in a park, by the sports field
//
// One registry, one reservation per spot: nobody shares a seat, and a spot is released on every way out of it.

#include <cstdint>
#include <string>
#include <vector>

namespace citysim {

enum class SpotKind : uint8_t {
    Sit,     // a seat: walk to it, sit facing its way, walk back
    Lie,     // a bed, a lawn
    Stand,   // at a lectern, a lab bench, a rail
    Jog,     // a loop to run (a track)
    Play,    // a place to play (a pitch)
    Watch,   // a place to stand and watch from
    Count
};
const char* spotKindName(SpotKind k);
bool spotKindFromName(const std::string& name, SpotKind& out);
inline uint32_t spotKindBit(SpotKind k) { return 1u << static_cast<unsigned>(k); }

// Where a spot is (bits), for a goal to require.
namespace spot_tag {
constexpr uint32_t kCampus = 1;   // on a university campus: its quad, its courtyard, by its sports field
constexpr uint32_t kPark = 2;     // in a park
constexpr uint32_t kSports = 4;   // at the sports field
constexpr uint32_t kBeach = 8;    // on the beach (a lounger, a towel: the furniture library's "beach" tag)
constexpr uint32_t kTransit = 16; // at a bus stop: its shelter's bench (street_props.lua `seat_tags`, ADR-0575)
}  // namespace spot_tag
uint32_t spotTagFromName(const std::string& name);   // 0 for an unknown name

// What a goal asks for: any of `kinds`, carrying ALL of `tags`, between `minDist` and `maxDist` of where the agent
// stands (straight line), one of the `nearest` closest free ones (so neighbours do not all take the same bench).
struct ActivityQuery {
    uint32_t kinds = 1u;   // spotKindBit(SpotKind::Sit)
    uint32_t tags = 0;
    uint32_t exclude = 0;  // ...and NONE of these (ADR-0575: a bench pick passes the bus stops' seats over)
    double minDist = 0, maxDist = 600;
    int nearest = 6;
};

// ---- THE CATALOG (activities framework, step A; ~/.claude/plans/activities-framework.md) ----------------------------
//
// WHAT a body can go and do (an ActivityDef: which kinds of SITE it happens at, when, how long, how far it is worth
// walking, who may, and which meters it refills). Data -- assets/scripts/activities.lua, with no C++ copy (#192) -- so
// a new errand for the town's residents is a row, not a new chooser in C++. WHO picks what is the one chooser
// (CitySim::chooseActivity, ADR-0680): the activities that refill what a person wants, weighed by needs.lua `score`.
// (The hand-weighted menus per role and hour it replaced are gone.)
//
// SITE KINDS (strings, so Lua names them): the city's places -- "cafe", "restaurant", "shop", "supermarket", "civic",
// "park", "library", "teaching", "quad", "field" -- its activity spots -- "seat" (Sit), "bed" (Lie), "stand" (Stand),
// "loop" (Jog), "watch" (Watch) -- its activity AREAS -- "pitch", "lawn", "plaza" (a paseo) -- and "street" (a street corner to walk to).

// What the body does once there.
enum class Perform : uint8_t {
    Inside,    // in through the door, out of sight (a cafe, a shop)
    Outside,   // stays out at the site (a park, the quad)
    Spot,      // the spot's own use: sit, lie, stand at it, run its loop (stepSeats)
    Wander,    // a walk to a street corner and a look about
    Roam,      // a GROUP on an area (a pitch, a lawn): a session, its members placed by the activity's formation
};

// How a group's members stand on its area (perform Roam).
enum class Formation : uint8_t {
    Roam,     // each role runs to point after point in its zone (a kickabout); one session to an area
    Circle,   // a ring facing its middle, sized to who is in it (a chat, a picnic); joinable, several to a lawn
    Pair,     // two facing each other `radius` apart, stepping about (a game of catch)
    Spread,   // side by side, a body's width and a bit apart (sunbathers)
};
// How a member's body is held once it is in its place.
enum class Pose : uint8_t { Stand, SitGround, Lie };
// What a body rides on its way (a child skating round the block): nothing, or a board the engine draws
// (engine/board_meshes.h). A ride sets the pace: `pace` times walking speed.
enum class Ride : uint8_t { None, Skateboard, Scooter };
const char* formationName(Formation f);
const char* poseName(Pose p);
const char* rideName(Ride r);
bool rideFromName(const std::string& name, Ride& out);
// Area site kinds: a session on one of the city's areas rather than a spot or a place.
inline bool isAreaSiteKind(const std::string& k) { return k == "pitch" || k == "lawn" || k == "plaza" || k == "beach" || k == "shore" || k == "playground"; }

// A ROLE in a group activity: how many take it, how fast they move, and which part of the area is theirs (-1 the
// whole of it, 0 / 1 its first / second half along its length -- swapped at the session's half time).
struct RoleDef {
    std::string name;
    int n = 1;
    double speedLo = 1.2, speedHi = 1.6;
    int zone = -1;
    Pose pose = Pose::Stand;   // held in its place (formations other than Roam)
    // THE IDLES (ADR-0686, ADR-0687): kit loops the body plays on the spot while it is held in its place standing, one
    // after another, picked by who it is and the turn (a chat's talk, listen, laugh; a name twice, twice as often).
    // activities.lua `idle` = a name or a list of them. Empty: it stands still.
    std::vector<std::string> idles;
};

struct ActivityDef {
    std::string name;
    std::vector<std::string> sites;   // site kinds it happens at (any of)
    uint32_t tags = 0;                // spot tags the site must carry (spot sites only)
    uint32_t exclude = 0;             // ...and spot tags it must not (activities.lua `exclude`, ADR-0575)
    double hourLo = 0, hourHi = 24;   // when it is offered (a band that may wrap midnight)
    double minutesLo = 0, minutesHi = 0;   // how long; 0 = the site kind's own (a coffee, a meal)
    double distLo = 0, distHi = 650;  // straight-line band from where the agent stands (m)
    int nearest = 0;                  // >0: one of the k nearest candidates; 0: every candidate in the band counts
    bool walkersOnly = false;         // not for someone in their car
    bool inShift = false;             // only inside the agent's working window (lunch)
    bool anyHourByName = false;       // its hours bind a free choice only: a stop that asks for it by name takes it
                                      // at any hour (lunch: a night-shift worker's meal break, ADR-0726)
    int bringOwnEighths = 0;          // this many eighths of agents (by their own bits) never go (brought lunch)
    bool fromHome = false;            // the distance band is measured from HOME, not from here (the errand on the
                                      // way home: a shop near home)
    // WHAT IT SENDS THEM AWAY CARRYING (ADR-0733; activities.lua `carries`): loads, 1 a bag or two of shopping. The trip
    // to it is priced carrying it (they go meaning to bring it back), and every trip after it until home (travel.lua
    // `carrying`). 0: nothing.
    double carries = 0;
    Perform perform = Perform::Inside;
    // A GROUP (perform Roam, an area site): its roles; it starts once `minPlayers` are there, and a session that has
    // not filled within `gatherMinutes` is given up (its players go); `swapAt` (0..1 of the run) swaps the zones.
    std::vector<RoleDef> roles;
    int minPlayers = 0;
    double gatherMinutes = 20;
    double swapAt = 0;
    // How the members stand (Roam: zones; Circle, Pair, Spread: places round the session's middle) and the size of it
    // (a ring's least radius, the pair's distance apart, the spread's spacing; 0 the formation's own).
    Formation formation = Formation::Roam;
    double radius = 0;
    // A ring's rim per member (Circle): the ring grows past `radius` to give each this much (0.75 m: shoulder to
    // shoulder; a chat stands wider, ADR-0686).
    double spacing = 0.75;
    // Offered only while a session of this activity is running within `distHi` (watching a game).
    std::string during;
    // ON A BOARD (Glenn, 2026-11-02: "roam around the neighborhood on skateboards"): its trips ridden, at paceLo..paceHi
    // times the rider's walking speed (their own bits pick where in the band)
    Ride ride = Ride::None;
    double paceLo = 1, paceHi = 1;
    // WHAT IT REFILLS (ADR-0680; the meters, needs.lua): a meter's name and how much going does it good (a weight for
    // choosing, 0..1). The one chooser (CitySim::chooseActivity) offers a person the activities that refill what they
    // want, and needs.lua's `score` weighs them by how low those meters are.
    std::vector<std::pair<std::string, double>> refills;
    // WHO: only the roles in `forRoles` (Lua `only_for`) (roles.lua names; empty: anyone), never those in `notForRoles` (a bar: not a
    // child's; the playground: a child's)
    std::vector<std::string> forRoles, notForRoles;
    // Taken before any weighing whenever it has a site for them (an evening shift on a shift night)
    bool first = false;
};

struct ActivityCatalog {
    std::vector<ActivityDef> defs;
    int find(const std::string& name) const;   // -1 when unknown
    // Canonical text: two catalogs that describe identically behave identically (the Lua one against these defaults).
    std::string describe() const;
};

// The minutes a site kind keeps a visitor by default: {lo, hi}.
void siteKindMinutes(const std::string& kind, double& lo, double& hi);
// Is the hour inside [lo, hi) (wrapping midnight when lo > hi)?
inline bool hourIn(double h, double lo, double hi) { return lo <= hi ? (h >= lo && h < hi) : (h >= lo || h < hi); }

}  // namespace citysim

#endif
