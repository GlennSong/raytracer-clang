#ifndef RAYTRACER_ENGINE_SPOT_BOOK_H
#define RAYTRACER_ENGINE_SPOT_BOOK_H

// THE SPOT BOOK (ADR-0576): the one record of WHO IS USING WHICH SPOT a body takes -- a seat, a place to lie, a place
// to stand and use something (a counter, a machine) -- for the city's people and the player alike. Taking a spot is
// booking it; a spot booked by someone is not offered to anyone else.
//
// Words:
//   group   what the spots belong to, and are numbered within: a prefab copy drawn in a batch (its holder and copy
//           number), a stamped prefab (the entity), a set of furniture (an Interactables entity and the piece), or the
//           city's own list (no owner: a fountain's rim, a jogging loop's start).
//   spot    its number in the group: the model's marker order (seat_1, seat_2 ...), a piece's spot index.
//   holder  who has it: a city agent's index (>= 0), kPlayer, or the people inside a place (insideOf: counted, not
//           named -- an interior's occupants).
//   layout  a group's spots in rows (a bench is one row; a bus has many), for finding a party seats side by side.
//
// Only occupancy is here. What an object is doing (a door open, a lamp on, a rocking chair rocking) is its own state
// (prefab_use.h); a seat that moves under whoever sits there is moved by whoever books it.
//
// Keys come from where the spots were made (the load, the city's build), never from a search by position. The book is
// ordered by key, so reading it is the same on every run; it is written only outside the sim's parallel phases.

#include "../handle.h"
#include "../rt_math.h"
#include "world.h"

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace engine {

struct SpotGroup {
    Entity owner;          // the batch holder, the stamped prefab, the furniture set; invalid: the city's own list
    uint32_t part = 0;     // the copy in a batch, the piece of a furniture set; 0 otherwise
    bool operator==(const SpotGroup& o) const { return owner == o.owner && part == o.part; }
    bool operator<(const SpotGroup& o) const { return owner < o.owner || (owner == o.owner && part < o.part); }
};

struct SpotKey {
    SpotGroup group;
    uint32_t spot = 0;
    bool operator==(const SpotKey& o) const { return group == o.group && spot == o.spot; }
    bool operator<(const SpotKey& o) const { return group < o.group || (group == o.group && spot < o.spot); }
};

// A spot's row in its group and its place along the row; row -1: a number that is no body's spot (a prefab's door).
struct SpotPlace { int16_t row = 0, along = 0; };

class SpotBook {
public:
    static constexpr int32_t kFree = -1;
    static constexpr int32_t kPlayer = -2;
    // THE PEOPLE INSIDE A PLACE (ADR-0578): the city knows how many are in, not which of them sits where, so a
    // building's seats and beds are booked by the place's people as one holder
    static int32_t insideOf(uint32_t place) { return -16 - static_cast<int32_t>(place); }

    // Take `key` for `holder`. True if it is theirs now (also when it already was); false if someone else has it.
    bool book(const SpotKey& key, int32_t holder);
    // Give it back, if `holder` has it.
    void release(const SpotKey& key, int32_t holder);
    // Who has it (kFree: nobody).
    int32_t holderOf(const SpotKey& key) const;
    bool takenByOther(const SpotKey& key, int32_t me) const {
        const int32_t h = holderOf(key);
        return h != kFree && h != me;
    }
    // Everything `holder` has, in key order.
    void holdsOf(int32_t holder, std::vector<SpotKey>& out) const;
    // The player's, kept apart so it is cheap to ask every frame.
    const std::vector<SpotKey>& playerHolds() const { return player_; }

    // A GROUP'S LAYOUT: for each spot (by number) its row and its place along the row; a number that is no body's spot
    // (a prefab's use that is a door) has row -1. `setSpotCount`: one row, the spots in number order.
    using Place = SpotPlace;
    void setLayout(const SpotGroup& group, std::vector<Place> places);
    bool hasLayout(const SpotGroup& group) const { return layouts_.count(group) > 0; }
    // The first free spot of the group in `order` (spot numbers), booked for `holder`; -1 when all are taken.
    int bookFirstFree(const SpotGroup& group, const std::vector<uint32_t>& order, int32_t holder);
    void setSpotCount(const SpotGroup& group, uint32_t count);
    uint32_t spotCount(const SpotGroup& group) const;
    // The group's free spots, by number.
    void freeIn(const SpotGroup& group, std::vector<uint32_t>& out) const;
    // `n` free spots next to each other in one row (a party sitting together), by number; false when there are none.
    bool adjacentFree(const SpotGroup& group, int n, std::vector<uint32_t>& out) const;
    // Who is in the group: (spot, holder), by spot.
    void whoIn(const SpotGroup& group, std::vector<std::pair<uint32_t, int32_t>>& out) const;

    // A SPOT'S SLOT: its place in the book, given once (the first time it is named) and kept, so whoever asks about the
    // same spot over and over -- the city's activity counts -- reads one number, not a search. The `At` calls are the
    // keyed ones by slot.
    uint32_t slotOf(const SpotKey& key);
    int32_t holderAt(uint32_t slot) const { return slot < holders_.size() ? holders_[slot] : kFree; }
    bool bookAt(uint32_t slot, int32_t holder);
    void releaseAt(uint32_t slot, int32_t holder);

    std::size_t booked() const { return booked_; }
    std::size_t spots() const { return holders_.size(); }
    std::size_t groups() const { return layouts_.size(); }
    uint64_t books() const { return books_; }   // how many times a spot has been taken (a measure)

private:
    int32_t findSlot(const SpotKey& key) const;
    std::map<SpotKey, uint32_t> slots_;   // every spot named, in key order
    std::vector<SpotKey> keys_;           // ...and back, by slot
    std::vector<int32_t> holders_;        // who has each, by slot
    std::size_t booked_ = 0;
    std::vector<SpotKey> player_;
    std::map<SpotGroup, std::vector<Place>> layouts_;
    uint64_t books_ = 0;
};

// The world's book (one per world), made on first ask.
struct SpotBooks { std::shared_ptr<SpotBook> book; };
std::shared_ptr<SpotBook> spotBookOf(World& world);
// The world's book if there is one (null otherwise): for a system that only reads or books when the level has one.
SpotBook* findSpotBook(World& world);

// THE PLAYER'S SPOTS from what they are on (interaction.h Seated): a prefab's seat -- its copy in a batch, or the
// stamped prefab -- or the spots of a furniture piece's verb. Each frame the book is made to say exactly that: what
// they got up from, were teleported or thrown off is let go however it happened. Outside the sim's phases.
struct Seated;
void spotsOfSeat(World& world, const Seated& seat, std::vector<SpotKey>& out);
void syncPlayerSpots(World& world, Entity player);
// A prefab's use as a spot: a copy drawn in a batch (or awake from one: BatchAwake) is its holder and copy number,
// a stamped prefab its entity.
SpotKey prefabUseSpot(World& world, Entity prefab, uint32_t use);
SpotGroup prefabGroup(World& world, Entity prefab);

// A PLACE TO STAND AND USE SOMETHING (ADR-0579): a model's marker with role "use" -- in front of a vending machine,
// an ATM, a fridge, a cabinet -- is a spot of its copy's group too, numbered after the uses: kUseSpot + its place
// among the model's use markers, in the model's order. Whoever stands on one has it: one of a building's people
// put there, or the player (on foot, within kUseReach of it). (A marker with role "stand" is a place to pass or wait
// -- a door's either side, a turnstile's, a playground's -- and is nobody's to hold.)
constexpr uint32_t kUseSpot = 0x10000;
constexpr Real kUseReach = 0.45;
struct ProcModel;
// The model's use markers' names, in its order.
void useMarkersOf(const ProcModel& model, std::vector<std::string>& names);
// Whether anyone but `me` stands at one of a stamped prefab's (or awake copy's) use spots within `reach` of `point`
// (a use's marker): the machine is in use.
bool machineInUseNear(World& world, const SpotBook& book, Entity prefab, const Vec3& point, Real reach, int32_t me);
// ...the same for copy `copy` of batch holder `holder`, asleep.
bool machineInUseNear(World& world, const SpotBook& book, Entity holder, uint32_t copy, const Vec3& point, Real reach, int32_t me);

}  // namespace engine

#endif
