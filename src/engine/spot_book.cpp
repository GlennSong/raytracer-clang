#include "spot_book.h"
#include "interaction.h"
#include "prefab_batch.h"
#include "prefab_use.h"

#include <algorithm>

namespace engine {

uint32_t SpotBook::slotOf(const SpotKey& key) {
    const std::map<SpotKey, uint32_t>::const_iterator it = slots_.find(key);
    if (it != slots_.end()) return it->second;
    const uint32_t slot = static_cast<uint32_t>(holders_.size());
    slots_.emplace(key, slot);
    keys_.push_back(key);
    holders_.push_back(kFree);
    return slot;
}

int32_t SpotBook::findSlot(const SpotKey& key) const {
    const std::map<SpotKey, uint32_t>::const_iterator it = slots_.find(key);
    return it == slots_.end() ? -1 : static_cast<int32_t>(it->second);
}

bool SpotBook::bookAt(uint32_t slot, int32_t holder) {
    if (slot >= holders_.size()) return false;
    if (holders_[slot] != kFree) return holders_[slot] == holder;
    holders_[slot] = holder;
    ++booked_;
    if (holder == kPlayer) player_.push_back(keys_[slot]);
    ++books_;
    return true;
}

void SpotBook::releaseAt(uint32_t slot, int32_t holder) {
    if (slot >= holders_.size() || holders_[slot] != holder || holder == kFree) return;
    holders_[slot] = kFree;
    --booked_;
    if (holder == kPlayer) player_.erase(std::remove(player_.begin(), player_.end(), keys_[slot]), player_.end());
}

bool SpotBook::book(const SpotKey& key, int32_t holder) { return bookAt(slotOf(key), holder); }

void SpotBook::release(const SpotKey& key, int32_t holder) {
    const int32_t slot = findSlot(key);
    if (slot >= 0) releaseAt(static_cast<uint32_t>(slot), holder);
}

int32_t SpotBook::holderOf(const SpotKey& key) const {
    const int32_t slot = findSlot(key);
    return slot < 0 ? kFree : holders_[static_cast<std::size_t>(slot)];
}

void SpotBook::holdsOf(int32_t holder, std::vector<SpotKey>& out) const {
    for (const std::pair<const SpotKey, uint32_t>& s : slots_)
        if (holders_[s.second] == holder) out.push_back(s.first);
}

int SpotBook::bookFirstFree(const SpotGroup& group, const std::vector<uint32_t>& order, int32_t holder) {
    for (uint32_t s : order) {
        const SpotKey k{group, s};
        if (holderOf(k) == kFree && book(k, holder)) return static_cast<int>(s);
    }
    return -1;
}

void SpotBook::setLayout(const SpotGroup& group, std::vector<Place> places) { layouts_[group] = std::move(places); }

void SpotBook::setSpotCount(const SpotGroup& group, uint32_t count) {
    std::vector<Place> places(count);
    for (uint32_t i = 0; i < count; ++i) places[i].along = static_cast<int16_t>(i);
    layouts_[group] = std::move(places);
}

uint32_t SpotBook::spotCount(const SpotGroup& group) const {
    const std::map<SpotGroup, std::vector<Place>>::const_iterator it = layouts_.find(group);
    return it == layouts_.end() ? 0 : static_cast<uint32_t>(it->second.size());
}

void SpotBook::freeIn(const SpotGroup& group, std::vector<uint32_t>& out) const {
    const std::map<SpotGroup, std::vector<Place>>::const_iterator it = layouts_.find(group);
    if (it == layouts_.end()) return;
    for (uint32_t s = 0; s < it->second.size(); ++s)
        if (it->second[s].row >= 0 && holderOf({group, s}) == kFree) out.push_back(s);
}

bool SpotBook::adjacentFree(const SpotGroup& group, int n, std::vector<uint32_t>& out) const {
    const std::map<SpotGroup, std::vector<Place>>::const_iterator it = layouts_.find(group);
    if (it == layouts_.end() || n <= 0) return false;
    const std::vector<Place>& places = it->second;
    // the spots by row, then along it
    std::vector<uint32_t> order(places.size());
    for (uint32_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
        return places[a].row < places[b].row || (places[a].row == places[b].row && places[a].along < places[b].along);
    });
    std::vector<uint32_t> run;
    for (std::size_t k = 0; k < order.size(); ++k) {
        const uint32_t s = order[k];
        if (places[s].row < 0) continue;
        const bool joins = !run.empty() && places[run.back()].row == places[s].row && places[s].along == places[run.back()].along + 1;
        if (holderOf({group, s}) != kFree) { run.clear(); continue; }
        if (!joins) run.clear();
        run.push_back(s);
        if (static_cast<int>(run.size()) == n) {
            out.insert(out.end(), run.begin(), run.end());
            return true;
        }
    }
    return false;
}

void SpotBook::whoIn(const SpotGroup& group, std::vector<std::pair<uint32_t, int32_t>>& out) const {
    for (std::map<SpotKey, uint32_t>::const_iterator it = slots_.lower_bound({group, 0});
         it != slots_.end() && it->first.group == group; ++it)
        if (holders_[it->second] != kFree) out.emplace_back(it->first.spot, holders_[it->second]);
}

std::shared_ptr<SpotBook> spotBookOf(World& world) {
    std::shared_ptr<SpotBook> found;
    world.each<SpotBooks>([&](Entity, SpotBooks& b) { if (!found) found = b.book; });
    if (found) return found;
    const Entity e = world.create();
    SpotBooks b;
    b.book = std::make_shared<SpotBook>();
    world.add<SpotBooks>(e, b);
    return b.book;
}

SpotBook* findSpotBook(World& world) {
    SpotBook* found = nullptr;
    world.each<SpotBooks>([&](Entity, SpotBooks& b) { if (!found) found = b.book.get(); });
    return found;
}

SpotKey prefabUseSpot(World& world, Entity prefab, uint32_t use) {
    if (const BatchAwake* aw = world.get<BatchAwake>(prefab)) return SpotKey{SpotGroup{aw->holder, aw->copy}, use};
    return SpotKey{SpotGroup{prefab, 0}, use};
}

void spotsOfSeat(World& world, const Seated& seat, std::vector<SpotKey>& out) {
    if (!seat.set.valid() || !world.alive(seat.set)) return;
    if (world.has<PrefabUses>(seat.set)) {
        out.push_back(prefabUseSpot(world, seat.set, seat.piece));
        return;
    }
    if (!world.has<Interactables>(seat.set)) return;
    for (uint32_t k = 0; k < 32; ++k)
        if (seat.spots & (1u << k)) out.push_back(SpotKey{SpotGroup{seat.set, seat.piece}, k});
}

void syncPlayerSpots(World& world, Entity player) {
    SpotBook* book = findSpotBook(world);
    if (book == nullptr) return;
    std::vector<SpotKey> now;
    if (player.valid() && world.alive(player))
        if (const Seated* s = world.get<Seated>(player)) spotsOfSeat(world, *s, now);
    // (only the spots this answers for: a prefab's or a furniture piece's -- a bus's or a train's seat is its ride's)
    const auto mine = [&](const SpotKey& k) {
        return k.group.owner.valid() && (!world.alive(k.group.owner) || world.has<PrefabBatches>(k.group.owner) ||
                                         world.has<PrefabUses>(k.group.owner) || world.has<Interactables>(k.group.owner));
    };
    const std::vector<SpotKey> held = book->playerHolds();
    for (const SpotKey& k : held)
        if (mine(k) && std::find(now.begin(), now.end(), k) == now.end()) book->release(k, SpotBook::kPlayer);
    for (const SpotKey& k : now) book->book(k, SpotBook::kPlayer);
}

}  // namespace engine
