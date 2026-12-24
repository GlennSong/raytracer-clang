#ifndef RAYTRACER_RENDERER_ROOM_PROBE_POOL_H
#define RAYTRACER_RENDERER_ROOM_PROBE_POOL_H

// THE ROOM PROBES' POOL (ADR-0654; Renderer::setRoomProbes): which of the light probes' slots each room's grid has, and how
// far its light counts. A grid that is in the next set too keeps its slots and its light; one that is not fades over its
// ramp and then gives them up; a new one takes the first run of free slots and counts once all its probes have gathered.
// No graphics API here: a backend writes `writes()` to its slots and `grids()` to its shader. The rules are those of
// VulkanRenderer's placeRoomGrids and recordGi, which has its own copy of them.

#include "renderer.h"
#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

namespace engine {

class RoomProbePool {
public:
    static constexpr int SLOTS = 8192, GRIDS = 128;
    struct Grid {
        Renderer::RoomProbeGrid box;   // (box.first: its first slot in the pool)
        int points = 0;
        int gatherLeft = 0;            // probes still to be gathered before every one of its own has been
        double readyAt = -1.0;         // when they had been (s); -1 not yet
        double leftAt = -1.0;          // when it was let go; -1 held
        float weightLeft = 0.0f;       // its weight then

        float weight(double now) const {
            const double ramp = std::max(1e-3, static_cast<double>(box.ramp));
            if (leftAt >= 0.0) return weightLeft * static_cast<float>(1.0 - std::clamp((now - leftAt) / ramp, 0.0, 1.0));
            if (readyAt < 0.0) return 0.0f;
            return static_cast<float>(std::clamp((now - readyAt) / ramp, 0.0, 1.0));
        }
    };
    struct Write { int first = 0, count = 0; bool probes = true; };   // slots to write; false: as no probe

    // The set the engine wants. The same key again changes nothing.
    void set(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed, const std::vector<Renderer::RoomProbeGrid>& wanted,
             uint64_t key, double now) {
        if (key == key_) return;
        key_ = key;
        std::vector<Grid> kept, leaving;
        std::vector<char> taken(grids_.size(), 0);
        std::vector<const Renderer::RoomProbeGrid*> fresh;
        for (const Renderer::RoomProbeGrid& g : wanted) {
            std::size_t i = 0;
            while (i < grids_.size() && (taken[i] || !same(grids_[i].box, g))) ++i;
            if (i == grids_.size()) {
                fresh.push_back(&g);
                continue;
            }
            Grid held = grids_[i];
            if (held.leftAt >= 0.0) {   // back again: up from where it had faded to
                held.readyAt = now - static_cast<double>(held.weight(now)) * std::max(1e-3, static_cast<double>(held.box.ramp));
                held.leftAt = -1.0;
            }
            held.box.ramp = g.ramp;
            kept.push_back(held);
            taken[i] = 1;
        }
        for (std::size_t i = 0; i < grids_.size(); ++i) {
            if (taken[i]) continue;
            Grid held = grids_[i];
            if (held.leftAt < 0.0) {
                held.weightLeft = held.weight(now);
                held.leftAt = now;
            }
            leaving.push_back(held);
        }
        const auto dropLeaving = [&] {
            for (const Grid& g : leaving) writes_.push_back({g.box.first, g.points, false});
            leaving.clear();
        };
        for (const Renderer::RoomProbeGrid* g : fresh) {
            const int n = g->count[0] * g->count[1] * g->count[2];
            if (static_cast<int>(kept.size() + leaving.size()) >= GRIDS) dropLeaving();
            if (n <= 0 || static_cast<std::size_t>(g->first + n) > positions.size() || static_cast<int>(kept.size()) >= GRIDS) continue;
            int at = freeRun(kept, leaving, n);
            if (at < 0 && !leaving.empty()) {
                dropLeaving();
                at = freeRun(kept, leaving, n);
            }
            if (at < 0) continue;   // (a grid that does not fit is left out whole)
            Grid held;
            held.box = *g;
            held.box.first = at;
            held.points = n;
            for (int k = 0; k < n; ++k) {
                const std::size_t from = static_cast<std::size_t>(g->first + k), to = static_cast<std::size_t>(at + k);
                position_[to] = positions[from];
                placed_[to] = from < placed.size() ? placed[from] : 1;
            }
            writes_.push_back({at, n, true});
            kept.push_back(held);
        }
        grids_ = std::move(kept);
        grids_.insert(grids_.end(), leaving.begin(), leaving.end());
        for (Grid& g : grids_)   // (gathered once the dispatches have gone once round the pool)
            if (g.readyAt < 0.0 && g.leftAt < 0.0) g.gatherLeft = top();
    }
    void clear() {
        grids_.clear();
        writes_.clear();
        key_ = 0;
    }

    // The grids whose light has gone give up their slots. Once a frame, before `writes`.
    void release(double now) {
        for (std::size_t i = grids_.size(); i-- > 0;) {
            if (grids_[i].leftAt < 0.0 || grids_[i].weight(now) > 0.0f) continue;
            writes_.push_back({grids_[i].box.first, grids_[i].points, false});
            grids_.erase(grids_.begin() + static_cast<std::ptrdiff_t>(i));
        }
    }
    // `count` more of the pool's probes were gathered
    void gathered(int count, double now) {
        for (Grid& g : grids_)
            if (g.readyAt < 0.0 && g.leftAt < 0.0 && (g.gatherLeft -= count) <= 0) g.readyAt = now;
    }

    const std::vector<Grid>& grids() const { return grids_; }
    int top() const {   // the slots in use reach to here
        int t = 0;
        for (const Grid& g : grids_) t = std::max(t, g.box.first + g.points);
        return t;
    }
    std::vector<Write> takeWrites() { return std::exchange(writes_, {}); }
    // A slot as the shader has it: its place, and -1 (a probe, not gathered yet) or -2 (no probe)
    void slot(const Write& w, int k, float out[4]) const {
        const std::size_t i = static_cast<std::size_t>(w.first + k);
        out[0] = static_cast<float>(position_[i].x);
        out[1] = static_cast<float>(position_[i].y);
        out[2] = static_cast<float>(position_[i].z);
        out[3] = w.probes && placed_[i] ? -1.0f : -2.0f;
    }

private:
    static bool same(const Renderer::RoomProbeGrid& a, const Renderer::RoomProbeGrid& b) {
        return a.centre[0] == b.centre[0] && a.centre[1] == b.centre[1] && a.u[0] == b.u[0] && a.u[1] == b.u[1] && a.halfU == b.halfU &&
               a.halfV == b.halfV && a.floorY == b.floorY && a.ceilY == b.ceilY && std::equal(a.count, a.count + 3, b.count);
    }
    static int freeRun(const std::vector<Grid>& kept, const std::vector<Grid>& leaving, int n) {
        std::vector<std::pair<int, int>> used;
        for (const std::vector<Grid>* list : {&kept, &leaving})
            for (const Grid& g : *list) used.push_back({g.box.first, g.box.first + g.points});
        std::sort(used.begin(), used.end());
        int at = 0;
        for (const auto& [from, to] : used) {
            if (from - at >= n) return at;
            at = std::max(at, to);
        }
        return SLOTS - at >= n ? at : -1;
    }

    std::vector<Grid> grids_;
    std::vector<Write> writes_;
    std::vector<Vec3> position_ = std::vector<Vec3>(SLOTS);
    std::vector<uint8_t> placed_ = std::vector<uint8_t>(SLOTS, 0);
    uint64_t key_ = 0;
};

}  // namespace engine

#endif
