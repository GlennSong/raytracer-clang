#ifndef RAYTRACER_SIM_PHASE_H
#define RAYTRACER_SIM_PHASE_H

// THE SIMULATION'S PARALLEL PHASES (ADR-0560; ~/.claude/plans/parallel-sim.md): the one way a pass of the sim over many
// items (people, cars) runs on the shared job pool and still gives the same result, bit for bit, whatever the number of
// threads (ADR-0002).
//
//   DECIDE, in parallel: each item reads the live shared state -- read-only for the decide: writing it is a hard error
//   (the guard below) -- and writes only its own output slot, plus a list of REQUESTS for what it wants changed.
//   APPLY, on one thread, afterwards: the items in a fixed order (the phase states it: agent id, or a key), each one's
//   requests carried out by the owners' existing mutators -- the same functions the serial code calls. Two requests for
//   one thing: the first in the fixed order gets it (lower id wins); the other is refused and decides again next tick.
//
// Nothing is copied: the frozen view is the live state, made read-only by the guard. There is one request list type
// (Requests) and one pool (sharedJobs).
//
// THE THREAD CAP (Glenn: "so it doesn't take over the whole machine"): a decide is split into at most threads()
// contiguous chunks -- the same items go together whatever the count -- run on the shared pool, the caller among them.
// The setting `sim.threads` (default kDefaultSimThreads) or RT_SIM_THREADS for one run; 1 runs every decide inline
// through the same code. Loading and baking keep the whole pool (they do not run through here).

#include "job_system.h"

#include <atomic>
#include <cstdint>
#include <exception>
#include <vector>

namespace engine {
namespace sim_phase {

constexpr int kDefaultSimThreads = 8;

// The cap: RT_SIM_THREADS when set, else what setThreads was given (the `sim.threads` setting), else the default.
// 0 or below is taken as the default.
void setThreads(int n);
int threads();

// THE GUARD: whether the calling thread is inside a decide. Every mutator of shared sim state calls guard(what) first:
// inside a decide it reports `what` and aborts -- a write that would make the run depend on thread timing never
// slips in quietly.
bool deciding();
void guard(const char* what);

// A COUNTER-BASED RANDOM DRAW: the same 64 bits for the same (seed, phase, tick, item, draw number), whatever thread
// asks or in what order. What a decide draws from (a shared generator's order of draws would follow the threads).
uint64_t draw(uint64_t seed, uint32_t phase, uint64_t tick, uint32_t item, uint32_t n);
// ...as a number in [0, 1)
double drawUnit(uint64_t seed, uint32_t phase, uint64_t tick, uint32_t item, uint32_t n);

// A REQUEST: an item's wish to change shared state, carried out in apply by the state's owner. `kind` and `key` are the
// phase's own (e.g. kind "hold space", key the space's id); `payload` what more it needs.
struct Request {
    uint32_t kind = 0;
    uint64_t key = 0;
    uint64_t payload = 0;
};
using Requests = std::vector<Request>;

namespace detail {
struct DecidingScope {
    DecidingScope();
    ~DecidingScope();
    bool was;
};
}  // namespace detail

// DECIDE: f(i) for every i in [0, n), each exactly once, on at most threads() threads, with the guard on. Returns when
// all are done. f must write only item i's own slot (and its Requests).
template <class F>
void decide(int n, F&& f) {
    if (n <= 0) return;
    const int t = std::min(threads(), n);
    if (t <= 1) {
        detail::DecidingScope scope;
        for (int i = 0; i < n; ++i) f(i);
        return;
    }
    JobSystem& jobs = sharedJobs();
    std::atomic<int> done{0};
    std::vector<std::exception_ptr> failed(static_cast<std::size_t>(t));
    const auto chunk = [&f, &failed, n, t](int c) {
        detail::DecidingScope scope;
        try {
            const int from = static_cast<int>(static_cast<int64_t>(n) * c / t);
            const int to = static_cast<int>(static_cast<int64_t>(n) * (c + 1) / t);
            for (int i = from; i < to; ++i) f(i);
        } catch (...) {
            failed[static_cast<std::size_t>(c)] = std::current_exception();
        }
    };
    for (int c = 1; c < t; ++c) jobs.run([&chunk, c] { chunk(c); }, &done);
    chunk(0);
    jobs.wait(&done);
    for (const std::exception_ptr& e : failed)
        if (e) std::rethrow_exception(e);
}

}  // namespace sim_phase
}  // namespace engine

#endif
