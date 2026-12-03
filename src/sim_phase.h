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
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace engine {
namespace sim_phase {

constexpr int kDefaultSimThreads = 4;   // (Glenn, 2026-11-29: 4 measures within noise of 8 and 24 on Saltwood, and leaves the machine)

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
// ONE DECIDE'S CHUNKS, claimed one at a time by whoever comes: the caller and the pool's workers. Shared, so a worker
// that starts late, every chunk already claimed, finds nothing to do and touches nothing of the caller's.
struct DecideRun {
    std::atomic<int> next{0};       // the next chunk to claim
    std::atomic<int> finished{0};   // chunks done
    int n = 0, t = 0;
    std::function<void(int)> item;  // f(i): called only for a claimed chunk, so only while the caller waits
    std::vector<std::exception_ptr> failed;
    void work() {
        for (int c = next.fetch_add(1); c < t; c = next.fetch_add(1)) {
            {
                DecidingScope scope;
                try {
                    const int from = static_cast<int>(static_cast<int64_t>(n) * c / t);
                    const int to = static_cast<int>(static_cast<int64_t>(n) * (c + 1) / t);
                    for (int i = from; i < to; ++i) item(i);
                } catch (...) {
                    failed[static_cast<std::size_t>(c)] = std::current_exception();
                }
            }
            finished.fetch_add(1, std::memory_order_release);
        }
    }
};
}  // namespace detail

// DECIDE: f(i) for every i in [0, n), each exactly once, on at most threads() threads, with the guard on. Returns when
// all are done. f must write only item i's own slot (and its Requests).
//
// The caller claims chunks too, and while it waits it runs nothing else: never the pool's other work (a grass tile, a
// terrain node), which JobSystem::wait would help with, and which would hold up the step. With every worker busy the
// caller runs all the chunks itself.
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
    const std::shared_ptr<detail::DecideRun> run = std::make_shared<detail::DecideRun>();
    run->n = n;
    run->t = t;
    run->item = [&f](int i) { f(i); };
    run->failed.resize(static_cast<std::size_t>(t));
    for (int c = 1; c < t; ++c) jobs.run([run] { run->work(); });
    run->work();
    while (run->finished.load(std::memory_order_acquire) < t) std::this_thread::yield();   // (chunks in flight)
    for (const std::exception_ptr& e : run->failed)
        if (e) std::rethrow_exception(e);
}

}  // namespace sim_phase
}  // namespace engine

#endif
