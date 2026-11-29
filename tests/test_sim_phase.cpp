#include "test_framework.h"

#include "../src/sim_phase.h"

#include <atomic>
#include <vector>

using namespace engine;

// THE SIM'S PARALLEL PHASES (ADR-0560): a decide visits every item once, with the guard on inside it and off outside;
// its chunks are the same whatever the cap; its random draws depend only on what they are drawn for.
TEST_CASE(sim_phase_decide_visits_every_item_once_with_the_guard_on) {
    for (const int threads : {1, 3, 8, 24}) {
        sim_phase::setThreads(threads);
        CHECK(sim_phase::threads() == threads);
        std::vector<int> seen(1000, 0);
        std::atomic<int> guarded{0};
        sim_phase::decide(static_cast<int>(seen.size()), [&](int i) {
            ++seen[static_cast<std::size_t>(i)];
            if (sim_phase::deciding()) ++guarded;
        });
        bool once = true;
        for (const int s : seen) once = once && s == 1;
        CHECK(once);
        CHECK(guarded.load() == 1000);
        CHECK(!sim_phase::deciding());
    }
    sim_phase::setThreads(0);
    CHECK(sim_phase::threads() == sim_phase::kDefaultSimThreads);
}

TEST_CASE(sim_phase_draws_depend_only_on_what_they_are_for) {
    CHECK(sim_phase::draw(1, 2, 3, 4, 5) == sim_phase::draw(1, 2, 3, 4, 5));
    CHECK(sim_phase::draw(1, 2, 3, 4, 5) != sim_phase::draw(1, 2, 3, 4, 6));
    CHECK(sim_phase::draw(1, 2, 3, 4, 5) != sim_phase::draw(1, 2, 3, 5, 5));
    CHECK(sim_phase::draw(1, 2, 3, 4, 5) != sim_phase::draw(2, 2, 3, 4, 5));
    // (in parallel the same: each item's draws, made on whatever thread)
    sim_phase::setThreads(8);
    std::vector<uint64_t> d(500);
    sim_phase::decide(500, [&](int i) { d[static_cast<std::size_t>(i)] = sim_phase::draw(7, 1, 99, static_cast<uint32_t>(i), 0); });
    bool same = true;
    for (int i = 0; i < 500; ++i) same = same && d[static_cast<std::size_t>(i)] == sim_phase::draw(7, 1, 99, static_cast<uint32_t>(i), 0);
    CHECK(same);
    const double u = sim_phase::drawUnit(1, 2, 3, 4, 5);
    CHECK(u >= 0.0 && u < 1.0);
    sim_phase::setThreads(0);
}
