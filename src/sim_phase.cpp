#include "sim_phase.h"

#include "log.h"

#include <cstdlib>

namespace engine {
namespace sim_phase {

namespace {
std::atomic<int> g_setting{0};
thread_local bool t_deciding = false;

uint64_t mix(uint64_t x) {   // splitmix64's finaliser
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}
}  // namespace

void setThreads(int n) { g_setting.store(n, std::memory_order_relaxed); }

int threads() {
    static const int env = [] {
        const char* e = std::getenv("RT_SIM_THREADS");
        return e ? std::atoi(e) : 0;
    }();
    if (env > 0) return env;
    const int set = g_setting.load(std::memory_order_relaxed);
    return set > 0 ? set : kDefaultSimThreads;
}

bool deciding() { return t_deciding; }

void guard(const char* what) {
    if (!t_deciding) return;
    LOG_ERROR << "[sim_phase] " << what << " was called inside a decide: shared state is read-only there; "
              << "its change must be a request carried out in apply (ADR-0560)";
    std::abort();
}

uint64_t draw(uint64_t seed, uint32_t phase, uint64_t tick, uint32_t item, uint32_t n) {
    uint64_t h = mix(seed);
    h = mix(h ^ phase);
    h = mix(h ^ tick);
    h = mix(h ^ item);
    return mix(h ^ n);
}

double drawUnit(uint64_t seed, uint32_t phase, uint64_t tick, uint32_t item, uint32_t n) {
    return static_cast<double>(draw(seed, phase, tick, item, n) >> 11) * (1.0 / 9007199254740992.0);
}

namespace detail {
DecidingScope::DecidingScope() : was(t_deciding) { t_deciding = true; }
DecidingScope::~DecidingScope() { t_deciding = was; }
}  // namespace detail

}  // namespace sim_phase
}  // namespace engine
