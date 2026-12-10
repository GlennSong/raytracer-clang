#include "sea_spray_system.h"

#include "../components.h"
#include "../particles.h"
#include "../procgen/sea_state.h"
#include "../world.h"
#include "../../rt_math.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace engine {

void SeaSpraySystem::update(FrameContext& ctx) {
    bursts_ = 0;
    // RT_SEA_SPRAY=0: none (the A/B: a sea seen without it)
    static const bool off = std::getenv("RT_SEA_SPRAY") && std::strcmp(std::getenv("RT_SEA_SPRAY"), "0") == 0;
    if (off || ctx.view.lighting.underwater.active) return;
    const double wind = ctx.renderer.windSpeed;
    const double gale = std::clamp((wind - kWindFrom) / (kWindFull - kWindFrom), 0.0, 1.0);
    if (gale <= 0.0) return;
    const Sea* sea = nullptr;
    ctx.world.each<Sea>([&](Entity, Sea& s) { if (!sea) sea = &s; });
    const SeaSurface* surface = nullptr;
    ctx.world.each<SeaSurface>([&](Entity, SeaSurface& s) { if (!surface) surface = &s; });
    if (!sea || !surface) return;
    const auto& cam = ctx.view.camera;
    Vec3 fwd = cam.target - cam.position;
    fwd.y = 0.0;
    fwd = fwd.lengthSquared() > 1e-9 ? normalize(fwd) : Vec3(0, 0, -1);
    const Vec3 centre = cam.position + fwd * kAhead;
    const float dx = ctx.renderer.windDir[0], dz = ctx.renderer.windDir[1];
    const Vec3 downwind = Vec3(dx, 0.0, dz).lengthSquared() > 1e-9 ? normalize(Vec3(dx, 0.0, dz)) : Vec3(1, 0, 0);
    ProcUniform<double> u01(0.0, 1.0);
    for (int k = 0; k < kSamplesPerFrame && bursts_ < kMaxBurstsPerFrame; ++k) {
        const double r = kRange * std::sqrt(u01(rng_)), a = TAU * u01(rng_);
        const double x = centre.x + r * std::cos(a), z = centre.z + r * std::sin(a);
        if (!sea->contains(x, z)) continue;
        const float cap = seaWhitecapAt(*surface, x, z, ctx.renderer.windClock, dx, dz, static_cast<float>(wind));
        if (cap < kBreaking) continue;
        // the harder it breaks and the stronger the wind, the likelier this crest is torn
        if (u01(rng_) > (cap - kBreaking) / (1.0f - kBreaking) * gale) continue;
        ParticleRequest q;
        q.effect = "sea_spray";
        q.at = Vec3(x, sea->level + seaSurfaceWaveAt(*surface, x, z).height + 0.2, z);
        q.dir = downwind;
        q.scale = 0.6 + 0.8 * gale;
        requestParticles(ctx.world, q);
        ++bursts_;
    }
}

}  // namespace engine
