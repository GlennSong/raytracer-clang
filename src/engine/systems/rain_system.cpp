#include "rain_system.h"

#include "physics_system.h"
#include "../audio/sfx.h"
#include "../asset_manager.h"
#include "../components.h"
#include "../mesh_builder.h"
#include "../particles.h"
#include "../world.h"
#include "../../proc_rng.h"
#include "../../log.h"

#include <chrono>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace engine {

namespace {
constexpr double kAhead = 3.0;          // m: the near drops' box sits this far ahead of the camera (the view is ahead)
const Vec3 kBoxHalf(7.0, 4.0, 7.0);     // m: where they start, round that point...
constexpr double kBoxAbove = 5.0;       // ...this far over the camera: 1-9 m up
// THE SHEETS: the far rain's cylinders round the camera (radius, m), from kSheetBelow under it to kSheetAbove over it
constexpr double kSheetRadius[RainSystem::kSheets] = {5.0, 11.0, 24.0};
constexpr double kSheetBelow = 12.0, kSheetAbove = 28.0;
constexpr int kSheetSegments = 48;
constexpr double kRayAbove = 30.0;      // m: a splash's ray starts this far over the camera and looks 70 m down
constexpr double kRayDown = 70.0;
}  // namespace

double RainSystem::dropsAloft(double mmH) {
    return mmH <= 0.0 ? 0.0 : std::min(1600.0, 700.0 * std::sqrt(mmH / 10.0));
}

double RainSystem::splashesPerSecond(double mmH) {
    return mmH <= 0.0 ? 0.0 : std::min(560.0, 250.0 * std::sqrt(mmH / 10.0));
}

void RainSystem::onStart(FrameContext& ctx) {
    emitter_ = ctx.world.create();
    ctx.world.add<Transform>(emitter_, Transform{});
    ParticleEmitter em;
    em.effect = "rain";
    em.halfExtent = kBoxHalf;
    ctx.world.add<ParticleEmitter>(emitter_, std::move(em));
    makeSheets(ctx);
    ready_ = ctx.audio.ready();
    if (!ready_) return;
    const uint32_t rate = ctx.audio.sampleRate();
    auto make = [&](Bed b, sfx::RainSurface s, double heavy, uint32_t seed) {
        const std::vector<float> pcm = sfx::rain(s, heavy, rate, seed);
        clip_[b] = ctx.audio.createClip(pcm.data(), pcm.size(), 1, rate);
    };
    make(StreetLight, sfx::RainSurface::Open, 0.15, 3);
    make(StreetStorm, sfx::RainSurface::Open, 1.0, 5);
    make(Roof, sfx::RainSurface::Roof, 0.6, 7);
    make(Drips, sfx::RainSurface::Drips, 0.0, 11);
}

void RainSystem::makeSheets(FrameContext& ctx) {
    // a unit cylinder, open, the sides only: radius 1, from y 0 to 1. Its normals lean up and in (toward the camera
    // at its middle), as the particles' sprites lean up: lit from above, a streak reads the same seen any way
    RenderMesh m;
    for (int i = 0; i <= kSheetSegments; ++i) {
        const double a = TAU * i / kSheetSegments;
        const Vec3 radial(std::cos(a), 0.0, std::sin(a));
        const Vec3 n = normalize(Vec3(0.0, 0.85, 0.0) - radial * 0.5);
        for (int k = 0; k < 2; ++k) {
            Vertex v(Vec3(radial.x, k, radial.z), n, Vec3(-radial.z, 0.0, radial.x), static_cast<float>(i) / kSheetSegments,
                     static_cast<float>(k));
            v.color = Vec3(1, 1, 1);
            m.vertices.push_back(v);
        }
    }
    for (int i = 0; i < kSheetSegments; ++i) {
        const uint32_t a = static_cast<uint32_t>(2 * i);
        const double mid = TAU * (i + 0.5) / kSheetSegments;
        MeshBuilder::quadFacing(m, a, a + 2, a + 3, a + 1, Vec3(-std::cos(mid), 0.0, -std::sin(mid)));   // (faces in)
    }
    sheetMesh_ = ctx.assets.acquireMesh(m, "rain:sheet");
    haveSheetMesh_ = true;
    for (int s = 0; s < kSheets; ++s) {
        InstanceGroup g;
        g.mesh = sheetMesh_;
        g.material.albedo = Vec3(0.72, 0.76, 0.82);
        g.material.emission = Vec3(0.04, 0.045, 0.05);
        g.material.metallic = 0.0f;
        g.material.roughness = 1.0f;
        g.material.opacity = 0.98f;   // (the transparent pass; the streaks' own opacity is the shader's)
        g.material.flags |= RenderMaterial::FLAG_ALPHA_FROM_MAP | RenderMaterial::FLAG_TWO_SIDED;
        g.material.setSurface(RenderMaterial::Surface::RainSheet);
        g.drawClass = DrawClass::Effect;
        g.drawDistance = 400.0;
        sheets_[static_cast<std::size_t>(s)] = ctx.world.create();
        ctx.world.add<InstanceGroup>(sheets_[static_cast<std::size_t>(s)], std::move(g));
    }
}

void RainSystem::onStop(FrameContext& ctx) {
    if (emitter_.valid() && ctx.world.alive(emitter_)) ctx.world.destroy(emitter_);
    emitter_ = Entity{};
    for (Entity& e : sheets_) {
        if (e.valid() && ctx.world.alive(e)) ctx.world.destroy(e);
        e = Entity{};
    }
    if (haveSheetMesh_) ctx.assets.releaseMesh(sheetMesh_);
    haveSheetMesh_ = false;
    for (int b = 0; b < BedCount; ++b) {
        if (voice_[b].valid()) ctx.audio.stop(voice_[b]);
        voice_[b] = AudioVoiceHandle{};
        gain_[b] = 0.0;
    }
    splashDue_ = 0.0;
}

void RainSystem::update(FrameContext& ctx) {
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    const double dt = std::clamp(ctx.frameDelta, 0.0, 0.1);
    const bool under = ctx.view.lighting.underwater.active;
    const double rain = under ? 0.0 : std::max(0.0f, ctx.renderer.rainAtCamera);
    // RT_RAIN_DROPS=0: no drops, no sheets and no splashes (the sound stays) -- the A/B for what they cost
    static const bool shown = !(std::getenv("RT_RAIN_DROPS") && std::strcmp(std::getenv("RT_RAIN_DROPS"), "0") == 0);
    const double seen = shown ? rain : 0.0;
    const auto& cam = ctx.view.camera;

    // THE DROPS: the emitter over the camera, a little ahead, upwind by half their fall so they cross the view
    ParticleEmitter* em = emitter_.valid() ? ctx.world.get<ParticleEmitter>(emitter_) : nullptr;
    Transform* et = emitter_.valid() ? ctx.world.get<Transform>(emitter_) : nullptr;
    const ParticleBook& book = ParticleBook::global();
    const int fx = book.find("rain");
    const double life = fx >= 0 ? 0.5 * (book.at(fx).lifeMin + book.at(fx).lifeMax) : 0.0;
    // the wind carries them: half the wind's speed at the street (a drop is heavy), at most 6 m/s across
    const double ws = std::min(6.0, 0.5 * static_cast<double>(ctx.renderer.windSpeed));
    const Vec3 drift(ctx.renderer.windDir[0] * ws, 0.0, ctx.renderer.windDir[1] * ws);
    if (em && et) {
        Vec3 fwd = cam.target - cam.position;
        fwd.y = 0.0;
        fwd = fwd.lengthSquared() > 1e-9 ? normalize(fwd) : Vec3(0, 0, -1);
        et->position = cam.position + fwd * kAhead + Vec3(0.0, kBoxAbove, 0.0) - drift * (0.5 * life);
        em->velocity = Vec3(drift.x, -kDropFall, drift.z);
        em->rate = life > 0.0 ? dropsAloft(seen) / life : 0.0;
    }

    // THE SHEETS: centred on the camera, drawn while it rains (the shader draws the streaks, rain.glsl)
    for (int s = 0; s < kSheets; ++s) {
        InstanceGroup* g = sheets_[static_cast<std::size_t>(s)].valid()
                               ? ctx.world.get<InstanceGroup>(sheets_[static_cast<std::size_t>(s)]) : nullptr;
        if (!g) continue;
        g->transforms.clear();
        const double r = kSheetRadius[s];
        g->boundsCenter = cam.position;
        g->boundsRadius = r + kSheetAbove + kSheetBelow;
        if (seen <= 0.0) continue;
        Mat4 t;
        t.m[0][0] = r;
        t.m[1][1] = kSheetAbove + kSheetBelow;
        t.m[2][2] = r;
        t.m[0][3] = cam.position.x;
        t.m[1][3] = cam.position.y - kSheetBelow;
        t.m[2][3] = cam.position.z;
        g->transforms.push_back(t);
    }

    // THE SPLASHES: points round the camera, each where a ray down from above first meets something
    if (physics_ && seen > 0.0) {
        PhysicsWorld& pw = physics_->physicsWorld();
        const Sea* sea = nullptr;
        ctx.world.each<Sea>([&](Entity, Sea& s) { if (!sea) sea = &s; });
        ProcRng& rng = rng_;
        ProcUniform<double> u01(0.0, 1.0);
        splashDue_ += splashesPerSecond(seen) * dt;
        const std::chrono::steady_clock::time_point r0 = std::chrono::steady_clock::now();
        int budget = 16;   // (a long frame doesn't cast a hundred rays: the splashes owed past this are dropped)
        while (splashDue_ >= 1.0) {
            splashDue_ -= 1.0;
            if (budget-- <= 0) { splashDue_ = 0.0; break; }
            const double r = kSplashRing * std::sqrt(u01(rng)), a = TAU * u01(rng);
            const Vec3 from(cam.position.x + r * std::cos(a), cam.position.y + kRayAbove, cam.position.z + r * std::sin(a));
            Vec3 hit;
            ++stats_.rays;
            if (!pw.castRay(from, Vec3(0.0, -kRayDown, 0.0), hit)) continue;
            if (sea && hit.y < sea->level && sea->surf(hit.x, hit.z)) hit.y = sea->level;   // on the water, not its bed
            ParticleRequest q;
            q.effect = "rain_splash";
            q.at = hit + Vec3(0.0, 0.02, 0.0);
            q.dir = Vec3(0, 1, 0);
            q.scale = 0.7 + 0.6 * u01(rng);
            requestParticles(ctx.world, q);
        }
        stats_.rayMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count();
    } else {
        splashDue_ = 0.0;
    }
    sound(ctx, rain, dt);
    // RT_DUMP_STATS: what the rain costs the CPU, every 600 frames -- the splashes' rays (a few a frame, never one a
    // drop) and the whole update
    static const bool dump = std::getenv("RT_DUMP_STATS") != nullptr;
    if (dump) {
        stats_.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (++stats_.frames >= 600) {
            const double n = stats_.frames;
            LOG_INFO << "[stats] rain at " << rain << " mm/h: " << dropsAloft(seen) << " drops aloft, " << stats_.rays / n
                     << " splash rays a frame costing " << stats_.rayMs / n << " ms, the rain system " << stats_.ms / n
                     << " ms a frame";
            stats_ = Stats{};
        }
    }
}

void RainSystem::sound(FrameContext& ctx, double rain, double dt) {
    if (!ready_) return;
    // where the listener is: in the open, under cover (the rain map's answer at the player's head), or in a building
    // or a car (an enclosure: the roof over it is all that is heard, muffled by it)
    bool covered = false;
    ctx.world.each<Wetness, ControlledBy>([&](Entity, Wetness& w, ControlledBy&) { covered = covered || w.covered; });
    const bool enclosed = ctx.audio.listenerEnclosure() != 0;
    // how loud: as the rain's square root (a drizzle is heard, a downpour is not four times a storm), and which street
    // bed: a drizzle's sparse ticks to a storm's roar over 1..20 mm/h
    const double level = std::min(1.25, std::sqrt(rain / 10.0));
    const double heavy = rain > 0.0 ? std::clamp(std::log(std::max(rain, 1.0)) / std::log(20.0), 0.0, 1.0) : 0.0;
    const double open = enclosed ? 0.0 : covered ? 0.4 : 1.0;
    const double roof = enclosed ? 0.35 : covered ? 0.8 : 0.0;
    // drips: the ground still wet and the rain all but stopped
    const double wet = std::clamp(static_cast<double>(ctx.renderer.wetAtCamera), 0.0, 1.0);
    const double drips = enclosed ? 0.0 : wet * (1.0 - std::clamp(rain / 1.5, 0.0, 1.0));
    const double target[BedCount] = {0.5 * level * open * (1.0 - heavy), 0.5 * level * open * heavy, 0.55 * level * roof,
                                     0.35 * drips};
    const double ease = 1.0 - std::exp(-dt / 0.6);
    for (int b = 0; b < BedCount; ++b) {
        gain_[b] += (target[b] - gain_[b]) * ease;
        if (gain_[b] > 0.01 && !voice_[b].valid() && clip_[b].valid()) {
            AudioPlayParams pp;
            pp.loop = true;
            pp.volume = 0.0f;
            pp.bus = AudioBus::Ambient;
            voice_[b] = ctx.audio.play(clip_[b], pp);
        }
        if (voice_[b].valid()) {
            ctx.audio.setVoiceVolume(voice_[b], static_cast<float>(gain_[b]));
            if (gain_[b] < 0.005) {
                ctx.audio.stop(voice_[b]);
                voice_[b] = AudioVoiceHandle{};
            }
        }
    }
}

}  // namespace engine
