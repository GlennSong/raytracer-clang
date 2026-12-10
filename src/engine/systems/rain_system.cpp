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
#include "../sky/wetness.h"
#include "../../renderer/cascade_fit.h"   // rainSkyRay: the sky over here, the rain map's top (#377)
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/wetness_lua.h"   // wetness.lua `rain`: the drops by how hard it rains
#endif

#include <chrono>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace engine {

namespace {
constexpr double kAhead = 3.0;          // m: the near drops' box sits this far ahead of the camera (the view is ahead)
const Vec3 kBoxHalf(7.0, 4.0, 7.0);     // m: where they start, round that point (the height: by their fall, update)
// THE SHEETS: the far rain's cylinders round the camera (radius, m), from kSheetBelow under it to kSheetAbove over it
// (four, staggered: one ring's ground line is a hem; each streak ending at its own height above the ground under it
//  (rain.glsl) reads as rain falling through the air, ADR-0633. Six fainter rings cost more and read thinner.)
constexpr double kSheetRadius[RainSystem::kSheets] = {4.0, 7.0, 12.0, 22.0};
constexpr double kSheetBelow = 12.0, kSheetAbove = 28.0;
constexpr int kSheetSegments = 48;
constexpr double kRayBelow = 40.0;      // m: a splash's ray reaches this far under the camera (from the rain map's top)
}  // namespace

const RainLook& RainSystem::look() {
#ifdef RT_ENABLE_SCRIPTING
    return wetBook().rain;
#else
    static const RainLook none;   // (no wetness.lua: rainDropsAt's defaults)
    return none;
#endif
}

double RainSystem::splashesPerSecond(double mmH) { return splashesPerSecondAt(look(), mmH); }

void RainSystem::onStart(FrameContext& ctx) {
    // THE PARTS, priced one by one (ADR-0633): `rainparts <sheets|ends|marks|veil> on|off`, or RT_RAIN_<PART>=0 at start
    auto on = [](const char* name) { const char* e = std::getenv(name); return !(e && std::strcmp(e, "0") == 0); };
    sheetsOn_ = on("RT_RAIN_SHEETS");
    endsOn_ = on("RT_RAIN_ENDS");
    marksOn_ = on("RT_RAIN_MARKS");
    veilOn_ = on("RT_RAIN_VEIL");
    if (ctx.commands != nullptr)
        partsCmd_ = ctx.commands->bind("rainparts", "RainSystem", [this](const ControlCommand& cmd) -> std::string {
            if (cmd.args.size() == 2 && (cmd.args[1] == "on" || cmd.args[1] == "off")) {
                const bool v = cmd.args[1] == "on";
                bool* part = cmd.args[0] == "sheets" ? &sheetsOn_ : cmd.args[0] == "ends" ? &endsOn_
                           : cmd.args[0] == "marks" ? &marksOn_ : cmd.args[0] == "veil" ? &veilOn_ : nullptr;
                if (part) { *part = v; return "ok " + cmd.args[0] + " " + cmd.args[1]; }
            }
            return std::string("err usage: rainparts sheets|ends|marks|veil on|off (now sheets ") + (sheetsOn_ ? "on" : "off") +
                   ", ends " + (endsOn_ ? "on" : "off") + ", marks " + (marksOn_ ? "on" : "off") + ", veil " +
                   (veilOn_ ? "on" : "off") + ")";
        });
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
        g.material.albedo = Vec3(0.72, 0.76, 0.82);   // (no glow of its own: lit as a drop is, rain.glsl rainLight, ADR-0668)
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
    // IN A BUILDING, A TRAIN, A CAR (#377 review 5): no drops, sheets or splashes in there -- the moving bodies are not
    // in the rain map, so nothing else hid them -- eased over a quarter second so a door is not a cut. Riding, by the
    // camera's own eye in the cabin's box (the sound's cabin): looking on from outside (third person) the rain still
    // falls (the shots: riding hid it all round); else the listener's building, as the sound
    Vec3 cabinCentre, cabinHalf;
    Quat cabinRot;
    const bool cabin = ctx.audio.ready() && ctx.audio.listenerCabin(cabinCentre, cabinRot, cabinHalf);
    const bool enclosed = rainHiddenAt(ctx.view.camera.position, cabin, cabinCentre, cabinRot, cabinHalf,
                                     ctx.audio.listenerEnclosure() != 0);
    outside_ += ((enclosed ? 0.0 : 1.0) - outside_) * (1.0 - std::exp(-dt / 0.25));
    if (outside_ < 0.01) outside_ = 0.0;
    const double seen = shown && outside_ > 0.0 ? rain : 0.0;
    const auto& cam = ctx.view.camera;

    // THE DROPS: the emitter over the camera, a little ahead, upwind by half their fall so they cross the view
    ParticleEmitter* em = emitter_.valid() ? ctx.world.get<ParticleEmitter>(emitter_) : nullptr;
    Transform* et = emitter_.valid() ? ctx.world.get<Transform>(emitter_) : nullptr;
    const ParticleBook& book = ParticleBook::global();
    const int fx = book.find("rain");
    const double life = fx >= 0 ? 0.5 * (book.at(fx).lifeMin + book.at(fx).lifeMax) : 0.0;
    // HOW THIS RAIN LOOKS (wetness.lua `rain`, read once here for the near drops and the far sheets alike): a drizzle's
    // drops small, slow and faint, a downpour's big, fast and bright
    const RainLook& lk = look();
    const RainDrops drops = rainDropsAt(lk, static_cast<float>(seen));
    // the wind carries a falling drop at its share of the wind's speed, up to the most
    const double ws = std::min(static_cast<double>(lk.carryMaxMs), lk.carry * static_cast<double>(ctx.renderer.windSpeed));
    const Vec3 drift(ctx.renderer.windDir[0] * ws, 0.0, ctx.renderer.windDir[1] * ws);
    aloft_ = seen > 0.0 ? drops.aloft : 0.0;
    if (em && et) {
        Vec3 fwd = cam.target - cam.position;
        fwd.y = 0.0;
        fwd = fwd.lengthSquared() > 1e-9 ? normalize(fwd) : Vec3(0, 0, -1);
        // where they start: from 1 m over the camera up half their fall, so the air from below the camera's feet to
        // over its head is full of them whatever their speed (a drizzle's fall in a drop's life is a third of a storm's)
        const double fall = drops.fallMs * life;
        em->halfExtent = Vec3(kBoxHalf.x, 0.25 * fall, kBoxHalf.z);
        et->position = cam.position + fwd * kAhead + Vec3(0.0, 1.0 + 0.25 * fall, 0.0) - drift * (0.5 * life);
        em->velocity = Vec3(drift.x, -drops.fallMs, drift.z);
        em->size = drops.size;
        em->rate = life > 0.0 ? outside_ * aloft_ / life : 0.0;
    }
    // ...and the far rain's sheets read the same, through the renderer (rain.glsl)
    // ONE RULE FOR BOTH (Glenn: the far streaks leaned the other way from the drops round him): the far rain falls the
    // distance the drops fall, on the frame's clock (not the wind clock, which RT_WIND_TIME pins for shots), and
    // slants along the very path they fly -- the carry over the fall, the same vector and sign
    fallM_ = std::fmod(fallM_ + drops.fallMs * dt, 65536.0);
    const double fallMs = std::max(0.5f, drops.fallMs);
    const float rd[4] = {static_cast<float>(fallM_), drops.length, drops.bright,
                         seen > 0.0 ? drops.density * static_cast<float>(outside_) : 0.0f};
    // (the parts, each off alone to price it: `rainparts`)
    const float rw[4] = {static_cast<float>(drift.x / fallMs), static_cast<float>(drift.z / fallMs), lk.slantMax,
                         endsOn_ ? lk.endJitter : 0.0f};
    ctx.renderer.rainParts[0] = marksOn_ ? 1.0f : 0.0f;
    ctx.renderer.rainParts[1] = veilOn_ ? 1.0f : 0.0f;
    std::copy(rd, rd + 4, ctx.renderer.rainDrops);
    std::copy(rw, rw + 4, ctx.renderer.rainWind);
    for (int s = 0; s < kSheets; ++s) ctx.renderer.rainRings[s] = static_cast<float>(kSheetRadius[s]);

    // THE SHEETS: centred on the camera, drawn while it rains (the shader draws the streaks, rain.glsl)
    for (int s = 0; s < kSheets; ++s) {
        InstanceGroup* g = sheets_[static_cast<std::size_t>(s)].valid()
                               ? ctx.world.get<InstanceGroup>(sheets_[static_cast<std::size_t>(s)]) : nullptr;
        if (!g) continue;
        g->transforms.clear();
        const double r = kSheetRadius[s];
        g->boundsCenter = cam.position;
        g->boundsRadius = r + kSheetAbove + kSheetBelow;
        if (seen <= 0.0 || !sheetsOn_) continue;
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
        splashDue_ += splashesPerSecond(seen) * outside_ * dt;
        const std::chrono::steady_clock::time_point r0 = std::chrono::steady_clock::now();
        // (the frame's budget, wetness.lua: a long frame doesn't cast a hundred rays -- the splashes owed past it are
        //  dropped)
        int budget = lk.splashRaysPerFrame;
        const double sizeK = splashSize(lk, seen);
        // (the near disc's share of them: its area at full density against the ring's at a quarter)
        const double nearArea = lk.splashNearM * lk.splashNearM, ringArea = 0.25 * (lk.splashRingM * lk.splashRingM - nearArea);
        const double nearShare = nearArea / std::max(1e-6, nearArea + ringArea);
        while (splashDue_ >= 1.0) {
            splashDue_ -= 1.0;
            if (budget-- <= 0) { splashDue_ = 0.0; break; }
            // most of them at the player's feet, where one is seen; the rest out over the ring
            const bool nearOne = u01(rng) < nearShare;
            const double r = nearOne ? lk.splashNearM * std::sqrt(u01(rng))
                                     : std::sqrt(nearArea + u01(rng) * (lk.splashRingM * lk.splashRingM - nearArea));
            const double a = TAU * u01(rng);
            // (from the sky over here, the rain map's top -- not 30 m over the camera, which on a tower's upper floor
            //  started under its roof and splashed the office floor: #377)
            Vec3 from, down, hit;
            rainSkyRay(cam.position, cam.position.x + r * std::cos(a), cam.position.z + r * std::sin(a), kRayBelow, from, down);
            ++stats_.rays;
            if (!pw.castRay(from, down, hit)) continue;
            if (sea && hit.y < sea->level && sea->surf(hit.x, hit.z)) hit.y = sea->level;   // on the water, not its bed
            ParticleRequest q;
            q.effect = "rain_splash";
            q.at = hit + Vec3(0.0, 0.02, 0.0);
            q.dir = Vec3(0, 1, 0);
            q.scale = (0.7 + 0.6 * u01(rng)) * sizeK;
            requestParticles(ctx.world, q);
        }
        // ON THE CARS AND PEOPLE NEAR BY (#377 review 9): the moving bodies' tops -- the city's cars' and walkers'
        // boxes, a car on its wheels -- take their share of the drops (their roof's area at the near density), up to
        // the frame's budget for them
        if (lk.splashRoofsPerFrame > 0) {
            roofBoxes_.clear();
            roofIds_.clear();
            carBodies_.clear();
            pw.movingBodyBoxes(cam.position, Vec3(lk.splashRingM, 30.0, lk.splashRingM), roofBoxes_, &roofIds_);
            const double perM2 = splashesPerM2(lk, seen) * outside_ * dt;
            int roofs = lk.splashRoofsPerFrame;
            // A CAR ON ITS WHEELS (the shots: a level's parked sedan took none): its body's box is the chassis, under the
            // roof that is drawn -- a splash there is hidden inside the car. Its drawn body's box instead, the drops on
            // its middle half (the roof, not the bonnet's slope or the boot's), at the top
            ctx.world.each<Vehicle, Transform, Renderable>([&](Entity, Vehicle& v, Transform& t, Renderable& r) {
                if (v.vehicleId == PhysicsWorld::INVALID_VEHICLE || roofs <= 0) return;
                carBodies_.push_back(pw.vehicleBody(v.vehicleId));
                if ((t.position - cam.position).length() > lk.splashRingM + 6.0) return;
                const BoundingSphere mb = ctx.renderer.getMeshBounds(r.mesh);
                Vec3 lo, hi;
                transformedAABB(t.matrix(), mb.boxMin, mb.boxMax, lo, hi);
                const Vec3 mid = (lo + hi) * 0.5, half = (hi - lo) * 0.25;
                double due = perM2 * (4.0 * half.x * half.z);
                int n = static_cast<int>(due);
                if (u01(rng) < due - n) ++n;
                for (int k = 0; k < n && roofs > 0; ++k, --roofs) {
                    ParticleRequest q;
                    q.effect = "rain_splash";
                    q.at = Vec3(mid.x + (2.0 * u01(rng) - 1.0) * half.x, hi.y + 0.01, mid.z + (2.0 * u01(rng) - 1.0) * half.z);
                    q.dir = Vec3(0, 1, 0);
                    q.scale = (0.5 + 0.5 * u01(rng)) * sizeK * lk.splashRoofSize;
                    requestParticles(ctx.world, q);
                }
            });
            for (std::size_t bi = 0; bi < roofBoxes_.size(); ++bi) {
                const std::pair<Vec3, Vec3>& b = roofBoxes_[bi];
                if (roofs <= 0) break;
                if (std::find(carBodies_.begin(), carBodies_.end(), roofIds_[bi]) != carBodies_.end()) continue;   // (done above)
                const double area = (b.second.x - b.first.x) * (b.second.z - b.first.z);
                double due = perM2 * area;
                int n = static_cast<int>(due);
                if (u01(rng) < due - n) ++n;
                for (int k = 0; k < n && roofs > 0; ++k, --roofs) {
                    // (a ray down onto the box from just above it: the roof's own height there, not the box's corner)
                    const Vec3 over(b.first.x + u01(rng) * (b.second.x - b.first.x), b.second.y + 0.5,
                                    b.first.z + u01(rng) * (b.second.z - b.first.z));
                    Vec3 hit;
                    ++stats_.rays;
                    if (!pw.castRay(over, Vec3(0.0, -(b.second.y - b.first.y) - 0.5, 0.0), hit)) continue;
                    ParticleRequest q;
                    q.effect = "rain_splash";
                    q.at = hit + Vec3(0.0, 0.02, 0.0);
                    q.dir = Vec3(0, 1, 0);
                    q.scale = (0.5 + 0.5 * u01(rng)) * sizeK * lk.splashRoofSize;
                    requestParticles(ctx.world, q);
                }
            }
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
            LOG_INFO << "[stats] rain at " << rain << " mm/h: " << aloft_ << " drops aloft, " << stats_.rays / n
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
    // drips: under cover, as the rain eases and a short while after it stops (#377 review 7: they played for the hour
    // the ground stayed wet, anywhere)
    sinceRain_ = rain > 0.0 ? 0.0 : sinceRain_ + dt;
    const double drips = dripsLevel(look(), static_cast<float>(rain), ctx.renderer.wetAtCamera, covered, enclosed, sinceRain_);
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
