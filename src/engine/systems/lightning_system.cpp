#include "lightning_system.h"

#include "../asset_manager.h"
#include "../audio/sfx.h"
#include "../components.h"
#include "../lights/light_kinds.h"
#include "../mesh_builder.h"
#include "../procgen/terrain.h"
#include "../sky/cloud_book.h"
#include "../sky/sky_atmosphere.h"   // kLuxPerUnit
#include "../weather_cycle.h"
#include "../world.h"
#include "../../log.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace engine {

namespace {
// the ground under (x, z): the terrain's, held to the sea's level over the sea
double groundAt(FrameContext& ctx, double x, double z, double fallback) {
    double y = fallback;
    ctx.world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) {
        y = c.baked ? c.baked->height(x, z) : terrainHeight(c.params, Noise(c.seed), x, z);
    });
    ctx.world.each<Sea>([&](Entity, Sea& s) { if (s.contains(x, z)) y = std::max(y, s.level); });
    return y;
}
}  // namespace

void LightningSystem::onStart(FrameContext& ctx) {
    // a strike asked for (LightningRequest: the Weather panel's button, the console's `lightning`, ADR-0636)
    onRequest_ = ctx.events.listen<LightningRequest>([this](const LightningRequest& r) {
        if (r.release) { hold_ = false; return; }
        staged_.push_back(r);
    });
    audio_ = ctx.audio.ready();
    if (!audio_) return;
    const uint32_t rate = ctx.audio.sampleRate();
    for (int v = 0; v < kVariants; ++v) {
        const std::vector<float> n = sfx::thunder(true, rate, 101u + static_cast<uint32_t>(v));
        const std::vector<float> f = sfx::thunder(false, rate, 201u + static_cast<uint32_t>(v));
        nearClips_[static_cast<std::size_t>(v)] = ctx.audio.createClip(n.data(), n.size(), 1, rate);
        farClips_[static_cast<std::size_t>(v)] = ctx.audio.createClip(f.data(), f.size(), 1, rate);
    }
}

void LightningSystem::onStop(FrameContext& ctx) {
    if (bolt_.valid() && ctx.world.alive(bolt_)) ctx.world.destroy(bolt_);
    bolt_ = Entity{};
    if (haveBoltMesh_) ctx.assets.releaseMesh(boltMesh_);
    haveBoltMesh_ = false;
    claps_.clear();
    have_ = false;
    for (float& v : ctx.renderer.lightningFlash) v = 0.0f;
}

void LightningSystem::buildBolt(FrameContext& ctx, const LightningStrike& s, double cloudBaseY) {
    const CloudBook::Lightning& L = cloudBook().lightning;
    const LightningBolt bolt = lightningBolt(L, s.ground, cloudBaseY, s.seed);
    // each segment a flat ribbon turned to face the camera (the camera barely moves in a flash's quarter second)
    RenderMesh m;
    const Vec3 eye = ctx.view.camera.position;
    // (a pixel's angle: the view's height over its field -- a far segment at least L.minPx of them across)
    const double pixelRad = std::max(1e-6, (ctx.view.camera.fovDegrees > 1.0f ? ctx.view.camera.fovDegrees : 60.0f) *
                                               0.017453292519943295 / std::max(1, ctx.framebufferHeight));
    for (std::size_t i = 0; i < bolt.a.size(); ++i) {
        const Vec3 a = bolt.a[i], b = bolt.b[i];
        const Vec3 along = b - a, toEye = eye - (a + b) * 0.5;
        Vec3 side = cross(along, toEye);
        if (side.lengthSquared() < 1e-9) continue;
        side = normalize(side) * (0.5 * boltWidthAt(L, bolt.w[i], toEye.length(), pixelRad));
        const Vec3 n = normalize(toEye);
        const uint32_t base = static_cast<uint32_t>(m.vertices.size());
        for (const Vec3& p : {a - side, a + side, b + side, b - side}) {
            Vertex v(p, n, normalize(along), 0.0f, 0.0f);
            v.color = Vec3(1, 1, 1);
            m.vertices.push_back(v);
        }
        MeshBuilder::quadFacing(m, base, base + 1, base + 2, base + 3, n);
    }
    if (haveBoltMesh_) ctx.assets.releaseMesh(boltMesh_);
    boltMesh_ = ctx.assets.acquireMesh(m, "lightning:bolt:" + std::to_string(++boltCount_));
    haveBoltMesh_ = true;
    if (!bolt_.valid() || !ctx.world.alive(bolt_)) {
        bolt_ = ctx.world.create();
        InstanceGroup g;
        g.material.albedo = Vec3(0, 0, 0);
        g.material.roughness = 1.0f;
        g.material.flags |= RenderMaterial::FLAG_TWO_SIDED;
        g.drawClass = DrawClass::Effect;
        g.drawDistance = 20000.0;
        ctx.world.add<InstanceGroup>(bolt_, std::move(g));
    }
    if (InstanceGroup* g = ctx.world.get<InstanceGroup>(bolt_)) {
        g->mesh = boltMesh_;
        g->transforms.clear();
    }
}

void LightningSystem::strike(FrameContext& ctx, double distanceM, double bearingDeg) {
    const CloudBook::Lightning& L = cloudBook().lightning;
    LightningStrike s = lightningStrike(L, ctx.view.camera.position, clock_, rng_);
    if (distanceM > 0.0) {   // (asked for: at that distance, toward the bearing, else ahead of the camera within 15 degrees)
        double a = 0.0;
        if (bearingDeg >= 0.0) {
            const double b = bearingDeg * 0.017453292519943295;   // (north is -z, east +x)
            a = std::atan2(-std::cos(b), std::sin(b));
        } else {
            Vec3 f = ctx.view.camera.target - ctx.view.camera.position;
            f.y = 0.0;
            f = f.lengthSquared() > 1e-9 ? normalize(f) : Vec3(0, 0, -1);
            ProcUniform<double> u(-1.0, 1.0);
            a = std::atan2(f.z, f.x) + u(rng_) * 0.26;
        }
        s.ground = Vec3(ctx.view.camera.position.x + std::cos(a) * distanceM, 0.0, ctx.view.camera.position.z + std::sin(a) * distanceM);
        s.distance = distanceM;
    }
    s.ground.y = groundAt(ctx, s.ground.x, s.ground.z, ctx.view.camera.position.y - 2.0);
    cloudBaseY_ = s.ground.y + L.cloudBaseM;
    last_ = s;
    have_ = true;
    buildBolt(ctx, s, cloudBaseY_);
    // its thunder, on its way at the speed of sound: the near crack or the far rumble, quieter the farther
    if (audio_) {
        Clap c;
        c.at = clock_ + thunderDelay(s.distance);
        c.near = s.distance < kNearThunderM;
        c.gain = static_cast<float>(std::clamp(1200.0 / std::max(1.0, s.distance), 0.12, 1.0));
        c.variant = static_cast<int>(s.seed % kVariants);
        claps_.push_back(c);
    }
    LOG_INFO << "[lightning] a strike " << static_cast<int>(s.distance) << " m off, " << s.strokes << " strokes; its thunder in "
             << thunderDelay(s.distance) << " s";
}

void LightningSystem::update(FrameContext& ctx) {
    const double dt = std::clamp(ctx.frameDelta, 0.0, 0.1);
    clock_ += dt;
    // HOW OFTEN: the weather's rate (eased toward the storm's); a first wait drawn when it starts
    double perMin = 0.0;
    ctx.world.each<WeatherNow>([&](Entity, WeatherNow& now) { if (now.active) perMin = now.live.lightningPerMin; });
    if (perMin > 0.01) {
        if (next_ < 0.0) next_ = clock_ + lightningWait(perMin, rng_);
        if (clock_ >= next_) {
            strike(ctx, -1.0, -1.0);
            next_ = clock_ + lightningWait(perMin, rng_);
        }
    } else {
        next_ = -1.0;
    }
    for (const LightningRequest& r : staged_) {
        strike(ctx, r.distanceM, r.bearingDeg);
        hold_ = r.hold;
    }
    staged_.clear();
    // THE FLASH: its light on the board, the cloud lit from inside, the bolt glowing -- while its strokes last
    const CloudBook::Lightning& L = cloudBook().lightning;
    std::vector<LightCandidate>& lights = ctx.view.lights.channel(LightChannel::Weather);
    lights.clear();
    float flash = 0.0f;
    if (have_) {
        const double t = clock_ - last_.at;
        if (hold_) flash = 1.0f;
        else if (t <= lightningFlashEnds(L, last_.strokes)) flash = static_cast<float>(lightningFlash(L, last_.strokes, t));
        else have_ = false;
    }
    const Vec3 top(last_.ground.x, cloudBaseY_, last_.ground.z);
    if (flash > 0.01f) {
        LightCandidate c;
        c.kind = lightBook().kind("lightning");
        c.position = Vec3(top.x, cloudBaseY_ - 0.3 * L.cloudBaseM, top.z);   // (its light from the channel's upper part)
        c.scale = L.candela * flash;
        c.range = static_cast<float>(L.farM * 1.6);
        if (c.kind >= 0) lights.push_back(c);
    }
    ctx.renderer.lightningFlash[0] = static_cast<float>(top.x);
    ctx.renderer.lightningFlash[1] = static_cast<float>(cloudBaseY_ + 200.0);
    ctx.renderer.lightningFlash[2] = static_cast<float>(top.z);
    ctx.renderer.lightningFlash[3] = flash > 0.01f ? static_cast<float>(L.candela * flash / kLuxPerUnit * L.cloudGlow) : 0.0f;
    // (the rain round the camera lit by it: rain.glsl's sheets and veil, the spare slot of the rain's parts)
    ctx.renderer.rainParts[3] = static_cast<float>(flashOnRain(L, flash, (top - ctx.view.camera.position).length(), kLuxPerUnit));
    if (InstanceGroup* g = bolt_.valid() ? ctx.world.get<InstanceGroup>(bolt_) : nullptr) {
        g->transforms.clear();
        if (flash > 0.01f) {
            g->transforms.push_back(Mat4());
            g->boundsCenter = (top + last_.ground) * 0.5;
            g->boundsRadius = L.cloudBaseM + 500.0;
            g->material.emission = Vec3(0.82, 0.86, 1.0) * (boltGlowAt(L, (last_.ground - ctx.view.camera.position).length()) * flash);
        }
    }
    // THE THUNDER, arriving
    for (std::size_t i = 0; i < claps_.size();) {
        if (clock_ < claps_[i].at) { ++i; continue; }
        const Clap c = claps_[i];
        claps_.erase(claps_.begin() + static_cast<std::ptrdiff_t>(i));
        const AudioClipHandle clip = (c.near ? nearClips_ : farClips_)[static_cast<std::size_t>(c.variant)];
        if (!clip.valid()) continue;
        AudioPlayParams pp;
        pp.volume = c.gain;
        pp.bus = AudioBus::Ambient;
        ctx.audio.play(clip, pp);
    }
}

}  // namespace engine
