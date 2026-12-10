#ifndef RAYTRACER_ENGINE_LIGHTNING_SYSTEM_H
#define RAYTRACER_ENGINE_LIGHTNING_SYSTEM_H

#include "../system.h"
#include "../audio/audio_engine.h"
#include "../properties.h"
#include "../sky/lightning.h"
#include "../../proc_rng.h"

#include <array>
#include <vector>

namespace engine {

// LightningRequest (ADR-0636: the Weather panel's button and the console's `lightning`): a strike at once -- at
// `distanceM` (< 0: anywhere in the storm's ring), toward the compass `bearingDeg` from the camera (north 0, east 90;
// < 0: ahead of it), `hold` keeping its flash at its brightest; `release` lets a held one go
struct LightningRequest {
    float distanceM = -1.0f, bearingDeg = -1.0f;
    bool hold = false, release = false;
};
inline void describeProperties(LightningRequest& r, PropertyVisitor& v) {
    v.field(FieldMeta("distanceM").range(-1, 20000), r.distanceM);
    v.field(FieldMeta("bearingDeg").range(-1, 360), r.bearingDeg);
    v.field(FieldMeta("hold"), r.hold);
    v.field(FieldMeta("release"), r.release);
}

// LIGHTNING AND THUNDER (ADR-0635): a storm severe enough strikes. The weather's `lightning` (strikes a minute,
// clouds.lua: the storm's, none in plain rain; eased like every other target) sets how often; each strike falls
// somewhere 0.4-9 km round the camera (sky/lightning.h, from clouds.lua's `lightning` table). It
//   FLASHES: its strokes' light (a `lightning` light at the cloud base over the strike, through the light board, so
//     the street and the walls facing it light up from its side), the cloud lit from inside round the channel
//     (Renderer::lightningFlash, the cloud pass), and the bolt itself: a jagged forking channel from the cloud base to
//     the ground, glowing while the strokes last;
//   THUNDERS: the clap (sfx::thunder) reaches the camera the strike's distance / 343 m/s later -- the near one's crack
//     against a far one's rumble, quieter the farther.
// `lightning now [distance m] [hold]` strikes at once (shots, tests; `hold` keeps it at its brightest until `lightning
// release`). A calm level costs nothing.
class LightningSystem : public System {
public:
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    static constexpr double kNearThunderM = 2000.0;   // a strike nearer than this cracks; farther, it rumbles
    static constexpr int kVariants = 3;               // thunder variants of each

private:
    void strike(FrameContext& ctx, double distanceM, double bearingDeg);
    void buildBolt(FrameContext& ctx, const LightningStrike& s, double cloudBaseY);

    double clock_ = 0.0, next_ = -1.0;
    ProcRng rng_{0x6c696768u};
    bool have_ = false;
    LightningStrike last_;
    double cloudBaseY_ = 0.0;
    // the bolt: its mesh (rebuilt each strike) and its group
    Entity bolt_;
    MeshHandle boltMesh_;
    bool haveBoltMesh_ = false;
    int boltCount_ = 0;
    // the thunder: its claps, and those on their way
    bool audio_ = false;
    std::array<AudioClipHandle, kVariants> nearClips_{}, farClips_{};
    struct Clap { double at; bool near; float gain; int variant; };
    std::vector<Clap> claps_;
    std::vector<LightningRequest> staged_;   // strikes asked for (LightningRequest)
    bool hold_ = false;                      // a held flash (shots)
    EventBus::Subscription onRequest_;
};

}  // namespace engine

#endif
