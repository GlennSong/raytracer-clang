#include "../../log.h"
#include "city_walkers.h"
#include "../../sim_phase.h"   // the capsules moved on the job pool (ADR-0562)
#include "tick_slide.h"   // the slide along the sim's tick (the posed walkers, ADR-0528)
#include "city_car.h"   // carsNear: the city's cars, the households' among them (ADR-0445)
#include <cstdio>

#include "../../engine/asset_manager.h"
#include "../../engine/board_meshes.h"   // the skateboard and scooter a child rides
#include "../../engine/components.h"
#include "../../engine/mesh_builder.h"
#include "../../engine/world.h"
#include "city_sim.h"

#include <chrono>
#include <cmath>
#include "../../engine/ai/danger_dodge.h"

namespace citysim {

using engine::Vec2;
using engine::Vec3;
using engine::Quat;
using engine::Real;
using engine::Entity;
using engine::World;
using engine::Transform;
using engine::PrevTransform;
using engine::Renderable;
using engine::CharacterController;
using engine::PhysicsWorld;

namespace {
constexpr Real kCapsuleRadius = 0.25;   // walker capsule (0.5 wide, 1.8 tall)
constexpr Real kCapsuleHalf = 0.65;     // cylinder half-height
constexpr Real kWalkGain = 1.2;         // metres behind the ghost -> m/s toward it
constexpr Real kWalkStandoff = 0.4;     // settle this short of the ghost's spot
constexpr Real kWalkMax = 2.4;          // catch-up ceiling (a brisk jog)
constexpr Real kTetherLead = 5.0;       // ghost may lead its walker by at most this
constexpr Real kTetherGiveUp = 4.0;     // ...for at most this long while stuck
constexpr Real kClosingRate = 0.20;     // closing slower than this is not closing
constexpr Real kFaceSpeed = 0.3;        // turn to face travel above this speed
constexpr Real kPersonalSpace = 1.3;    // 360-degree separation radius from people
constexpr Real kSeparationGain = 1.8;   // push strength inside that radius
constexpr Real kBackoffTime = 0.8;      // blocked -> stand still this long, re-think
constexpr Real kPosedSlack = 100.0;     // m: the posed walkers' kinds are drawn this far past the near ring's edge
constexpr Real kPosedFloorStep = 1.0;   // m: a posed walker's floor is asked again once it has walked this far
constexpr Real kKnockWait = 2.0;        // s: `knock` on a walker with no capsule waits this long for one (ADR-0528)
// WHICH OF THE KIT'S BODIES a walker wears (ADR-0685): a child's below 0.88 of a grown adult's height (people.lua's
// heights by age; the walker's body scale still sets how tall), an elder's from 65, else an adult's
int bodyKindOf(const CitySim& sim, int agentId) {
    const Real s = sim.bodyScale(agentId);
    if (s < 0.88) return kKitChild;
    if (agentId >= 0 && agentId < static_cast<int>(sim.agents().size())) {
        const Agent& a = sim.agents()[static_cast<std::size_t>(agentId)];
        if (a.stage >= 0 && a.age >= 65) return kKitElder;
    }
    return kKitAdult;
}
// the metres one walk cycle covers for this walker as drawn: its body's clip stride at its body scale (feet that keep
// pace with the ground)
Real strideOf(const CitySim& sim, int agentId) { return kitStrideLength(bodyKindOf(sim, agentId)) * sim.bodyScale(agentId); }
// WHAT THE WALKER PLAYS this step (ADR-0691): the stride (kitStride: walking, or running over kKitRunFrom); once it
// stands held in a group's place, its role's loops (CitySim::idleOf: a chat's talk, listen, laugh); stood still anywhere
// else, the kit's waiting loops (character.lua `idles.wait`: looking about, the watch, arms folded), each on the
// walker's own still-clock from when it stood; else the stand. A change of clip fades over kKitBlend.
// (a walker's own state: what it plays, its stride phase, its still-clock)
struct WalkerAnim {
    KitAnim& anim;
    Real& stride;
    Real& stillFor;
    int agentId;
};
void animateWalker(WalkerAnim w, Real speed, Real dt, const CitySim& sim) {
    const int id = w.agentId, body = bodyKindOf(sim, id);
    const Real scale = sim.bodyScale(id);
    // it runs when the sim means it to (its planned speed), not when a shove speeds its capsule for a step: the legs
    // follow the ground at `speed`, but a walker pushed past kKitRunFrom keeps walking
    const bool meansToRun = sim.agents()[static_cast<std::size_t>(id)].speed > kKitRunFrom;
    KitClipTime want;
    if (!kitStride(w.stride, w.stillFor, speed, dt, body, strideOf(sim, id), meansToRun ? kitRunStrideLength(body) * scale : 0,
                   want)) {
        const std::vector<std::string>* idles = sim.idleOf(id);
        if (!idles) idles = kitWaitIdles();
        // from the loop's start (the stand it stopped in), give or take half a second; the loop each turn is the
        // walker's own pick, so a ring that settles together does not move together
        const Real offset = std::fmod(static_cast<Real>(id) * 0.6180339887, 1.0) * 0.5;
        if (idles) want = kitIdleClip(*idles, std::max(w.stillFor - kKitStandAfter, Real(0)) + offset, body, static_cast<uint32_t>(id));
        if (want.clip.empty()) want = KitClipTime{"stand", 0};
    }
    kitAnimTo(w.anim, want, kitClipDuration(body, want.clip), dt);
}
// ...stood on a board: the stand
void standWalker(KitAnim& anim, int agentId, const CitySim& sim, Real dt) {
    kitAnimTo(anim, KitClipTime{"stand", 0}, kitClipDuration(bodyKindOf(sim, agentId), "stand"), dt);
}
// the yaw a transform's orientation turns +Z to (the walkers' own: Quat::fromAxisAngle(up, atan2(face.x, face.y)))
Real yawOf(const Quat& q) {
    const Vec3 f = q.rotate(Vec3(0, 0, 1));
    return std::atan2(f.x, f.z);
}
// WHICH WAY A WALKER FACES this step: its way while it moves; stood still, it turns (kStillTurn rad/s, not a snap)
// to the way the sim holds it -- a ring's member to the middle, a pair to each other -- where it used to keep the
// way it walked in, so a chat stood about facing every which way
void turnFacing(Vec2& facing, const Agent& g, Real dt) {
    constexpr Real kStillTurn = 4.0;
    if (g.speed > 0.05) { facing = g.heading; return; }
    const Real L = g.heading.length();
    if (L < 0.5) return;   // (no way held)
    const Vec2 want = g.heading * (1.0 / L);
    const Real have = std::atan2(facing.x, facing.y), to = std::atan2(want.x, want.y);
    Real d = std::remainder(to - have, 2.0 * engine::PI);
    const Real step = kStillTurn * std::max(dt, Real(0));
    if (std::fabs(d) <= step) { facing = want; return; }
    const Real a = have + (d > 0 ? step : -step);
    facing = Vec2(std::sin(a), std::cos(a));
}
}  // namespace

// The walk cycle (kWalkPoses / walkPoseSwing / walkPoseIndex, city_meshes.h) is
// SHARED with the third-person player body — one set of constants, one phase
// rule, so the player and the crowd stride identically.
void CityWalkerSystem::watchDrawn(Walker& w, Vec2 p, int path, Real dt, const CitySim& sim) {
    constexpr Real kFastest = 5.0;   // m/s: past a sprint (the kickabout's runners top out at 4)
    if (w.drawnValid && dt > 1e-6) {
        const Real d = (p - w.drawnLast).length();
        const Real sp = d / dt;
        if (sp > kFastest && d > 0.2) {
            SpeedEvent e;
            e.at = clockSec_;
            e.agent = w.agentId;
            e.from = w.drawnLast;
            e.to = p;
            e.speed = sp;
            e.pathFrom = w.drawnPath;
            e.pathTo = path;
            e.state = sim.describeAgent(w.agentId);
            ++speedEventCount_;
            if (std::getenv("RT_SPEED_LOG"))
                std::fprintf(stderr, "[speeder] %.1f s: %.1f m/s, %.2f m (%.1f %.1f -> %.1f %.1f) drawn %d -> %d | %s\n", e.at, sp, d,
                             e.from.x, e.from.y, e.to.x, e.to.y, e.pathFrom, e.pathTo, e.state.c_str());
            speedEvents_.push_back(std::move(e));
            if (speedEvents_.size() > 64) speedEvents_.erase(speedEvents_.begin());
        }
    }
    w.drawnLast = p;
    w.drawnValid = true;
    w.drawnPath = path;
}

void CityWalkerSystem::makeEntity(Walker& w, World& world, engine::AssetManager& assets) {
    const CitySim& sim = city_.sim();
    const Agent& a = sim.agents()[static_cast<std::size_t>(w.agentId)];
    Entity e = world.create();
    // Spawn a little above the ghost's spot; the character settles under gravity like the player does.
    // Transform.position = capsule CENTRE. A posed record becoming an entity starts where it was drawn (ADR-0528).
    Transform t;
    const Real s = sim.bodyScale(w.agentId);
    if (w.posed && w.posedYValid) {
        const Vec2 dp = city_.drawnAgentPos(w.agentId);
        t.position = Vec3(dp.x, w.posedY, dp.y);
        t.scale = Vec3(s, s, s);
    } else {
        t.position = Vec3(a.pos.x, kCapsuleHalf + kCapsuleRadius + 0.6, a.pos.y);
        t.scale = Vec3(1, 1, 1);
    }
    const Vec2 face = w.posed ? w.facing : a.heading;
    t.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(face.x, face.y));
    world.add<Transform>(e, t);
    world.add<PrevTransform>(e, PrevTransform{t});
    w.entity = e;
    // (its mesh: none while the GPU crowd draws it; its pose on the CPU otherwise -- the walker step keeps it)
    wearMesh(world, w, posedOn_ ? engine::MeshHandle{} : cpuPoseMesh(assets, w.outfit, bodyKindOf(sim, w.agentId), w.anim));
    w.posed = false;
}

void CityWalkerSystem::dropEntity(Walker& w, World& world) {
    if (world.alive(w.entity)) world.destroy(w.entity);   // (no capsule: only a walker with none is posed)
    w.entity = Entity{};
    w.posed = true;
    w.posedYValid = false;
}

uint32_t CityWalkerSystem::nearKind(engine::AssetManager& assets, int outfit, int body) {
    const int key = outfit * 3 + body;
    std::unordered_map<int, uint32_t>::const_iterator it = nearKindOf_.find(key);
    CityRenderSystem::NearCrowd& nc = city_.nearCrowd();
    if (it != nearKindOf_.end()) return city_.nearKindBase() + it->second;
    engine::Renderer::CrowdKind k;
    // THE PERSON IN ITS BIND POSE, posed on the GPU by its records' clips (ADR-0691); no kit: the boxes, standing
    static const char* kBody[3] = {"", ":child", ":elder"};
    k.skinned = kitAvailable();
    k.mesh = k.skinned ? assets.acquireMesh(buildKitSkinMesh(outfit, body), "citywalk:skin" + std::to_string(outfit) + kBody[body])
                       : cpuPoseMesh(assets, outfit, body, KitAnim{});
    k.material.albedo = Vec3(1, 1, 1);
    k.material.metallic = 0.0f;
    k.material.roughness = 0.9f;
    k.material.opacity = 1.0f;
    k.yOffset = 0.0f;   // (a record's heights are the body's middle)
    k.maxDistance = static_cast<float>(city_.sim().pedDemoteRadius + kPosedSlack);
    k.minDistance = 0.0f;
    k.castsShadow = true;
    const uint32_t local = static_cast<uint32_t>(nc.kinds.size());
    nc.kinds.push_back(k);
    ++nc.kindsVersion;
    nearKindOf_.emplace(key, local);
    return city_.nearKindBase() + local;
}

uint32_t CityWalkerSystem::gpuClip(int body, int clip) {
    if (clip < 0) return engine::Renderer::kNoClip;
    const int key = clip * 3 + body;
    std::unordered_map<int, uint32_t>::const_iterator it = gpuClipOf_.find(key);
    if (it != gpuClipOf_.end()) return it->second;
    CityRenderSystem::NearCrowd& nc = city_.nearCrowd();
    engine::Renderer::CrowdClip c;
    uint32_t index = engine::Renderer::kNoClip;
    if (kitClipFrames(body, kitClipName(clip), nc.clipFrames, c)) {
        index = static_cast<uint32_t>(nc.clips.size());
        nc.clips.push_back(c);
        ++nc.clipsVersion;
    }
    gpuClipOf_.emplace(key, index);
    return index;
}

void CityWalkerSystem::poseRecord(Walker& w, int body, engine::Renderer::CrowdPosed& rec) {
    // FROM ITS LAST RECORD TO NOW: the clip it plays on from where it was (a clip begun since starts where it is now),
    // and the one fading out held where it was left, its weight from where the fade was to where it is
    const KitAnim& e = w.anim;
    const KitAnim s = w.animDrawnValid ? w.animDrawn : e;
    uint32_t a = gpuClip(body, e.clip);
    if (a == engine::Renderer::kNoClip) a = gpuClip(body, kitClipId("stand"));   // (a clip the kit lacks: stood)
    const uint32_t b = e.from >= 0 ? gpuClip(body, e.from) : engine::Renderer::kNoClip;
    rec.clips = (a & 0xFFFFu) | ((b & 0xFFFFu) << 16);
    rec.tA1 = static_cast<float>(e.t);
    rec.tA0 = s.clip == e.clip ? static_cast<float>(s.t) : rec.tA1;
    rec.tB0 = rec.tB1 = static_cast<float>(e.fromT);
    rec.blend1 = b == engine::Renderer::kNoClip ? 1.0f : static_cast<float>(e.fade);
    rec.blend0 = b == engine::Renderer::kNoClip ? 1.0f : s.clip == e.clip && s.from == e.from ? static_cast<float>(s.fade) : 0.0f;
    w.animDrawn = e;
    w.animDrawnValid = true;
}

void CityWalkerSystem::wearMesh(World& world, Walker& w, engine::MeshHandle mesh) {
    Renderable* r = world.get<Renderable>(w.entity);
    if (!mesh.valid()) {
        if (r) world.remove<Renderable>(w.entity);
        return;
    }
    if (r) { r->mesh = mesh; return; }
    Renderable n;
    n.mesh = mesh;
    n.material.albedo = Vec3(1, 1, 1);
    n.material.metallic = 0.0f;
    n.material.roughness = 0.9f;
    n.material.opacity = 1.0f;
    world.add<Renderable>(w.entity, n);
}

void CityWalkerSystem::writePosed(Walker& w, engine::AssetManager& assets, Real wholeDt, Real dt,
                                  std::vector<CityRenderSystem::ExternalAgentPose>& widgetPoses) {
    const CitySim& sim = city_.sim();
    const Agent& g = sim.agents()[static_cast<std::size_t>(w.agentId)];
    city_.simMutable().clearAgentTether(w.agentId);   // (no body: no leash)
    // ITS TICK: from where it was as the tick began to where it is -- both ends at once when the sim has no cadence, it is
    // released, or it was placed (tick_slide.h's snap: drawnAgentPos's own)
    const Real period = sim.tickPeriod();
    Vec2 from = g.tickFromPos, to = g.pos;
    const bool snap = period <= 0.0 || g.released || tickSlideSnaps(from, to);
    if (snap) from = to;
    // (a body just given up: a metre or two behind its plan, eased away over the tick as a whole step eases it)
    if (w.drawnPath == 2 && w.drawnValid) w.handoff = w.drawnLast - from;
    from = from + w.handoff;
    {
        const Real L = w.handoff.length(), ease = 3.0 * std::max(period, dt);
        w.handoff = L > ease ? w.handoff * ((L - ease) / L) : Vec2(0, 0);
    }
    to = to + w.handoff;
    Real yawFrom, yawTo;
    if (g.speed > 0.05) {
        yawFrom = snap ? std::atan2(g.heading.x, g.heading.y) : std::atan2(g.tickFromHeading.x, g.tickFromHeading.y);
        yawTo = std::atan2(g.heading.x, g.heading.y);
        w.facing = g.heading;
    } else {
        yawFrom = std::atan2(w.facing.x, w.facing.y);
        turnFacing(w.facing, g, wholeDt);
        yawTo = std::atan2(w.facing.x, w.facing.y);
        if (snap) yawFrom = yawTo;
    }
    const Real s = sim.bodyScale(w.agentId);
    // (the floor asked again once it has walked kPosedFloorStep from where it was last asked: a posed walker is 140 m off
    // or more, and asking every tick was a third of the walker system's samples left)
    const bool sameFloor = w.floorValid && (to - w.floorAt).lengthSquared() < kPosedFloorStep * kPosedFloorStep;
    const Real floor = sameFloor ? w.floorY : floorOf(w, to);
    const Real yTo = floor + (kCapsuleHalf + kCapsuleRadius) * s;   // (the body's middle, scaled about its feet)
    const Real yFrom = w.posedYValid && !snap ? w.posedY : yTo;
    w.posedY = yTo;
    w.posedYValid = true;
    animateWalker(WalkerAnim{w.anim, w.stride, w.stillFor, w.agentId}, g.speed, wholeDt, sim);
    const int body = bodyKindOf(sim, w.agentId);
    engine::Renderer::CrowdPosed rec;
    rec.from[0] = static_cast<float>(from.x); rec.from[1] = static_cast<float>(yFrom); rec.from[2] = static_cast<float>(from.y);
    rec.to[0] = static_cast<float>(to.x); rec.to[1] = static_cast<float>(yTo); rec.to[2] = static_cast<float>(to.y);
    rec.yawFrom = static_cast<float>(yawFrom);
    rec.yawTo = static_cast<float>(yawTo);
    rec.scale = static_cast<float>(s);
    rec.kind = nearKind(assets, w.outfit, body);
    rec.wet = g.wet;   // (how wet: crowd.comp puts it on the instance's bottom row, ADR-0616)
    poseRecord(w, body, rec);
    city_.nearCrowd().posed.push_back(rec);
    posedAgents_.push_back(w.agentId);
    watchDrawn(w, from, 3, wholeDt, sim);
    widgetPoses.push_back(CityRenderSystem::ExternalAgentPose{w.agentId, from, w.facing, g.pos, -1});
}

bool CityWalkerSystem::lightStep(Walker& w, World& world, Transform& t, Real dt,
                                 std::vector<CityRenderSystem::ExternalAgentPose>& widgetPoses) {
    if (!w.drawnValid || (w.drawnPath != 0 && w.drawnPath != 1)) return false;
    w.sinceWhole += dt;
    PrevTransform* pt = world.get<PrevTransform>(w.entity);
    if (pt) pt->value = t;
    if (w.drawnPath == 0) return true;   // (resting: where it sits or lies, as it was)
    w.onCrowd = posedOn_;   // (its pose held from its last whole step; drawn by the GPU crowd, ADR-0691)
    Vec2 hd;
    Vec2 dp = city_.drawnAgentPos(w.agentId, &hd);
    {   // (a body just given up eases to its plan as on a whole step)
        const Real L = w.handoff.length(), ease = 3.0 * dt;
        w.handoff = L > ease ? w.handoff * ((L - ease) / L) : Vec2(0, 0);
        dp = dp + w.handoff;
    }
    t.position = Vec3(dp.x, t.position.y, dp.y);
    const Agent& g = city_.sim().agents()[static_cast<std::size_t>(w.agentId)];
    if (g.speed > 0.05) w.facing = hd;
    else turnFacing(w.facing, g, dt);
    t.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(w.facing.x, w.facing.y));
    widgetPoses.push_back(CityRenderSystem::ExternalAgentPose{w.agentId, dp, w.facing, g.pos, -1});
    return true;
}

Real CityWalkerSystem::floorOf(Walker& w, Vec2 p) {
    constexpr uint64_t kFloorReposeSteps = 60;   // (a second at 60 Hz)
    if (w.floorValid && w.floorAt.x == p.x && w.floorAt.y == p.y &&
        (steps_ + static_cast<uint64_t>(std::max(0, w.agentId))) % kFloorReposeSteps != 0)
        return w.floorY;
    w.floorAt = p;
    w.floorY = city_.floorAt(w.agentId, p.x, p.y);
    w.floorValid = true;
    return w.floorY;
}

engine::MeshHandle CityWalkerSystem::cpuPoseMesh(engine::AssetManager& assets, int outfit, int body, const KitAnim& anim) {
    // THE KIT PEOPLE POSED ON THE CPU (ADR-0685): the walker dealt from the low-poly kit by its outfit, in its body (an
    // adult's, a child's -- bigger head, shorter legs -- or an elder's stoop), at one of kKitCpuPoses points through
    // the clip it plays; baked once, shared by everyone wearing it
    const std::string& clip = anim.clip >= 0 ? kitClipName(anim.clip) : std::string("stand");
    const Real d = kitClipDuration(body, clip);
    const int q = d > 0 ? std::min(kKitCpuPoses - 1, static_cast<int>(std::fmod(std::max(anim.t, Real(0)), d) / d * kKitCpuPoses)) : 0;
    const uint64_t key = ((static_cast<uint64_t>(outfit) * 3u + static_cast<uint64_t>(body)) * 4096u +
                          static_cast<uint64_t>(kitClipId(clip))) * kKitCpuPoses + static_cast<uint64_t>(q);
    std::unordered_map<uint64_t, engine::MeshHandle>::const_iterator it = poseMeshes_.find(key);
    if (it != poseMeshes_.end()) return it->second;
    static const char* kBody[3] = {"", ":child", ":elder"};
    engine::MeshHandle h = assets.acquireMesh(buildKitPersonMesh(outfit, body, clip, d * q / kKitCpuPoses),
                                              "citywalk:kit" + std::to_string(outfit) + ":" + clip + std::to_string(q) + kBody[body]);
    poseMeshes_[key] = h;
    return h;
}

void CityWalkerSystem::spawnWalkers(engine::FrameContext& ctx) {
    // TIERED (8km-city plan P6, the 20fps fix): a physical walker body — a
    // Jolt capsule stepped every tick plus 360-degree separation against
    // every other body — exists ONLY for K-tier pedestrians (the bubble the
    // player can see; ~200 downtown). Piedmont's 1800 all-city capsules were
    // 10.1 ms of the 13 ms fixed step. V-tier peds keep full sim identity
    // and re-grow a body the moment the bubble reaches them. With tiering
    // off (small levels, tests) every ped is K and behavior is unchanged —
    // except that this reconcile now also runs per step, which is what lets
    // bodies come and go at all.
    if (!city_.built()) return;
    World& world = ctx.world;
    const CitySim& sim = city_.sim();
    PhysicsWorld& pw = physics_.physicsWorld();

    const auto& agents = sim.agents();
    // THE NEAR RING (ADR-0538): a walker entity is for the people near the player only -- the brain's own near ring
    // (CitySim::pedPromoteRadius to come in, pedDemoteRadius to go: ADR-0493's attention), so a person is a walker while
    // the brain steps them near. The K tier this system was written for went with ADR-0499, and its list became everyone
    // out on the street island-wide: 8,652 entities, each moved and asked of the ground every step (the island viewer at
    // 5 fps). Far people are the GPU crowd's to draw (ADR-0495). No player fed (a headless host): everyone, as before.
    const bool ringed = sim.hasTierCenter();
    const Vec2 ringCentre = ringed ? sim.tierCenter() : Vec2(0, 0);
    const Real comeIn2 = sim.pedPromoteRadius * sim.pedPromoteRadius;
    const Real goOut2 = sim.pedDemoteRadius * sim.pedDemoteRadius;
    const auto ringD2 = [&](Vec2 p) { return (p - ringCentre).lengthSquared(); };
    // WHO HAS A BODY (ADR-0702): the brain's people while it runs them near -- its level, not a second distance test.
    // The walkers' own ring (in at pedPromoteRadius) let a person the brain still ran near, between that and
    // pedDemoteRadius, walk the near sim with no body and no crowd route: drawn by nothing (r776 at 300 m, 8 of 23 on
    // foot in ci_town; Glenn: "there's no agent on the screen"). Never past pedDemoteRadius: the brain lowers whoever
    // is, within its 30-tick look, and everyone starts near at load. Anyone else: the ring, as before (`within2`).
    const auto nearBody = [&](const Agent& a, Real within2) {
        if (ringD2(a.pos) > goOut2) return false;
        return a.brainOwned ? !a.brainFar : ringD2(a.pos) <= within2;
    };
    // Drop walkers whose agents left the K tier (explicit character removal —
    // physics has no entity-destroy hook; see the onStop note).
    for (std::size_t wi = 0; wi < walkers_.size();) {
        Walker& w = walkers_[wi];
        // Gone INDOORS (home, work, a cafe), into a car, or out of the near ring:
        // no body on the pavement (CitySim::pedVisible). It gets a fresh one
        // when it steps out again.
        const bool known = w.agentId >= 0 && w.agentId < static_cast<int>(agents.size());
        const bool outOfRing = known && ringed && !nearBody(agents[static_cast<std::size_t>(w.agentId)], goOut2);
        const bool stale = !known || !sim.pedVisible(w.agentId) || outOfRing;
        if (!stale) { ++wi; continue; }
        if (w.agentId >= 0 && w.agentId < static_cast<int>(agents.size())) {
            const Agent& ga = agents[static_cast<std::size_t>(w.agentId)];
            const char* why = outOfRing ? "left the near ring"
                              : ga.inCar >= 0 ? "got in a car"
                              : ga.indoors                        ? "went indoors"
                                                                  : "stopped (not moving, not indoors?)";
            gone_[w.agentId] = Gone{std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(),
                                    why, ga.pos};
        }
        if (world.alive(w.entity)) {
            if (CharacterController* cc = world.get<CharacterController>(w.entity))
                if (cc->characterId != engine::INVALID_CHARACTER)
                    pw.removeCharacter(cc->characterId);
            world.destroy(w.entity);
        }
        // THE LEASH GOES WITH THE BODY. setAgentTether is fed only by walkers
        // that HAVE one, so a reaped body leaves its ghost tethered to where it
        // last stood — and the next time that agent walks more than the lead
        // from that stale point, the stepper stops advancing it, for ever, with
        // nothing left in the world to explain why.
        if (w.agentId >= 0 && w.agentId < static_cast<int>(agents.size()))
            city_.simMutable().clearAgentTether(w.agentId);
        walkers_[wi] = walkers_.back();
        walkers_.pop_back();
    }
    // Membership of the CURRENT walker set, then grow the missing K peds.
    if (haveWalker_.size() != agents.size()) haveWalker_.assign(agents.size(), 0);
    else for (int id : haveSet_) haveWalker_[static_cast<std::size_t>(id)] = 0;   // (last step's marks only)
    haveSet_.clear();
    for (const Walker& w : walkers_) if (w.agentId >= 0 && w.agentId < static_cast<int>(agents.size())) haveSet_.push_back(w.agentId);
    for (const Walker& w : walkers_)
        if (w.agentId >= 0 && w.agentId < static_cast<int>(agents.size()))
            haveWalker_[w.agentId] = 1;
    // (a visible pedestrian is never far: the near list, in the same order -- not all 100k agents every step)
    for (int i : sim.streetAgents()) {
        const Agent& a = agents[static_cast<std::size_t>(i)];
        if (!sim.pedVisible(i)) continue;
        if (haveWalker_[i]) continue;
        if (ringed && !nearBody(a, comeIn2)) continue;   // (far: not a walker, ADR-0538, ADR-0702)
        if (auto g = gone_.find(i); g != gone_.end()) {
            const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            if (now - g->second.at < 1.5) {
                ++flickers_;
                char b[600];
                std::snprintf(b, sizeof b, "agent %d gone %.2f s (%s) at %.1f %.1f, back at %.1f %.1f: %s", i,
                              now - g->second.at, g->second.why, g->second.pos.x, g->second.pos.y, a.pos.x, a.pos.y,
                              sim.describeAgent(i).substr(0, 300).c_str());
                flickerLog_.push_back(b);
                if (flickerLog_.size() > 12) flickerLog_.erase(flickerLog_.begin());
            }
            gone_.erase(g);
        }

        // A simple articulated person (device ask): head, torso, swinging limbs,
        // outfit picked deterministically per walker. Hue lives in the mesh's
        // vertex colours, so the material stays white.
        int outfit = static_cast<int>((static_cast<uint32_t>(i) * 2654435761u >> 8) %
                                      static_cast<uint32_t>(personOutfitCount()));
        // NO CharacterController yet — the body budget below decides who gets
        // one. An entity without it is drawn and animated but has no capsule. With the GPU crowd it has no entity at
        // all until it needs one: a posed record (ADR-0528).
        Walker w;
        w.agentId = i;
        w.outfit = outfit;
        if (posedOn_) w.posed = true;
        else makeEntity(w, world, ctx.assets);
        w.facing = a.heading;
        w.blocked.stallSeconds = 1.2;        // walker-scale stall watchdog
        w.blocked.minCommand = 0.5;
        w.blocked.minMotion = 0.15;
        walkers_.push_back(w);
    }

    // --- THE BODY BUDGET ------------------------------------------------
    // Every K pedestrian now has an entity and is drawn; this decides which of
    // them also get a Jolt capsule. Nearest-first up to the level's budget.
    const int budget = city_.params().maxWalkerBodies;
    if (budget <= 0) {   // unbounded: every K ped keeps a capsule (historical)
        for (Walker& w : walkers_) {
            if (!world.alive(w.entity)) continue;
            if (world.get<CharacterController>(w.entity)) continue;
            CharacterController add;
            add.radius = kCapsuleRadius;
            add.halfHeight = kCapsuleHalf;
            add.stepHeight = 0.4;
            world.add<CharacterController>(w.entity, add);
        }
        return;
    }
    if (!sim.hasTierCenter()) return;   // no player fed: leave bodies as they are
    const Vec2 centre = sim.tierCenter();
    auto dist2 = [&](const Agent& a) {
        const Real dx = a.pos.x - centre.x, dy = a.pos.y - centre.y;
        return dx * dx + dy * dy;
    };

    // Rank every walker by distance, uid breaking ties so the choice cannot
    // depend on walker_ ordering (which swap-erase churns) — ADR-0002.
    bodyRank_.clear();
    bodyRank_.reserve(walkers_.size());
    for (std::size_t wi = 0; wi < walkers_.size(); ++wi) {
        const Walker& w = walkers_[wi];
        if (w.agentId < 0 || w.agentId >= static_cast<int>(agents.size())) continue;
        const Agent& a = agents[w.agentId];
        bodyRank_.push_back({dist2(a), a.uid, static_cast<int>(wi)});
    }
    std::sort(bodyRank_.begin(), bodyRank_.end(),
              [](const BodyRank& x, const BodyRank& y) {
                  if (x.d2 != y.d2) return x.d2 < y.d2;
                  return x.uid < y.uid;
              });

    const Real acquire2 = bodyRadius_ * bodyRadius_;
    const Real keep2 = (bodyRadius_ * 1.3) * (bodyRadius_ * 1.3);
    const int keepRank = static_cast<int>(budget * 1.3);
    for (int rank = 0; rank < static_cast<int>(bodyRank_.size()); ++rank) {
        Walker& w = walkers_[static_cast<std::size_t>(bodyRank_[rank].pos)];
        if (!w.posed && !world.alive(w.entity)) continue;
        CharacterController* cc = w.posed ? nullptr : world.get<CharacterController>(w.entity);
        const Real d2 = bodyRank_[rank].d2;
        // Hysteresis in BOTH the rank and the radius: a walker keeps a body it
        // already has until it is clearly outside the set, so a body is never
        // created and destroyed on alternating steps. (`knock` on one with none: given one, ADR-0528.)
        const bool wantBody = (knockPending_ && w.agentId == knockAgent_) ||
                              (cc ? (rank < keepRank && d2 < keep2) : (rank < budget && d2 < acquire2));
        if (wantBody && w.posed) makeEntity(w, world, ctx.assets);   // (a posed record: its entity first, ADR-0528)
        if (wantBody && !cc) {
            CharacterController add;
            add.radius = kCapsuleRadius;
            add.halfHeight = kCapsuleHalf;
            add.stepHeight = 0.4;            // kerbs and sidewalk lips
            world.add<CharacterController>(w.entity, add);   // PhysicsSystem makes it
        } else if (!wantBody && cc) {
            if (cc->characterId != engine::INVALID_CHARACTER)
                pw.removeCharacter(cc->characterId);   // no entity-destroy hook
            world.remove<CharacterController>(w.entity);
        }
    }
}

void CityWalkerSystem::driveWalkers(engine::FrameContext& ctx) {
    World& world = ctx.world;
    const CitySim& sim = city_.sim();
    PhysicsWorld& pw = physics_.physicsWorld();
    Real dt = ctx.clock.fixedStep();
    clockSec_ += dt;
    ++steps_;
    // (whether the sim ticked this step: between its ticks the walkers with no capsule are slid along, ADR-0526)
    // (RT_WALKERS_EVERY_STEP=1: every walker posed whole every step, as before -- the A/B switch)
    static const bool everyStep = std::getenv("RT_WALKERS_EVERY_STEP") != nullptr;
    const bool simTicked = everyStep || sim.tickPeriod() <= 0.0 || sim.tickedLastStep();
    // THE POSED WALKERS' RECORDS are written afresh on each tick (ADR-0528)
    CityRenderSystem::NearCrowd& nearCrowd = city_.nearCrowd();
    const bool hadPosed = !nearCrowd.posed.empty();
    if (simTicked) {
        nearCrowd.posed.clear();
        posedAgents_.clear();
    }
    // ...and the walkers with a body, each step (ADR-0691)
    const bool hadStepped = !nearCrowd.stepped.empty();
    nearCrowd.stepped.clear();

    // Vehicle poses + speeds once for all walkers (the knockdown trigger): the
    // REAL vehicles (player's / promoted), plus the ambient planner cars — with
    // one motion authority their drawn pose IS the sim pose.
    // ...each as its BOX and its velocity (engine/ai/danger_dodge.h, ADR-0355): the knockdown is the box reaching the
    // walker (a centre-radius test let the nose shove people along first), the dodge its swept path
    std::vector<engine::DangerCar> cars;
    const engine::DodgeTuning& dodgeTuning = sim.people().dodge;   // people.lua `people.dodge`
    world.each<Transform, engine::Vehicle>([&](Entity, Transform& t, engine::Vehicle& v) {
        engine::DangerCar c;
        c.pos = Vec2(t.position.x, t.position.z);
        const Vec3 f = t.orientation.rotate(Vec3(0, 0, 1));
        const Real fl = std::sqrt(f.x * f.x + f.z * f.z);
        c.fwd = fl > 1e-6 ? Vec2(f.x / fl, f.z / fl) : Vec2(0, 1);
        c.halfW = v.config.chassisHalfExtent.x;
        c.halfL = v.config.chassisHalfExtent.z;
        if (v.vehicleId != PhysicsWorld::INVALID_VEHICLE) {
            const Vec3 vel = pw.vehicleVelocity(v.vehicleId);
            if (std::isfinite(vel.x) && std::isfinite(vel.z)) c.vel = Vec2(vel.x, vel.z);
        }
        cars.push_back(c);
    });
    // ...and the city's own cars on a trip (carsNear, city_car.h: the car entities, ADR-0445; a car the player holds is
    // a Vehicle, above). Only a car on a lane can be on a trip, so only the lane cars are looked at (ADR-0569).
    std::vector<CarSeen> cityCars;
    carsNear(world, Vec2(0, 0), -1, cityCars, CarsListed::OnLane);
    for (const CarSeen& seen : cityCars) {
        if (!seen.moving) continue;
        engine::DangerCar c;
        c.pos = seen.pos;
        const Real hl = seen.heading.length();
        c.fwd = hl > 1e-6 ? seen.heading * (1.0 / hl) : Vec2(0, 1);
        c.vel = c.fwd * seen.speed;
        c.halfW = seen.width * 0.5;
        c.halfL = seen.length * 0.5;
        cars.push_back(c);
    }
    // Every person (other walkers + the on-foot player) for 360° SEPARATION —
    // spatial awareness beyond the planner's forward cone, so a body squeezes
    // AROUND a neighbour instead of clumping against it or brushing the player.
    std::vector<Vec2> people;
    std::vector<Entity> peopleOwner;
    world.each<Transform, CharacterController>([&](Entity e, Transform& t, CharacterController&) {
        people.push_back(Vec2(t.position.x, t.position.z));
        peopleOwner.push_back(e);
    });
    // the player, and the walker nearest it (the `knock` socket verb's victim)
    Vec2 playerXZ(1e30, 1e30);
    world.each<Transform, engine::ControlledBy>([&](Entity, Transform& t, engine::ControlledBy&) {
        playerXZ = Vec2(t.position.x, t.position.z);
    });
    Entity nearestToPlayer;
    Real nearestToPlayerD = 1e30;
    int nearestAgent = -1;
    for (const Walker& w : walkers_) {
        const Transform* t = w.posed ? nullptr : world.get<Transform>(w.entity);
        if (!t && !(w.posed && w.drawnValid)) continue;
        const Vec2 at = t ? Vec2(t->position.x, t->position.z) : w.drawnLast;   // (a posed walker: where it was drawn)
        const Real d = (at - playerXZ).length();
        if (d < nearestToPlayerD) { nearestToPlayerD = d; nearestToPlayer = w.entity; nearestAgent = w.agentId; }
    }
    // (`knock` on one with no capsule: it is given one at the next tick, and thrown once it has it, ADR-0528)
    if (knockPending_) knockAgent_ = nearestAgent;
    bool thrownNearest = false;
    // THE THROWN GET UP where they landed: the capsule stood over the torso, the walk resumed
    for (const WalkerRagdolls::Up& up : ragdolls_.step(world, pw, dt))
        for (Walker& w : walkers_)
            if (w.agentId == up.owner) {
                if (CharacterController* c = world.get<CharacterController>(w.entity)) {
                    Vec3 stand = up.torso + Vec3(0, kCapsuleHalf + kCapsuleRadius, 0);
                    PhysicsWorld::RayHit g;
                    if (pw.castRayHit(up.torso + Vec3(0, 1.0, 0), Vec3(0, -3.0, 0), g))
                        stand = Vec3(up.torso.x, g.point.y + kCapsuleHalf + kCapsuleRadius + 0.05, up.torso.z);
                    pw.setCharacterPosition(c->characterId, stand);
                }
                w.knock.timer = 0;
                break;
            }

    std::vector<CityRenderSystem::ExternalAgentPose> widgetPoses;
    widgetPoses.reserve(walkers_.size());
    // THE BOARDS (a child skating round the block): made once, refilled below from the walkers riding one
    engine::InstanceGroup* boards[2] = {nullptr, nullptr};
    for (int k = 0; k < 2; ++k) {
        if (!boardGroups_[k].valid()) {
            boardGroups_[k] = world.create();
            engine::InstanceGroup bg;
            bg.mesh = ctx.assets.acquireMesh(k == 0 ? engine::buildSkateboard() : engine::buildScooter(),
                                             k == 0 ? "citywalk:skateboard" : "citywalk:scooter");
            bg.material.albedo = Vec3(1, 1, 1);
            bg.material.roughness = 0.6f;
            bg.renderLayer = engine::LayerSim;
            bg.drawClass = engine::DrawClass::SimBody;
            bg.boundsRadius = 1e7;   // (a handful of boards anywhere near the player: never culled as a group)
            world.add<engine::InstanceGroup>(boardGroups_[k], bg);
        }
    }
    for (int k = 0; k < 2; ++k) {   // (after both are made: adding one may move the other)
        boards[k] = world.get<engine::InstanceGroup>(boardGroups_[k]);
        if (boards[k]) boards[k]->transforms.clear();
    }

    moves_.clear();
    for (Walker& w : walkers_) {
        w.onCrowd = false;
        // HOW WET THEY ARE (ADR-0616): the person's one value, on the body drawn for them
        if (w.agentId >= 0 && w.agentId < static_cast<int>(sim.agents().size()))
            if (Renderable* r = world.get<Renderable>(w.entity)) r->instanceWet = sim.agents()[static_cast<std::size_t>(w.agentId)].wet;
        // A POSED WALKER (ADR-0528): its record written on a tick; between ticks only its pose for the widgets. It gets an
        // entity when it needs one: on a seat or the grass, on a board, in the player's hands (or the GPU crowd off).
        if (w.posed && w.agentId >= 0 && w.agentId < static_cast<int>(sim.agents().size())) {
            const Agent& pg = sim.agents()[static_cast<std::size_t>(w.agentId)];
            CitySim::RestPose prp;
            const bool needsEntity = !posedOn_ || (simTicked && (sim.restPose(w.agentId, prp) ||
                                                                 sim.rideOf(w.agentId) != Ride::None || pg.playerControlled));
            if (!needsEntity) {
                if (simTicked) {
                    const Real wholeDt = w.sinceWhole + dt;
                    w.sinceWhole = 0;
                    writePosed(w, ctx.assets, wholeDt, dt, widgetPoses);
                } else {
                    w.sinceWhole += dt;
                    Vec2 hd;
                    const Vec2 dp = city_.drawnAgentPos(w.agentId, &hd);
                    widgetPoses.push_back(CityRenderSystem::ExternalAgentPose{w.agentId, dp, w.facing, pg.pos, -1});
                }
                continue;
            }
            makeEntity(w, world, ctx.assets);
        }
        if (!world.alive(w.entity)) continue;
        CharacterController* cc = world.get<CharacterController>(w.entity);
        Transform* t = world.get<Transform>(w.entity);
        if (!t) continue;
        if (w.agentId < 0 || w.agentId >= static_cast<int>(sim.agents().size())) continue;
        const Agent& g = sim.agents()[w.agentId];
        // BETWEEN THE SIM'S TICKS (ADR-0526): one with no capsule is slid along its plan; with one, a whole step (the
        // player meets capsules within bodyRadius_ at the engine's 60 Hz)
        if (!simTicked && (!cc || cc->characterId == engine::INVALID_CHARACTER) && lightStep(w, world, *t, dt, widgetPoses))
            continue;
        const Real wholeDt = w.sinceWhole + dt;   // (the seconds this whole step poses: its walk cycle and its watchdog)
        w.sinceWhole = 0;

        // SITTING (the furniture library, M5): the walker is drawn seated on its bench or chair -- hip on the seat,
        // facing out -- and its capsule parks inside the seat, out of everyone's way, until it gets up.
        // ...and on the grass (a picnic), or lying on it (in the sun): the same, on the ground under it
        CitySim::RestPose rp;
        bool restNow = sim.restPose(w.agentId, rp);
        // A BODY sits down only once it has got there: its plan reaches the seat first, and drawing it on the seat
        // at once snapped it the last metres (the watchdog: body -> resting at 40-170 m/s). Until then it walks on.
        if (restNow && cc && cc->characterId != engine::INVALID_CHARACTER) {
            const Vec3 bp = pw.characterPosition(cc->characterId);
            if ((Vec2(bp.x, bp.z) - rp.pos).length() > 0.6 && w.drawnPath == 2) restNow = false;
        }
        if (restNow) {
            city_.simMutable().clearAgentTether(w.agentId);
            const Real gy = rp.kind == CitySim::RestPose::Kind::Seat ? rp.hip - 0.45 : floorOf(w, rp.pos);
            if (cc && cc->characterId != engine::INVALID_CHARACTER)
                pw.setCharacterPosition(cc->characterId, Vec3(rp.pos.x, gy + kCapsuleHalf + kCapsuleRadius, rp.pos.y));
            const Quat yaw = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(rp.face.x, rp.face.y));
            engine::MeshHandle mesh;
            const Real s = sim.bodyScale(w.agentId);   // (how tall: about the hip on a seat, else the ground)
            t->scale = Vec3(s, s, s);
            // (the kit person the walker is, at rest: keyed by outfit and body type, like its walking poses)
            const int body = bodyKindOf(sim, w.agentId);
            if (rp.kind == CitySim::RestPose::Kind::Seat) {
                const int key = w.outfit * 3 + body;
                auto it = seatedMeshes_.find(key);
                if (it == seatedMeshes_.end())
                    it = seatedMeshes_.emplace(key, ctx.assets.acquireMesh(buildSeatedPersonMesh(w.outfit, body),
                                                                           "citywalk:seated" + std::to_string(key))).first;
                mesh = it->second;
                t->position = Vec3(rp.pos.x, rp.hip, rp.pos.y);
                t->orientation = yaw;
            } else if (rp.kind == CitySim::RestPose::Kind::SitGround) {
                const int key = w.outfit * 3 + body;
                auto it = groundSitMeshes_.find(key);
                if (it == groundSitMeshes_.end())
                    it = groundSitMeshes_.emplace(key, ctx.assets.acquireMesh(buildGroundSittingPersonMesh(w.outfit, body),
                                                                              "citywalk:groundsit" + std::to_string(key))).first;
                mesh = it->second;
                t->position = Vec3(rp.pos.x, gy + kGroundSitHip * s, rp.pos.y);
                t->orientation = yaw;
            } else {   // lying on its back, feet the way it faces, in the pose the crowd draws it in (by its agent)
                const int v = w.agentId % engine::kLiePoses, key = (w.outfit * engine::kLiePoses + v) * 3 + body;
                auto it = lieMeshes_.find(key);
                if (it == lieMeshes_.end())
                    it = lieMeshes_.emplace(key, ctx.assets.acquireMesh(buildLyingPersonMesh(w.outfit, v, body),
                                                                        "citywalk:lie" + std::to_string(key))).first;
                mesh = it->second;
                t->position = Vec3(rp.pos.x, (rp.raised ? rp.hip : gy) + kLieHalfDepth * s, rp.pos.y);
                t->orientation = yaw * Quat::fromAxisAngle(Vec3(1, 0, 0), -engine::PI * 0.5);
            }
            wearMesh(world, w, mesh);
            w.facing = rp.face;
            if (PrevTransform* pt = world.get<PrevTransform>(w.entity)) pt->value = *t;
            w.haveLast = false;
            watchDrawn(w, Vec2(t->position.x, t->position.z), 0, wholeDt, sim);
            continue;
        }

        // BODYLESS (outside the physical budget): no capsule to step, nothing
        // to separate, nobody to knock down. Just wear the ghost's pose and
        // keep walking — visually identical, and the entire expensive tail of
        // this loop is skipped.
        // ...and with the GPU crowd, it is a posed record from this tick (ADR-0528): no entity to pose (one riding a board,
        // or in the player's hands, keeps its own)
        if (!cc && posedOn_ && simTicked && sim.rideOf(w.agentId) == Ride::None && !g.playerControlled) {
            dropEntity(w, world);
            writePosed(w, ctx.assets, wholeDt, dt, widgetPoses);
            continue;
        }
        if (!cc || cc->characterId == engine::INVALID_CHARACTER) {
            // NO BODY, NO LEASH. The tether is fed only from down in the
            // physical path below, so a walker that loses its capsule to the
            // body budget keeps the last anchor it was given — and the moment
            // its plan walks more than the lead from that dead point, the
            // stepper stops advancing it. It then stands at exactly `lead`
            // metres for the rest of the day, animating, with everyone behind
            // it queued at minGap. That is what "a bunch of guys stuck on a
            // fence" actually was: not the fence, the budget.
            city_.simMutable().clearAgentTether(w.agentId);
            Vec2 hd;
            Vec2 dp = city_.drawnAgentPos(w.agentId, &hd);   // through the tick, not hopping at it
            // A BODY JUST GIVEN UP (the nearest-bodies budget): it was a metre or two behind its plan; ease that away
            // over half a second instead of jumping to the plan (the watchdog: body -> posed at ~90 m/s)
            if (w.drawnPath == 2 && w.drawnValid) w.handoff = w.drawnLast - dp;
            if (w.drawnPath != 2 && w.drawnPath != 1) w.handoff = Vec2(0, 0);
            {
                const Real L = w.handoff.length(), ease = 3.0 * dt;
                w.handoff = L > ease ? w.handoff * ((L - ease) / L) : Vec2(0, 0);
                dp = dp + w.handoff;
            }
            // The renderer draws between the last step's pose and this one (PrevTransform), as for a body below: left
            // alone, the last step's pose stayed the one the walker spawned with -- a fixed height near the world's
            // zero, where it was made -- and a walker posed from the plan was drawn somewhere on the line from there,
            // under the pavement (the trip lab's followed person, walking away from the player, was never seen).
            if (PrevTransform* pt = world.get<PrevTransform>(w.entity)) pt->value = *t;
            t->position = Vec3(dp.x, floorOf(w, dp) + kCapsuleHalf + kCapsuleRadius, dp.y);
            if (g.speed > 0.05) w.facing = hd;
            else turnFacing(w.facing, g, wholeDt);
            t->orientation = Quat::fromAxisAngle(
                Vec3(0, 1, 0), std::atan2(w.facing.x, w.facing.y));
            animateWalker(WalkerAnim{w.anim, w.stride, w.stillFor, w.agentId}, g.speed, wholeDt, sim);
            w.onCrowd = posedOn_;   // (drawn by the GPU crowd from a step record, ADR-0691)
            wearMesh(world, w, posedOn_ ? engine::MeshHandle{} : cpuPoseMesh(ctx.assets, w.outfit, bodyKindOf(sim, w.agentId), w.anim));
            watchDrawn(w, Vec2(t->position.x, t->position.z), 1, wholeDt, sim);
            // ...and where it is DRAWN is where it is: the spectate camera follows it there (a walker past the body
            // radius was a pose nobody reported, so a followed person walking away from the player lost the camera)
            widgetPoses.push_back(CityRenderSystem::ExternalAgentPose{w.agentId, dp, w.facing, g.pos, -1});
            continue;
        }

        Vec3 pos = pw.characterPosition(cc->characterId);
        // (a walker knocked to NaN by a body gone bad: back where the sim has it, and never thrown from there -- a
        // ragdoll made at NaN hung Jolt's joint solver)
        if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z)) {
            const Vec2 sp = sim.agents()[static_cast<std::size_t>(w.agentId)].pos;
            pos = Vec3(sp.x, city_.floorAt(w.agentId, sp.x, sp.y) + kCapsuleHalf + kCapsuleRadius, sp.y);
            pw.setCharacterPosition(cc->characterId, pos);
            LOG_WARN << "[walkers] agent " << w.agentId << " was not finite: put back at " << sp.x << " " << sp.y;
        }
        Vec2 posXZ(pos.x, pos.z);

        // Knockdown: a vehicle moving through the walker's body floors it -- thrown away from the car as a
        // ragdoll of its ten blocks (walker_ragdolls.h), up again where it lands. A hit while already down
        // throws it again.
        // (`knock` on the socket throws the walker nearest the player, for trying it without a car)
        const bool knockNearest = knockPending_;
        for (std::size_t c = 0; c < cars.size() + (knockNearest ? 1 : 0); ++c) {
            Vec2 from;
            Real speed;
            if (c < cars.size()) {
                // the car's box reaching the walker's body (its radius and a hand's width)
                from = cars[c].pos;
                speed = cars[c].vel.length();
                if (speed <= dodgeTuning.knockSpeed || !engine::insideFootprint(cars[c], posXZ, kCapsuleRadius + 0.15)) continue;
            } else {
                if (w.entity != nearestToPlayer) continue;
                from = playerXZ;
                speed = 9.0;
                LOG_INFO << "[walkers] knocked agent " << w.agentId << " at (" << posXZ.x << ", " << posXZ.y << "), "
                         << nearestToPlayerD << " m from the player";
            }
            Vec2 away = posXZ - from;
            away = away.length() > 1e-3 ? away * (1.0 / away.length()) : w.facing;
            // (hit by a moving car: thrown on the way it was going, and out to the side it was hit on)
            if (c < cars.size() && cars[c].vel.length() > 1e-3) {
                const Vec2 dir = cars[c].vel * (1.0 / cars[c].vel.length());
                const Vec2 across(dir.y, -dir.x);
                Vec2 t = dir + across * (dot(posXZ - from, across) >= 0 ? 0.6 : -0.6);
                away = t * (1.0 / t.length());
            }
            // (a car's speed as physics reports it: a body that exploded reports hundreds of metres a second, and a
            // ragdoll thrown at that went to NaN and hung Jolt's joint solver -- no car here throws faster than this)
            if (!std::isfinite(speed)) continue;
            speed = std::min(speed, dodgeTuning.throwCap);
            const Vec3 throwV(away.x * speed * 0.8, 2.0 + 0.15 * speed, away.y * speed * 0.8);
            if (ragdolls_.knock(world, ctx.assets, pw, w.agentId, pos, w.facing,
                                (kCapsuleHalf + kCapsuleRadius) / engine::BlockBody::kHalfHeight, w.outfit, throwV) >= 0) {
                ++knocks_;
                thrownNearest = thrownNearest || c >= cars.size();
            }
            w.knock.knock();
            break;
        }
        if (ragdolls_.down(w.agentId)) w.knock.timer = std::max(w.knock.timer, Real(0.5));   // down while limp
        bool down = w.knock.update(dt);

        // Body speed BEFORE this tick's move (the blocked watchdog's input).
        Vec3 velBefore = pw.characterVelocity(cc->characterId);
        Real hBefore = std::sqrt(velBefore.x * velBefore.x + velBefore.z * velBefore.z);

        // Walk toward the ghost's planned spot (station control, walker-simple):
        // speed grows with the distance behind the plan, capped at a brisk jog;
        // settles at a standoff. Plus 360° SEPARATION from nearby people — the
        // spatial awareness a forward cone lacks — so a walker squeezes around a
        // neighbour or the player instead of pressing into them.
        // Down (knocked): no intent. Backing off (blocked): stand still and let
        // the think cadence + tethered plan re-route before trying again.
        Vec3 desired;
        bool backingOff = w.backoff > 0;
        if (backingOff) w.backoff -= dt;
        // GETTING OUT OF THE WAY (ADR-0355): the nearest car coming at this walker, noticed after their own reaction
        // time -- then a sprint (or a dive) straight out of its path, or, for a few, frozen to the spot
        bool dodging = false;
        if (!down) {
            engine::Threat worst;
            for (const engine::DangerCar& c : cars) {
                const engine::Threat t = engine::assessThreat(c, posXZ, dodgeTuning);
                if (t.coming && (!worst.coming || t.ttc < worst.ttc)) worst = t;
            }
            Vec2 dv;
            if (engine::stepDodge(w.dodge, engine::dodgeTraits(static_cast<uint32_t>(w.agentId) + 77u, dodgeTuning), worst, dt, dv,
                                  dodgeTuning)) {
                if (w.dodge.left > 0 && w.dodge.dodges > w.dodgesSeen) { w.dodgesSeen = w.dodge.dodges; ++dodges_; }
                desired = Vec3(dv.x, 0, dv.y);
                dodging = true;
            }
        }
        if (!down && !backingOff && !dodging) {
            Vec2 steer(0, 0);
            Vec2 to(g.pos.x - posXZ.x, g.pos.y - posXZ.y);
            Real d = to.length();
            // (on a board the body keeps up with its ride: the ceiling scales with the pace)
            const Real walkMax = kWalkMax * std::max(Real(1), sim.ridePace(g));
            if (d > kWalkStandoff) {
                Real speed = std::min(walkMax, kWalkGain * (d - kWalkStandoff));
                steer = Vec2(to.x / d * speed, to.y / d * speed);
            }
            for (std::size_t p = 0; p < people.size(); ++p) {
                if (peopleOwner[p] == w.entity) continue;
                Vec2 away = posXZ - people[p];
                Real ad = away.length();
                if (ad > 1e-4 && ad < kPersonalSpace) {
                    Real push = kSeparationGain * (kPersonalSpace - ad) / kPersonalSpace;
                    steer = steer + away * (push / ad);
                }
            }
            Real sl = steer.length();
            if (sl > walkMax) steer = steer * (walkMax / sl);
            desired = Vec3(steer.x, 0, steer.y);
            // Wants to walk but the body is pinned (crowd, parked car, wall):
            // stop trying for a beat — a standing person reads as "waiting", a
            // pinned person shoving reads as broken.
            Real commanded = std::sqrt(desired.x * desired.x + desired.z * desired.z);
            if (w.blocked.update(commanded, hBefore, dt)) {
                w.backoff = kBackoffTime;
                desired = Vec3();
            }
        }
        // (the move itself waits for the phase below, with everyone else's: this walker's place among the widgets is kept)
        CapsuleMove m;
        m.walker = static_cast<std::size_t>(&w - walkers_.data());
        m.character = cc->characterId;
        m.desired = desired;
        m.from = pos;
        m.down = down;
        m.widget = widgetPoses.size();
        moves_.push_back(m);
        widgetPoses.push_back(CityRenderSystem::ExternalAgentPose{w.agentId, posXZ, w.facing, g.pos, -1});
    }

    // THE CAPSULES MOVED, a phase on the job pool (ADR-0562, sim_phase.h). Each walker's capsule slides through the
    // world on its own: a capsule meets only the fixed world and the bodies that move (no character meets another), and
    // nothing adds, removes or moves a body meanwhile. One with a dynamic body near it (a ragdoll's block, a crate, the
    // player's car) would push it -- an impulse added from two threads in either order -- so it is moved after the phase,
    // in walker order, as before.
    engine::sim_phase::decide(static_cast<int>(moves_.size()), [&](int i) {
        CapsuleMove& m = moves_[static_cast<std::size_t>(i)];
        const Vec3 v = pw.characterVelocity(m.character);
        const Real reach = 1.0 + (v.length() + m.desired.length()) * dt;   // (its step up and down, and its slide)
        m.after = pw.dynamicBodyNear(m.from, Vec3(kCapsuleRadius + reach, kCapsuleHalf + kCapsuleRadius + reach, kCapsuleRadius + reach));
        if (!m.after) pw.moveCharacter(m.character, m.desired, dt);   // zero intent still settles
    });
    for (const CapsuleMove& m : moves_)
        if (m.after) {
            pw.moveCharacter(m.character, m.desired, dt);
            ++movedAfter_;
        }
    // ...and what each walker makes of where it got to, in walker order
    for (const CapsuleMove& m : moves_) {
        Walker& w = walkers_[m.walker];
        CharacterController* cc = world.get<CharacterController>(w.entity);
        Transform* t = world.get<Transform>(w.entity);
        const Agent& g = sim.agents()[static_cast<std::size_t>(w.agentId)];
        const bool down = m.down;
        const Vec2 before(m.from.x, m.from.z);
        Vec3 pos = pw.characterPosition(cc->characterId);
        Vec2 posXZ(pos.x, pos.z);
        // JITTER TELEMETRY (`walkers?`; Glenn, 2026-10-02: "npcs jittering about at superspeed"): the body's real
        // speed this step, and whether it reversed against the last one -- a twitching body flips every step.
        {
            const Vec2 v = (posXZ - before) * (1.0 / std::max(dt, Real(1e-6)));
            const Real sp = v.length();
            if (sp > tel_.maxSpeed) { tel_.maxSpeed = sp; tel_.maxAt = posXZ; tel_.maxAgent = w.agentId; }
            if (w.haveLast && sp > 0.8 && w.lastStep.length() > 0.8 && dot(v, w.lastStep) < 0) {
                ++tel_.reversals;
                tel_.revAt = posXZ;
            }
            w.lastStep = v;
            w.haveLast = true;
            ++tel_.steps;
        }

        // Face the actual travel direction once really moving; held still by the sim (a group's place), the way it
        // holds it, whatever the capsule is nudged by (the ring's neighbours shoving it turned it every which way)
        Vec3 vel = pw.characterVelocity(cc->characterId);
        Real hSpeed = std::sqrt(vel.x * vel.x + vel.z * vel.z);
        if (g.speed <= 0.05 && !down) turnFacing(w.facing, g, dt);
        else if (hSpeed > kFaceSpeed) w.facing = Vec2(vel.x / hSpeed, vel.z / hSpeed);

        // WALK CYCLE: the stride phase advances with the body's REAL speed, so
        // the legs move exactly as fast as the ground goes by — a held body
        // stands (pose 0), a knocked-down one keeps whatever it fell in.
        const Ride ride = sim.rideOf(w.agentId);   // on a board: standing on it, rolling
        // (ADR-0691: on its feet, drawn by the GPU crowd from a step record; knocked down, the pose it fell in on the CPU)
        if (!down) {
            if (ride != Ride::None) standWalker(w.anim, w.agentId, sim, dt);
            else animateWalker(WalkerAnim{w.anim, w.stride, w.stillFor, w.agentId}, hSpeed, dt, sim);
        }
        w.onCrowd = posedOn_ && !down && !ragdolls_.down(w.agentId);
        wearMesh(world, w, w.onCrowd ? engine::MeshHandle{} : cpuPoseMesh(ctx.assets, w.outfit, bodyKindOf(sim, w.agentId), w.anim));

        // Pose write-back. Standing: the box rides the capsule centre. Down: lay
        // the box flat at shin height, pitched forward over its facing (the
        // capsule itself stays standing — a v1 visual; ragdoll is future work).
        if (PrevTransform* pt = world.get<PrevTransform>(w.entity)) pt->value = *t;
        Real yaw = std::atan2(w.facing.x, w.facing.y);
        Quat yawQ = Quat::fromAxisAngle(Vec3(0, 1, 0), yaw);
        if (ragdolls_.down(w.agentId)) {
            // limp: the ragdoll's blocks are the body; the walker mesh vanishes (scale 0) at its capsule
            t->position = pos;
            t->orientation = yawQ;
            t->scale = Vec3(0, 0, 0);
        } else if (down) {
            t->position = Vec3(pos.x, pos.y - kCapsuleHalf, pos.z);
            t->orientation = yawQ * Quat::fromAxisAngle(Vec3(1, 0, 0), engine::PI * 0.5);
            t->scale = Vec3(1, 1, 1);
        } else {
            // HOW TALL (people.lua band heights by age): the body scaled about its feet, the capsule's foot
            const Real s = sim.bodyScale(w.agentId);
            const Real feet = pos.y - (kCapsuleHalf + kCapsuleRadius);
            const Real deck = ride == Ride::Skateboard ? 0.12 : ride == Ride::Scooter ? 0.09 : 0.0;   // stood on its deck
            t->position = Vec3(pos.x, pos.y - (kCapsuleHalf + kCapsuleRadius) * (1.0 - s) + deck, pos.z);
            t->orientation = yawQ;
            t->scale = Vec3(s, s, s);
            engine::InstanceGroup* bg = ride == Ride::Skateboard ? boards[0] : ride == Ride::Scooter ? boards[1] : nullptr;
            if (bg) bg->transforms.push_back(engine::Mat4::translate(pos.x, feet, pos.z) * engine::Mat4::rotateY(yaw));
        }

        // THE LEASH NEEDS A WAY OUT. The tether holds the plan back until the
        // body catches up (ADR-0062), which is right until the body CANNOT
        // catch up: wedged on a guardrail, the two deadlock for ever — the
        // ghost is not stepped because it leads, the body cannot move because
        // it is stuck, and neither side ever yields. Measured on metro: the
        // same agent at the same coordinates held at anchorDist 5.0 against a
        // 5.0 m lead in two runs forty minutes apart, with a queue of walkers
        // stacked behind it, and Glenn watching three of them walk into a
        // fence. After kTetherGiveUp seconds of no progress the PLAN wins and
        // the body is moved to it. A visible step is less bad than a person who
        // stands in the road for the rest of the day.
        const Real lead = std::sqrt((g.pos.x - posXZ.x) * (g.pos.x - posXZ.x) +
                                    (g.pos.y - posXZ.y) * (g.pos.y - posXZ.y));
        // Held means NOT CLOSING, not "not moving". A body wedged against a
        // barrier keeps sliding along it at a few cm/s, so a speed test never
        // fires: measured zero unwedges across a whole session while walkers
        // stood at a fence in plain sight. What matters is whether the gap to
        // its own plan is coming down.
        if (!down && lead > kTetherLead &&
            (w.lastLead < 0 || lead > w.lastLead - kClosingRate * dt)) {
            w.heldFor += dt;
            if (w.heldFor >= kTetherGiveUp) {
                pw.setCharacterPosition(
                    cc->characterId,
                    Vec3(g.pos.x,
                         city_.floorAt(w.agentId, g.pos.x, g.pos.y) + kCapsuleHalf +
                             kCapsuleRadius,
                         g.pos.y));
                pos = pw.characterPosition(cc->characterId);
                posXZ = Vec2(pos.x, pos.z);
                t->position = pos;
                w.heldFor = 0;
                w.backoff = 0;
                // Say so, thinly. Each one of these is a place where the
                // pedestrian network runs through something solid, so the
                // positions are the bug report; the thinning keeps a bad level
                // from drowning the log in them.
                if (unwedged_ < 10 || unwedged_ % 100 == 0)
                    LOG_INFO << "[walkers] unwedged agent " << w.agentId << " at "
                             << posXZ.x << "," << posXZ.y << " (total "
                             << (unwedged_ + 1) << ")";
                ++unwedged_;
            }
        } else {
            w.heldFor = 0;
        }
        w.lastLead = lead;
        watchDrawn(w, posXZ, 2, dt, sim);

        // The plan waits for the body (never outruns a blocked/downed walker),
        // and the debug widgets ring the REAL walker.
        city_.simMutable().setAgentTether(w.agentId, posXZ, kTetherLead);
        // Body truth for the debug ring: a downed or blocked walker shows RED
        // whatever its planner ghost believes.
        int stateOverride = (down || w.backoff > 0)
                                ? static_cast<int>(Agent::State::Waiting) : -1;
        widgetPoses[m.widget] = CityRenderSystem::ExternalAgentPose{w.agentId, posXZ, w.facing, g.pos, stateOverride};
    }
    // THE BODIES' STEP RECORDS (ADR-0691): a walker with an entity, drawn by the GPU crowd between its last two step poses
    // (as the entity would be drawn), posed by its clips
    for (Walker& w : walkers_) {
        if (!w.onCrowd || !world.alive(w.entity)) continue;
        const Transform* t = world.get<Transform>(w.entity);
        const PrevTransform* pt = world.get<PrevTransform>(w.entity);
        if (!t || !pt) continue;
        const int body = bodyKindOf(sim, w.agentId);
        engine::Renderer::CrowdPosed rec;
        rec.from[0] = static_cast<float>(pt->value.position.x);
        rec.from[1] = static_cast<float>(pt->value.position.y);
        rec.from[2] = static_cast<float>(pt->value.position.z);
        rec.to[0] = static_cast<float>(t->position.x);
        rec.to[1] = static_cast<float>(t->position.y);
        rec.to[2] = static_cast<float>(t->position.z);
        rec.yawFrom = static_cast<float>(yawOf(pt->value.orientation));
        rec.yawTo = static_cast<float>(yawOf(t->orientation));
        rec.scale = static_cast<float>(t->scale.x);
        rec.kind = nearKind(ctx.assets, w.outfit, body);
        rec.wet = sim.agents()[static_cast<std::size_t>(w.agentId)].wet;
        rec.flags = engine::Renderer::kPosedStep;
        poseRecord(w, body, rec);
        nearCrowd.stepped.push_back(rec);
    }
    ++nearCrowd.steps;
    if (hadStepped || !nearCrowd.stepped.empty()) ++nearCrowd.steppedVersion;
    city_.setExternalPedPoses(std::move(widgetPoses));
    if (simTicked && (posedOn_ || hadPosed)) ++nearCrowd.posedVersion;   // (this tick's records, for the frame's feed)
    // (one throw per request: at once on a walker with a capsule; one with none waits for its capsule, ADR-0528)
    if (knockPending_) {
        knockWaited_ += dt;
        if (thrownNearest || knockWaited_ >= kKnockWait) {
            knockPending_ = false;
            knockWaited_ = 0;
            knockAgent_ = -1;
        }
    }
    answers_.set("knock?", std::to_string(knocks_) + " thrown so far, " + std::to_string(dodges_) + " got out of the way, " +
                               ragdolls_.describe(pw));
}

// The answer to `driver?` and `waiting?` when the level has no driving.
static constexpr const char* kDrivingV2Off = "the driving is off on this level (it runs where the level names citysim.drivingRules)";
// A control reply is one line: the driving library's text, its lines joined by " | ".
static std::string oneLine(std::string text) {
    while (!text.empty() && text.back() == '\n') text.pop_back();
    for (std::size_t at = text.find('\n'); at != std::string::npos; at = text.find('\n', at)) text.replace(at, 1, " | ");
    return text;
}

void CityWalkerSystem::onStart(engine::FrameContext& ctx) {
    onKnock_ = ctx.events.listen<engine::KnockRequest>([this](const engine::KnockRequest&) { knockPending_ = true; });
    for (const char* q : {"walkers?", "knock?", "flicker?", "activities?", "speeders?"})
        answers_.bind(ctx.commands, "CityWalkerSystem", q);
    // `who? <id>` asks about one agent (answered every step from then on); `who?` alone reads the answer.
    if (ctx.commands != nullptr)
        answerWho_ = ctx.commands->bind("who?", "CityWalkerSystem", [this](const engine::ControlCommand& cmd) -> std::string {
            if (!cmd.args.empty()) {
                whoQuery_ = cmd.args[0];
                return "ok staged (poll `who?`)";
            }
            return "ok " + whoResult_;
        });
    // `driver? <car>` / `driver?`: the same for a car in the new driving model; `waiting?` answers at once.
    if (ctx.commands != nullptr) {
        answerDriver_ = ctx.commands->bind("driver?", "CityWalkerSystem", [this](const engine::ControlCommand& cmd) -> std::string {
            if (!cmd.args.empty()) {
                driverQuery_ = cmd.args[0];
                return "ok staged (poll `driver?`)";
            }
            return "ok " + driverResult_;
        });
        answerWaiting_ = ctx.commands->bind("waiting?", "CityWalkerSystem", [this](const engine::ControlCommand&) -> std::string {
            const driving::Driving* d = city_.sim().drivingV2();
            return "ok " + (d ? oneLine(d->describeWaiting(d->waitReport())) : std::string(kDrivingV2Off));
        });
        // `signals? [junction]`: the traffic lights (ADR-0729) -- how many junctions have lights, fixed and actuated; with a
        // junction id, its controller (or its fixed programme) in one line; alone, every lit junction's line
        answerSignals_ = ctx.commands->bind("signals?", "CityWalkerSystem", [this](const engine::ControlCommand& cmd) -> std::string {
            const driving::Driving* d = city_.sim().drivingV2();
            if (!d) return std::string("ok ") + kDrivingV2Off;
            if (!cmd.args.empty()) return "ok " + d->signalLine(static_cast<uint32_t>(std::strtoul(cmd.args[0].c_str(), nullptr, 10)));
            const driving::RightOfWay& row = d->rightOfWay();
            int lit = 0, actuated = 0;
            std::string lines;
            for (uint32_t j = 0; j < row.junctions.size(); ++j) {
                if (!row.junctions[j].running()) continue;
                ++lit;
                actuated += row.junctions[j].actuated ? 1 : 0;
                lines += " | " + d->signalLine(j);
            }
            return "ok " + std::to_string(lit) + " junctions with lights, " + std::to_string(actuated) + " actuated" + lines;
        });
        // `lanegraph?`: the level's road model the sim holds (its people walk and its cars drive on its lane level) -- the
        // load's own line: what it holds, and whether it came from the cache or was built (and how long that took). Every
        // lanes level has one, whether or not it drives (ADR-0480).
        answerLaneGraph_ = ctx.commands->bind("lanegraph?", "CityWalkerSystem", [this](const engine::ControlCommand&) -> std::string {
            return "ok " + city_.sim().roadsReport();
        });
        // `driving?`: the new model's cars at a glance -- placed, moving, standing, trips, cars put down again, routes
        // not found, mean speed, tick cost (city_driving.h)
        answerDriving_ = ctx.commands->bind("driving?", "CityWalkerSystem", [this](const engine::ControlCommand&) -> std::string {
            const driving::Driving* d = city_.sim().drivingV2();
            return "ok " + (d ? city_.sim().drivingHost().describe(*d) : std::string(kDrivingV2Off));
        });
    }
}

void CityWalkerSystem::fixedUpdate(engine::FrameContext& ctx) {
    // WHO IS A WALKER, AND WHO HAS A CAPSULE, is worked out when the sim has ticked (ADR-0526): between its ticks nobody
    // went indoors, came out or moved (the island ticks at 30 Hz, so this ran twice for every once it could change)
    const CitySim& sm0 = city_.sim();
    static const bool everyStep = std::getenv("RT_WALKERS_EVERY_STEP") != nullptr;   // (the A/B switch)
    // THE POSED WALKERS (ADR-0528): where the GPU crowd is on (or a test asks); RT_WALKERS_AS_ENTITIES=1, the A/B switch:
    // every near walker an entity, as before
    static const bool asEntities = std::getenv("RT_WALKERS_AS_ENTITIES") != nullptr;
    posedOn_ = !asEntities && (forcePosed_ || city_.gpuCrowdOn());
    if (everyStep || sm0.tickPeriod() <= 0.0 || sm0.tickedLastStep() || steps_ == 0) spawnWalkers(ctx);
    driveWalkers(ctx);
    // `who? <id>`: one agent's whole state, answered every step while asked (poll `who?`); its drawn body too
    {
        const std::string& q = whoQuery_;
        if (!q.empty()) {
            const int id = std::atoi(q.c_str());
            std::string r = city_.sim().describeAgent(id);
            for (const Walker& w : walkers_)
                if (w.agentId == id) {
                    char b[160];
                    std::snprintf(b, sizeof b, " | drawn at %.1f %.1f as %s", w.drawnLast.x, w.drawnLast.y,
                                  w.drawnPath == 0 ? "resting" : w.drawnPath == 1 ? "posed from the plan" : w.drawnPath == 2 ? "a body"
                                  : w.drawnPath == 3 ? "posed by the GPU crowd" : "?");
                    r += b;
                }
            whoResult_ = q + ": " + r;
        }
    }
    // `driver? <car>`: the car's driver card, answered every step while asked (poll `driver?`)
    if (!driverQuery_.empty()) {
        const driving::Driving* d = city_.sim().drivingV2();
        const driving::CarId id(static_cast<uint32_t>(std::atoi(driverQuery_.c_str())));
        driverResult_ = driverQuery_ + ": " + (d ? oneLine(d->describeCar(id)) : std::string(kDrivingV2Off));
        // (where it is on the map, to look at it: `camera` there)
        if (const driving::Car* car = d && d->roads() ? d->car(id) : nullptr; car && car->path.valid()) {
            const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *car);
            char b[96];
            std::snprintf(b, sizeof b, " | front at %.1f %.1f %.1f", pose.front.x, pose.front.y, pose.front.z);
            driverResult_ += b;
        }
    }
    // The population scan: this step's slice of it (the whole pass spans the 2 s window).
    {
        const CitySim& sm = city_.sim();
        const std::size_t n = sm.agents().size();
        const ActivityCatalog& cat = sm.activityCatalog();
        PopScan& S = scan_;
        if (S.at.size() != cat.defs.size()) {
            S.at.assign(cat.defs.size(), 0); S.going.assign(cat.defs.size(), 0);
            S.nearD.assign(cat.defs.size(), 1e30); S.nearAt.assign(cat.defs.size(), Vec2(0, 0));
        }
        const std::size_t perStep = std::max<std::size_t>(1, n / std::max(1, static_cast<int>(1.9 / ctx.clock.fixedStep())) + 1);
        const std::size_t end = std::min(n, S.next + perStep);
        for (std::size_t i = S.next; i < end; ++i) {
            const Agent& a = sm.agents()[i];
            if (const CitySim::ActivitySpot* sp = sm.usingSpot(static_cast<int>(i))) {
                S.joggers += sp->kind == SpotKind::Jog ? 1 : 0;
                if (sp->kind == SpotKind::Sit || sp->kind == SpotKind::Lie) {   // seatedOn()
                    ++S.seated;
                    const Real d = (sp->pos - sm.tierCenter()).length();
                    if (d < S.seatD) { S.seatD = d; S.seatAt = sp->pos; }
                }
            }
            if (a.moving) {
                if (a.tripActivity >= 0 && a.tripActivity < static_cast<int>(cat.defs.size()))
                    ++S.going[static_cast<std::size_t>(a.tripActivity)];
            } else if (a.atActivity >= 0 && a.atActivity < static_cast<int>(cat.defs.size())) {
                const std::size_t d = static_cast<std::size_t>(a.atActivity);
                ++S.at[d];
                const Real dd = (a.pos - sm.tierCenter()).lengthSquared();
                if (dd < S.nearD[d]) { S.nearD[d] = dd; S.nearAt[d] = a.pos; }
            }
            // ON A WALKWAY (a park's, the quad's, a paseo's: a walk of the road model's walkways, ADR-0475)
            if (!CitySim::onRoute(a) || !sm.roads()) continue;
            const engine::WalkId w = a.route.steps[static_cast<std::size_t>(a.leg)].walk;
            if (w.index >= sm.roads()->laneLevel.walks.size() ||
                sm.roads()->laneLevel.walks[w.index].modelWalkway == engine::kNoIndex)
                continue;
            ++S.onWalks;
            S.studentsOnWalks += sm.isStudent(a) ? 1 : 0;
        }
        S.next = end;
        if (S.next >= n) {   // the pass is done: it becomes what the telemetry reads, and the next one starts
            lastScan_ = std::move(S);
            S = PopScan{};
        }
    }
    // Publish the jitter telemetry every 2 s of sim, then start a fresh window.
    tel_.window += ctx.clock.fixedStep();
    if (tel_.window >= 2.0) {
        const CitySim& sm = city_.sim();
        const PopScan& P = lastScan_;   // seated / footpaths / jogging: the latest whole pass
        const int seated = P.seated, onWalks = P.onWalks, studentsOnWalks = P.studentsOnWalks, joggers = P.joggers;
        const Vec2 seatAt = P.seatAt;
        int playing = 0, games = 0, gathering = 0, signedUp = 0;   // a group's players on its area, and the games on
        for (const CitySim::Session& se : sm.sessions()) {
            if (se.state == CitySim::Session::State::Gathering) { ++gathering; signedUp += static_cast<int>(se.members.size()); }
            if (se.state != CitySim::Session::State::Running) continue;
            ++games;
            for (int m : se.members) playing += sm.agents()[static_cast<std::size_t>(m)].seatPhase == 2 ? 1 : 0;
        }
        int jogBooked = 0;   // runners on their way: jog spots held
        for (const CitySim::ActivitySpot& sp : sm.spots()) jogBooked += sp.kind == SpotKind::Jog && sm.spotBook().holderAt(sp.slot) != engine::SpotBook::kFree ? 1 : 0;
        // (by distance from the player: within the body radius, the near ring, its leaving radius, and beyond -- ADR-0538)
        int byRing[4] = {0, 0, 0, 0};
        if (sm.hasTierCenter())
            for (const Walker& w : walkers_) {
                if (w.agentId < 0 || w.agentId >= static_cast<int>(sm.agents().size())) continue;
                const Real d = (sm.agents()[static_cast<std::size_t>(w.agentId)].pos - sm.tierCenter()).length();
                ++byRing[d <= bodyRadius_ ? 0 : d <= sm.pedPromoteRadius ? 1 : d <= sm.pedDemoteRadius ? 2 : 3];
            }
        // (by what they are doing: walking, on a spot or in a group, or standing -- ADR-0526)
        int walking = 0, onSpot = 0, standing = 0, posedNow = 0, posedNearest = -1;
        Real posedNearestD = 1e30;
        Vec2 posedNearestAt(0, 0);
        for (const Walker& w : walkers_) {
            if (w.agentId < 0 || w.agentId >= static_cast<int>(sm.agents().size())) continue;
            posedNow += w.posed ? 1 : 0;
            if (w.posed && w.drawnValid && sm.hasTierCenter()) {   // (the nearest posed one: where to look for one)
                const Real d = (w.drawnLast - sm.tierCenter()).length();
                if (d < posedNearestD) { posedNearestD = d; posedNearest = w.agentId; posedNearestAt = w.drawnLast; }
            }
            const Agent& a = sm.agents()[static_cast<std::size_t>(w.agentId)];
            if (a.moving) ++walking;
            else if (sm.usingSpot(w.agentId) || a.session >= 0) ++onSpot;
            else ++standing;
        }
        char b[900];
        std::snprintf(b, sizeof b, "walkers %zu (%d within %.0f m, %d to %.0f m, %d to %.0f m, %d beyond; %d walking, %d on a spot or in a group, %d standing; %d posed by the GPU crowd, %zu kinds, the nearest agent %d at %.1f %.1f) max %.1f m/s (agent %d at %.0f %.0f) reversals %ld of %ld steps (last at %.0f %.0f) | capsules moved after the phase, a dynamic body near %llu | seated %d (nearest at %.1f %.1f) | indoors drawn %d | students %d | on walks %d (students %d) | jogging %d (booked %d) | games %d (playing %d) gathering %d (%d coming)",
                      walkers_.size(), byRing[0], bodyRadius_, byRing[1], sm.pedPromoteRadius, byRing[2], sm.pedDemoteRadius,
                      byRing[3], walking, onSpot, standing, posedNow, city_.nearCrowd().kinds.size(), posedNearest, posedNearestAt.x,
                      posedNearestAt.y, tel_.maxSpeed, tel_.maxAgent, tel_.maxAt.x, tel_.maxAt.y, tel_.reversals,
                      tel_.steps, tel_.revAt.x, tel_.revAt.y, static_cast<unsigned long long>(movedAfter_), seated, seatAt.x, seatAt.y, city_.indoorDrawn(), sm.studentCount(),
                      onWalks, studentsOnWalks, joggers, jogBooked, games, playing, gathering, signedUp);
        answers_.set("walkers?", b);
        {   // the flicker watch: the count, the latest few (newest last); old departures forgotten
            std::string f = std::to_string(flickers_) + " flickers (a body gone and back within 1.5 s)";
            for (const std::string& e : flickerLog_) f += " || " + e;
            answers_.set("flicker?", f);
            const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            for (auto it = gone_.begin(); it != gone_.end();) it = now - it->second.at > 2.0 ? gone_.erase(it) : std::next(it);
        }
        // WHAT EVERYONE IS DOING (`activities?`): per activity in the catalog, how many are at it and how many on the
        // way; its groups going and the nearest one to the bubble's centre (where to go and look)
        {
            const ActivityCatalog& cat = sm.activityCatalog();
            std::vector<int> groups(cat.defs.size(), 0);
            const bool scanned = P.at.size() == cat.defs.size();   // false until the first pass finishes
            auto atOf = [&](std::size_t d) { return scanned ? P.at[d] : 0; };
            auto goingOf = [&](std::size_t d) { return scanned ? P.going[d] : 0; };
            for (const CitySim::Session& se : sm.sessions())
                if (se.state != CitySim::Session::State::Dead && se.def >= 0 && se.def < static_cast<int>(cat.defs.size()))
                    ++groups[static_cast<std::size_t>(se.def)];
            std::string out;
            char line[200];
            for (std::size_t d = 0; d < cat.defs.size(); ++d) {
                if (!atOf(d) && !goingOf(d) && !groups[d]) continue;
                std::snprintf(line, sizeof line, "%s%s %d (+%d coming)", out.empty() ? "" : " | ", cat.defs[d].name.c_str(), atOf(d), goingOf(d));
                out += line;
                if (groups[d]) { std::snprintf(line, sizeof line, " %d groups", groups[d]); out += line; }
                if (atOf(d)) { std::snprintf(line, sizeof line, " nearest %.0f %.0f", P.nearAt[d].x, P.nearAt[d].y); out += line; }
            }
            answers_.set("activities?", out.empty() ? "nobody out" : out);
        }
        // THE SPEEDERS (`speeders?`): how many drawn steps went past a sprint, and the latest few, each with the
        // agent's state at that moment and how it was drawn before and after (0 resting, 1 posed from the plan, 2 body)
        {
            std::string out;
            char line[200];
            std::snprintf(line, sizeof line, "%ld steps past 5 m/s since start; sim ticking at 1/%d of its rate (adaptive load)",
                          speedEventCount_, city_.loadMultiplier());
            out += line;
            const std::size_t n = speedEvents_.size();
            for (std::size_t k = n > 6 ? n - 6 : 0; k < n; ++k) {
                const SpeedEvent& e = speedEvents_[k];
                std::snprintf(line, sizeof line, " || %.1f s: %.1f m/s %.1f %.1f -> %.1f %.1f drawn %d->%d: ", e.at, e.speed, e.from.x,
                              e.from.y, e.to.x, e.to.y, e.pathFrom, e.pathTo);
                out += line;
                out += e.state;
            }
            answers_.set("speeders?", out);
        }
        tel_ = Telemetry{};
    }
}

void CityWalkerSystem::onStop(engine::FrameContext& ctx) {
    ragdolls_.clear(ctx.world, physics_.physicsWorld());
    // Tracking only; world/physics teardown reclaims entities + characters (the
    // same no-removal-hook note as the vehicle bridge — fine at level teardown).
    walkers_.clear();
    poseMeshes_.clear();
    seatedMeshes_.clear();
    groundSitMeshes_.clear();
    lieMeshes_.clear();
}

}  // namespace citysim
