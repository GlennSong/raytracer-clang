#ifndef RAYTRACER_APPS_CITYSIM_CITY_WALKERS_H
#define RAYTRACER_APPS_CITYSIM_CITY_WALKERS_H

#include "../../engine/ai/danger_dodge.h"
#include "../../engine/system.h"
#include "../../engine/ai/traffic_sense.h"   // KnockdownTimer
#include "../../engine/systems/physics_system.h"
#include "../../renderer/renderer.h"         // engine::MeshHandle
#include "city_meshes.h"   // KitAnim
#include "city_render.h"
#include "walker_ragdolls.h"
#include "../../engine/control/city_requests.h"
#include "../../engine/control/control_commands.h"

#include <unordered_map>
#include <vector>

namespace citysim {

// Physical pedestrians (ADR-0062) — the walker counterpart of CityVehicleSystem.
// Each CitySim pedestrian agent gets a REAL body: an entity with a kinematic
// character capsule (the same CharacterController + PhysicsWorld::moveCharacter
// mechanism that moves the player), driven each step toward its planner ghost.
// So walkers collide-and-slide off parked cars, poles, kerbs, the player, and
// each other's world — they can be BLOCKED and SHOVED, where the old instanced
// ghosts walked through everything.
//
// Knockdown-and-recover: a fast vehicle passing through a walker's body floors
// it (KnockdownTimer) — it lies flat for a spell, then gets up and walks on.
// The trigger is a proximity + speed test against real vehicle poses (no Jolt
// contact plumbing needed), so the policy is deterministic and tunable.
//
// The ghost tether applies to walkers too: a plan can never outrun its body.
// The render bridge cedes ped ownership (setPedsExternallyOwned) and receives
// each walker's REAL pose for the debug widgets.
//
// Viewer/editor only (needs Jolt via PhysicsSystem), not engine_core. UNVERIFIED
// on device; the knockdown timer and pose plumbing are headless-tested.
class CityWalkerSystem : public engine::System {
public:
    CityWalkerSystem(CityRenderSystem& city, engine::PhysicsSystem& physics)
        : city_(city), physics_(physics) {}

    void onStart(engine::FrameContext& ctx) override;   // hears KnockRequest, answers walkers?/knock?/who?/...
    // The agents that have a walker entity now, in no order (a test's count of the near ring, ADR-0538).
    std::vector<int> walkerAgents() const {
        std::vector<int> out;
        for (const Walker& w : walkers_) out.push_back(w.agentId);
        return out;
    }
    void fixedUpdate(engine::FrameContext& ctx) override;
    void onStop(engine::FrameContext& ctx) override;
    // THE POSED WALKERS (ADR-0528): a near person with no capsule is drawn by the GPU crowd from a record written each
    // sim tick, with no entity, where the renderer has the GPU crowd (RT_WALKERS_AS_ENTITIES=1: an entity each, as
    // before). `force`: records whatever the renderer (a headless test's count). The agents posed now, in no order, and
    // their records, in the same order.
    void forcePosedRecords(bool force) { forcePosed_ = force; }
    // How near the player a walker gets a capsule (140 m; a test's knock on a posed walker sets it nearer)
    void setBodyRadius(engine::Real metres) { bodyRadius_ = metres; }
    const std::vector<int>& posedAgents() const { return posedAgents_; }
    const std::vector<engine::Renderer::CrowdPosed>& posedRecords() const { return city_.nearCrowd().posed; }

private:
    engine::EventBus::Subscription onKnock_;
    bool knockPending_ = false;
    // (`knock` on a walker with no capsule: it is given one at the next tick, then thrown; given up after kKnockWait)
    int knockAgent_ = -1;
    engine::Real knockWaited_ = 0;
    bool forcePosed_ = false, posedOn_ = false;
    std::vector<int> posedAgents_;
    // THE NEAR KINDS (ADR-0691): one a person (outfit x body type), its bind pose skinned on the GPU by each record's
    // clips -- each clip sampled once a body type for the GPU (gpuClip: a clip number and body type -> its index)
    std::unordered_map<int, uint32_t> nearKindOf_;   // outfit * 3 + body -> its near kind
    uint32_t nearKind(engine::AssetManager& assets, int outfit, int body);
    std::unordered_map<int, uint32_t> gpuClipOf_;
    uint32_t gpuClip(int body, int clip);
    engine::ControlAnswers answers_;   // walkers? knock? flicker? activities? speeders?
    std::string whoQuery_, whoResult_ = "none";   // `who? <id>`: asked once, answered every step
    engine::ControlCommands::Binding answerWho_;
    std::string driverQuery_, driverResult_ = "none";   // `driver? <car>`: asked once, answered every step, like who?
    engine::ControlCommands::Binding answerDriver_, answerWaiting_, answerLaneGraph_, answerDriving_, answerSignals_;
    void spawnWalkers(engine::FrameContext& ctx);
    void driveWalkers(engine::FrameContext& ctx);

public:
    // How many times a wedged body has been moved to its own plan (see the
    // deadlock note in driveWalkers). A healthy city leaves this near zero;
    // a climbing count means the pedestrian network runs through something
    // solid, which is a LEVEL bug this only papers over.
    long unwedged() const { return unwedged_; }

private:
    long unwedged_ = 0;
    WalkerRagdolls ragdolls_;   // the few knocked flying right now (walker_ragdolls.h)
    int knocks_ = 0;            // since start, for `walkers?`
    int dodges_ = 0;            // ...and the times someone got out of a car's way (`knock?`)
    struct Telemetry {
        engine::Real maxSpeed = 0;
        engine::Vec2 maxAt{0, 0}, revAt{0, 0};
        int maxAgent = -1;
        long reversals = 0, steps = 0;
        engine::Real window = 0;
    } tel_;
    // THE POPULATION SCAN behind `walkers?` / `activities?`: one pass over every agent, a slice of it each step
    // so the whole pass spans the 2 s window (it was four whole-population loops on one step: a 10 ms hitch on
    // the island every 2 s). `last` is the latest finished pass, what the telemetry publishes.
    struct PopScan {
        std::size_t next = 0;
        int seated = 0, joggers = 0, onWalks = 0, studentsOnWalks = 0;
        engine::Vec2 seatAt{0, 0};
        engine::Real seatD = 1e30;
        std::vector<int> at, going;
        std::vector<engine::Real> nearD;
        std::vector<engine::Vec2> nearAt;
    } scan_, lastScan_;

    struct Walker {
        engine::Entity entity;             // the character-capsule entity
        int agentId = -1;                  // the CitySim ghost that plans for it
        engine::KnockdownTimer knock;      // down-and-recover state
        engine::DodgeState dodge;          // a car coming at it (ADR-0355)
        int dodgesSeen = 0;
        engine::StuckDetector blocked;     // wants to walk, body isn't moving
        engine::Real backoff = 0;          // blocked -> stand still this long
        engine::Vec2 facing{0, 1};         // last real travel direction (render yaw)
        int outfit = 0;                    // deterministic shirt/pants/skin pick
        engine::Real stride = 0;           // walk-cycle phase (advances with speed)
        engine::Real stillFor = 1.0;       // seconds under walking speed (kitStride: stands after kKitStandAfter)
        // WHAT IT PLAYS (ADR-0691): its clip and the one fading out, now and as its last record ended (the next record
        // slides from that to now); `onCrowd` this step: its body drawn by the GPU crowd from a step record
        KitAnim anim, animDrawn;
        bool animDrawnValid = false, onCrowd = false;
        engine::Vec2 lastStep{0, 0};       // last step's horizontal velocity (the jitter telemetry)
        bool haveLast = false;
        engine::Real heldFor = 0;          // seconds its plan has been leashed
                                           // to a body that is not CLOSING on it
        engine::Real lastLead = -1;        // last distance body -> ghost
        engine::Vec2 drawnLast{0, 0};      // where it was DRAWN last step (the speed watchdog)
        bool drawnValid = false;
        int drawnPath = -1;                // how: 0 resting (seat/grass), 1 bodyless (posed from the plan), 2 body
        engine::Vec2 handoff{0, 0};        // a body given up: where it was against its plan, eased away (bodyless)
        // WHAT IT STANDS ON where it stood last asked (ADR-0538): its floor's height at `floorAt`, kept while it stands
        // there (floorOf)
        engine::Vec2 floorAt{0, 0};
        engine::Real floorY = 0;
        bool floorValid = false;
        // ON THE SIM'S TICK (ADR-0526): the seconds since its last whole step, for a walker with no capsule that is
        // posed only when the sim ticks (between ticks it is slid along its plan: lightStep)
        engine::Real sinceWhole = 0;
        // A POSED WALKER (ADR-0528): no entity; drawn by the GPU crowd from its record. Its record's height at the
        // tick's end, the start of the next one's slide.
        bool posed = false;
        engine::Real posedY = 0;
        bool posedYValid = false;
    };
    // BETWEEN THE SIM'S TICKS (ADR-0526): a walker with no capsule, posed from its plan or resting, has nothing new to
    // be posed from -- the sim moves it only when it ticks (30 Hz on the island). It is slid along the tick it is in
    // (CityRenderSystem::drawnAgentPos), at the height and in the pose of its last whole step; false: it needs a whole step.
    bool lightStep(Walker& w, engine::World& world, engine::Transform& t, engine::Real dt,
                   std::vector<CityRenderSystem::ExternalAgentPose>& widgetPoses);
    // THE ENTITY OF A WALKER, made when it needs one (a capsule, a seat, a board, the player's hands), dropped when it
    // is a posed record again (ADR-0528)
    void makeEntity(Walker& w, engine::World& world, engine::AssetManager& assets);
    void dropEntity(Walker& w, engine::World& world);
    // ONE POSED WALKER'S RECORD for this tick: where it was as the tick began and where it is, both ends' heights and
    // headings, its pose (walkPoseIndex, the entities' rule) as one of the near kinds
    void writePosed(Walker& w, engine::AssetManager& assets, engine::Real wholeDt, engine::Real dt,
                    std::vector<CityRenderSystem::ExternalAgentPose>& widgetPoses);
    // THE FLOOR UNDER A WALKER at `p` (CityRenderSystem::floorAt): asked again only when it has moved, and once every
    // kFloorReposeSteps while it stands (staggered by its agent), so ground that streams in under it is found (ADR-0538)
    engine::Real floorOf(Walker& w, engine::Vec2 p);
    uint64_t steps_ = 0;
    // THE SPEED WATCHDOG (`speeders?`; Glenn: "npcs going superspeed across the street ... some way to debug what
    // some agents are doing when they're flickering around the world"): every drawn person, whichever way it is
    // drawn, against how fast a person can go. A step past that is recorded with the agent's whole state.
    struct SpeedEvent {
        double at = 0;          // seconds since start
        int agent = -1;
        engine::Vec2 from, to;
        engine::Real speed = 0;
        int pathFrom = -1, pathTo = -1;
        std::string state;
    };
    std::vector<SpeedEvent> speedEvents_;   // ring, newest last
    long speedEventCount_ = 0;
    double clockSec_ = 0;
    void watchDrawn(Walker& w, engine::Vec2 p, int path, engine::Real dt, const CitySim& sim);

    // PHYSICAL-BODY BUDGET. A walker's Jolt capsule is stepped every tick and
    // separated against every other body, so the per-step cost is
    // O(bodies^2) + O(bodies x moving cars) + one character update each. Tying
    // that to "every pedestrian in the K bubble" gave it no upper bound at all:
    // 280 m of a dense downtown is several hundred to a thousand capsules, and
    // the system went from 0.5 ms to 10+ ms of a 16.7 ms step.
    //
    // The nearest `maxWalkerBodies` walkers (a level knob) get a real capsule;
    // the rest keep their
    // entity, their mesh and their walk cycle and are simply posed from the sim
    // ghost. They look identical — they just cannot be collided with, which at
    // that distance nothing is trying to do. Cost is now a fixed budget instead
    // of a function of how crowded the city happens to be.
    // Scratch for the nearest-first ranking (kept as a member so the per-step
    // pass does not allocate).
    struct BodyRank {
        engine::Real d2;
        uint32_t uid;   // deterministic tiebreak — walker order is churned
        int pos;        // index into walkers_
    };
    std::vector<BodyRank> bodyRank_;
    // Acquire inside this; keep until 1.3x it. The band is what stops a walker
    // on the boundary gaining and losing its capsule every step.
    engine::Real bodyRadius_ = 140.0;

    CityRenderSystem& city_;
    engine::PhysicsSystem& physics_;
    std::vector<Walker> walkers_;
    // A WALKER'S CAPSULE MOVE THIS STEP (ADR-0562): worked out in walker order, carried out on the job pool, then taken
    // up in walker order again
    struct CapsuleMove {
        std::size_t walker = 0;                  // its index in walkers_
        engine::CharacterId character = engine::INVALID_CHARACTER;
        engine::Vec3 desired, from;              // the way it wants to go; where it was
        bool down = false;                       // knocked down: no intent
        bool after = false;                      // a dynamic body near: moved after the phase, on this thread
        std::size_t widget = 0;                  // its place among the debug widgets' poses
    };
    std::vector<CapsuleMove> moves_;
    uint64_t movedAfter_ = 0;                    // capsules moved after the phase, for a dynamic body near (walkers?)
    // Shared pose meshes, acquired lazily per (outfit, pose): the walk cycle is
    // a handful of pre-built limb-swing poses the walkers hop between by phase.
    // (`bodyScale`: how tall the walker is against an adult -- a child's mesh has its head bigger, as a child's is, before
    // the whole body is scaled down)
    // (a person posed on the CPU: what a body wears without the GPU crowd, or knocked down -- a few poses a clip,
    // kKitCpuPoses; by outfit, body type, clip and pose)
    engine::MeshHandle cpuPoseMesh(engine::AssetManager& assets, int outfit, int body, const KitAnim& anim);
    std::unordered_map<uint64_t, engine::MeshHandle> poseMeshes_;
    // the body's mesh (null: none, the GPU crowd draws it)
    void wearMesh(engine::World& world, Walker& w, engine::MeshHandle mesh);
    // its pose on a record: from its last record's to now (ADR-0691)
    void poseRecord(Walker& w, int body, engine::Renderer::CrowdPosed& rec);
    std::unordered_map<int, engine::MeshHandle> seatedMeshes_;   // by outfit and body type: the walker sitting (M5)
    // THE BOARDS under the walkers riding one (activities.lua `ride`): a skateboard group and a scooter group,
    // their transforms rewritten each step
    engine::Entity boardGroups_[2];
    std::unordered_map<int, engine::MeshHandle> groundSitMeshes_;   // by outfit and body type: sitting on the grass
    std::unordered_map<int, engine::MeshHandle> lieMeshes_;         // by outfit, pose and body type: lying in the sun
    std::vector<char> haveWalker_;   // agentId -> has a body (reconcile scratch)
    std::vector<int> haveSet_;       // ...the ids marked (cleared next step, not the whole array)
    // THE FLICKER WATCH (Glenn: "agents flickering into view and then out"): a body removed and given back to the
    // same agent within 1.5 s is a flicker -- counted, with why it went and what it was doing when it came back
    // (`flicker?` on the control channel). Real seconds: what the eye sees.
    struct Gone { double at; const char* why; engine::Vec2 pos; };
    std::unordered_map<int, Gone> gone_;
    long flickers_ = 0;
    std::vector<std::string> flickerLog_;   // the latest few
};

}  // namespace citysim

#endif
