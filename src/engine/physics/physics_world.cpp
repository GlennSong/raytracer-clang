#include "physics_world.h"

#include "jolt_job_adapter.h"
#include "../../log.h"
#include "../../job_system.h"
#include "../clock.h"   // kDefaultFixedStep
#include "../../sim_phase.h"   // a character moved inside a decide (ADR-0562)

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Body/AllowedDOFs.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Physics/SoftBody/SoftBodyContactListener.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Vehicle/MotorcycleController.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <atomic>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <string>

namespace engine {

JPH_SUPPRESS_WARNINGS

namespace {

// Two object layers (and a 1:1 broadphase mapping) is the standard minimal
// setup: static vs moving, so the broadphase never rebuilds the static tree.
// The others are a character's loose parts, apart from the rest of the world: what
// hangs meets NOTHING; what is SOFT meets a LIMB, and a limb nothing else. What is
// soft of somebody who has fallen lies in the world (SOFT_OUT, letSoftMeet).
namespace Layers {
static constexpr JPH::ObjectLayer NON_MOVING = 0;
static constexpr JPH::ObjectLayer MOVING = 1;
static constexpr JPH::ObjectLayer NOTHING = 2;
static constexpr JPH::ObjectLayer SOFT = 3;
static constexpr JPH::ObjectLayer LIMB = 4;
static constexpr JPH::ObjectLayer SOFT_OUT = 5;
static constexpr JPH::ObjectLayer NUM_LAYERS = 6;
}

namespace BroadPhaseLayers {
static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
static constexpr JPH::BroadPhaseLayer MOVING(1);
static constexpr JPH::BroadPhaseLayer APART(2);
static constexpr JPH::uint NUM_LAYERS(3);
}

class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        switch (a) {
            case Layers::NON_MOVING: return b == Layers::MOVING;
            case Layers::MOVING: return b == Layers::NON_MOVING || b == Layers::MOVING;
            case Layers::SOFT: return b == Layers::LIMB;
            case Layers::LIMB: return b == Layers::SOFT;
            // (asked by the soft part alone: SoftContacts has the last word)
            case Layers::SOFT_OUT: return b == Layers::NON_MOVING || b == Layers::MOVING;
            default: return false;
        }
    }
};

class BPLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface {
public:
    BPLayerInterfaceImpl() {
        mapping[Layers::NON_MOVING] = BroadPhaseLayers::NON_MOVING;
        mapping[Layers::MOVING] = BroadPhaseLayers::MOVING;
        for (const JPH::ObjectLayer apart : {Layers::NOTHING, Layers::SOFT, Layers::LIMB, Layers::SOFT_OUT}) mapping[apart] = BroadPhaseLayers::APART;
    }
    JPH::uint GetNumBroadPhaseLayers() const override {
        return BroadPhaseLayers::NUM_LAYERS;
    }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return mapping[layer];
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override {
        return "LAYER";
    }
#endif
private:
    JPH::BroadPhaseLayer mapping[Layers::NUM_LAYERS];
};

class ObjectVsBroadPhaseLayerFilterImpl final
    : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer bp) const override {
        switch (layer) {
            case Layers::NON_MOVING: return bp == BroadPhaseLayers::MOVING;
            case Layers::MOVING: return bp != BroadPhaseLayers::APART;
            case Layers::SOFT:
            case Layers::LIMB: return bp == BroadPhaseLayers::APART;
            case Layers::SOFT_OUT: return bp != BroadPhaseLayers::APART;
            default: return false;
        }
    }
};

void traceImpl(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    char buffer[1024];
    std::vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    std::fprintf(stderr, "[Jolt] %s\n", buffer);
}

// Jolt's allocator/factory/type registration is process-global, so reference-
// count it across PhysicsWorld instances (e.g. across test cases).
int g_globalRefCount = 0;

void globalAcquire() {
    if (g_globalRefCount++ == 0) {
        JPH::RegisterDefaultAllocator();
        JPH::Trace = traceImpl;
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }
}

void globalRelease() {
    if (--g_globalRefCount == 0) {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
}

inline JPH::Vec3 toJolt(const Vec3& v) {
    return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y),
                     static_cast<float>(v.z));
}
inline JPH::RVec3 toJoltR(const Vec3& v) {
    return JPH::RVec3(static_cast<JPH::Real>(v.x), static_cast<JPH::Real>(v.y),
                      static_cast<JPH::Real>(v.z));
}
inline JPH::Quat toJolt(const Quat& q) {
    return JPH::Quat(static_cast<float>(q.x), static_cast<float>(q.y),
                     static_cast<float>(q.z), static_cast<float>(q.w));
}
inline Vec3 fromJolt(JPH::RVec3Arg v) {
    return Vec3(static_cast<Real>(v.GetX()), static_cast<Real>(v.GetY()),
               static_cast<Real>(v.GetZ()));
}
inline Quat fromJolt(JPH::QuatArg q) {
    return Quat(q.GetX(), q.GetY(), q.GetZ(), q.GetW());
}
inline Mat4 fromJolt(const JPH::Mat44& m) {
    Mat4 r;
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            r.m[row][col] = static_cast<Real>(m(static_cast<JPH::uint>(row),
                                                static_cast<JPH::uint>(col)));
    return r;
}

// 65536: island_8_saltwood's load (5918 buildings, lots, road cells, trees, the fleet) filled 10240, and
// the terrain collider under the spawn failed to add for eight fixed steps -- rebuilt on the main thread
// each time (60 ms a step) -- until streaming freed some. A full pool drops ANY body silently.
constexpr JPH::uint MAX_BODIES = 65536;
constexpr JPH::uint MAX_BODY_PAIRS = 10240;
constexpr JPH::uint MAX_CONTACT_CONSTRAINTS = 10240;

}  // namespace

// Records every NEW contact Jolt reports (ADR-0071). OnContactAdded fires on
// physics worker threads during PhysicsSystem::Update, so the buffer is
// mutex-guarded; drain() hands the batch to the main thread after the step.
// Only added contacts are recorded — persisted (resting) contacts don't
// refire, so the stream is edge-triggered impacts, not per-step spam.
class ContactCollector final : public JPH::ContactListener {
public:
    // AN IGNORED PAIR (ADR-0353/0354): a part knocked off a car is born where it was -- inside the car's own box --
    // and a piece knocked loose inside the car that hit it; Jolt pushed the two apart at a hundred metres a second
    // (Glenn: "the doors flew off and the game look like it crashed": the car flung a walker's ragdoll to NaN). The
    // pair touches nothing while their boxes overlap, and for `grace` steps after they last did.
    JPH::ValidateResult OnContactValidate(const JPH::Body& body1, const JPH::Body& body2, JPH::RVec3Arg,
                                          const JPH::CollideShapeResult&) override {
        if (ignoredCount.load(std::memory_order_relaxed) == 0) return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        const uint64_t k = pairKey(body1.GetID().GetIndexAndSequenceNumber(), body2.GetID().GetIndexAndSequenceNumber());
        std::lock_guard<std::mutex> lock(mutex);
        auto it = ignored.find(k);
        if (it == ignored.end()) return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        it->second.seen = true;
        return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
    }
    void ignore(uint32_t a, uint32_t b, int grace) {
        std::lock_guard<std::mutex> lock(mutex);
        ignored[pairKey(a, b)] = {grace, grace, true};
        ignoredCount.store(ignored.size(), std::memory_order_relaxed);
    }
    // after a step: a pair whose boxes did not meet counts down its grace, and is let go at zero
    void ageIgnored() {
        std::lock_guard<std::mutex> lock(mutex);
        for (auto it = ignored.begin(); it != ignored.end();) {
            if (it->second.seen) it->second.left = it->second.grace;
            else if (--it->second.left <= 0) { it = ignored.erase(it); continue; }
            it->second.seen = false;
            ++it;
        }
        ignoredCount.store(ignored.size(), std::memory_order_relaxed);
    }

    void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2,
                        const JPH::ContactManifold& manifold,
                        JPH::ContactSettings& settings) override {
        JPH::RVec3 point = manifold.GetWorldSpaceContactPointOn1(0);
        // Closing speed along the normal at the touch — the impact severity.
        JPH::Vec3 relVel = body2.GetPointVelocity(point) -
                           body1.GetPointVelocity(point);
        ContactEvent event;
        event.bodyA = body1.GetID().GetIndexAndSequenceNumber();
        event.bodyB = body2.GetID().GetIndexAndSequenceNumber();
        event.position = fromJolt(point);
        event.normal = fromJolt(JPH::RVec3(manifold.mWorldSpaceNormal));
        event.approachSpeed = std::fabs(relVel.Dot(manifold.mWorldSpaceNormal));
        std::lock_guard<std::mutex> lock(mutex);
        event.broke = breaks(event.bodyA, event.bodyB, event.approachSpeed);
        if (event.broke) settings.mIsSensor = true;   // the car goes through; the piece is knocked loose
        events.push_back(event);
    }

    // A STILL-TOUCHING pair, only where a watched body (a vehicle's chassis) is one of them: a scrape along a wall,
    // a car leaning on another -- the sparks' and the damage's (ADR-0353)
    void OnContactPersisted(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                            JPH::ContactSettings& settings) override {
        const uint32_t a = body1.GetID().GetIndexAndSequenceNumber(), b = body2.GetID().GetIndexAndSequenceNumber();
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!watched.count(a) && !watched.count(b)) return;
            // (a piece already broken this step stays let through until its owner takes it away)
            if (broken.count(a) || broken.count(b)) { settings.mIsSensor = true; return; }
        }
        JPH::RVec3 point = manifold.GetWorldSpaceContactPointOn1(0);
        JPH::Vec3 relVel = body2.GetPointVelocity(point) - body1.GetPointVelocity(point);
        const JPH::Vec3 n = manifold.mWorldSpaceNormal;
        const JPH::Vec3 slide = relVel - n * relVel.Dot(n);
        ContactEvent event;
        event.bodyA = a;
        event.bodyB = b;
        event.position = fromJolt(point);
        event.normal = fromJolt(JPH::RVec3(n));
        event.approachSpeed = std::fabs(relVel.Dot(n));
        event.persisted = true;
        event.slideSpeed = slide.Length();
        std::lock_guard<std::mutex> lock(mutex);
        events.push_back(event);
    }

    void watch(uint32_t body, bool on) {
        std::lock_guard<std::mutex> lock(mutex);
        if (on) watched.insert(body); else watched.erase(body);
    }
    void setBreakable(uint32_t body, float speed) {
        std::lock_guard<std::mutex> lock(mutex);
        if (speed > 0) breakable[body] = speed; else { breakable.erase(body); broken.erase(body); }
    }
    // (under the lock) a watched body meeting a breakable one hard enough
    bool breaks(uint32_t a, uint32_t b, Real speed) {
        auto at = [&](uint32_t piece, uint32_t other) {
            auto it = breakable.find(piece);
            if (it == breakable.end() || !watched.count(other)) return false;
            if (broken.count(piece)) return true;
            if (speed < it->second) return false;
            broken.insert(piece);
            return true;
        };
        return at(a, b) || at(b, a);
    }

    std::vector<ContactEvent> drain() {
        std::lock_guard<std::mutex> lock(mutex);
        std::vector<ContactEvent> out;
        out.swap(events);
        return out;
    }

private:
    std::mutex mutex;
    std::vector<ContactEvent> events;
    std::unordered_set<uint32_t> watched;
    std::unordered_map<uint32_t, float> breakable;
    std::unordered_set<uint32_t> broken;
    struct Ignored { int grace = 0, left = 0; bool seen = false; };
    static uint64_t pairKey(uint32_t a, uint32_t b) {
        return a < b ? (static_cast<uint64_t>(a) << 32) | b : (static_cast<uint64_t>(b) << 32) | a;
    }
    std::unordered_map<uint64_t, Ignored> ignored;
    std::atomic<std::size_t> ignoredCount{0};
};

// A CHARACTER MOVED INSIDE A DECIDE (ADR-0562, sim_phase.h) pushes no body: an impulse added to one body from two
// threads lands in either order, and a run would follow the threads. The decide's caller moves a character that has a
// dynamic body near it after the phase instead (dynamicBodyNear), so this only holds the line.
struct DecideContacts final : JPH::CharacterContactListener {
    static void hold(JPH::CharacterContactSettings& s) {
        if (engine::sim_phase::deciding()) s.mCanReceiveImpulses = false;
    }
    void OnContactAdded(const JPH::CharacterVirtual*, const JPH::BodyID&, const JPH::SubShapeID&, JPH::RVec3Arg, JPH::Vec3Arg,
                        JPH::CharacterContactSettings& s) override { hold(s); }
    void OnContactPersisted(const JPH::CharacterVirtual*, const JPH::BodyID&, const JPH::SubShapeID&, JPH::RVec3Arg, JPH::Vec3Arg,
                            JPH::CharacterContactSettings& s) override { hold(s); }
};

// A character's move works in its own thread's scratch memory: the world's is one LIFO stack, which two threads
// moving characters at once would tear (ADR-0562).
JPH::TempAllocator& characterScratch() {
    thread_local JPH::TempAllocatorImplWithMallocFallback scratch(1024 * 1024);
    return scratch;
}

struct PhysicsWorld::Impl {
    // Declared before physicsSystem so they outlive it (members destruct in
    // reverse order — physicsSystem references these interfaces).
    JPH::TempAllocatorImpl tempAllocator{10 * 1024 * 1024};
    DecideContacts decideContacts;
    // Either a JoltJobAdapter over our pool, or a JobSystemSingleThreaded; chosen
    // in initialize() once we know whether a pool was supplied.
    std::unique_ptr<JPH::JobSystem> jobSystem;
    BPLayerInterfaceImpl broadPhaseLayers;
    ObjectVsBroadPhaseLayerFilterImpl objectVsBroadPhase;
    ObjectLayerPairFilterImpl objectVsObject;
    ContactCollector contacts;
    JPH::PhysicsSystem physicsSystem;

    // Virtual characters live outside the body simulation, so we own them here.
    // The handle is the index; entries are never compacted (removeCharacter just
    // releases the ref) so existing CharacterIds stay valid.
    struct Character {
        JPH::Ref<JPH::CharacterVirtual> controller;
        float stepHeight = 0.4f;
        // Staged by jumpCharacter, consumed by the next moveCharacter (which
        // owns the vertical axis). 0 = not jumping this step.
        float pendingJump = 0.0f;
        float halfHeight = 0.9f;   // current capsule, for feet-anchored resizes
        float radius = 0.3f;
    };
    std::vector<Character> characters;
    std::vector<JPH::Ref<JPH::Ragdoll>> ragdolls;   // slots kept; a removed one is null
    struct Muscles {
        std::vector<float> strong;                  // per part, N m
        std::vector<float> beyond;                  // per part: how hard all that hangs from its joint is to turn about it (kg m2)
        float weight = 0;                           // kg, of the whole
        JPH::BodyID hand;                           // what carries its first part, driven to where that should be...
        JPH::Ref<JPH::SixDOFConstraint> grip;       // ...and how it pulls; null: nothing does
        Real over = 0;                              // the step it was last told to pull for (s)
    };
    std::unordered_map<RagdollId, Muscles> muscles; // of those that have any
    void letGo(Muscles& of) {
        if (of.grip == nullptr) return;
        physicsSystem.RemoveConstraint(of.grip);
        of.grip = nullptr;
        bodies().RemoveBody(of.hand);
        bodies().DestroyBody(of.hand);
    }
    struct Hanging {
        HangingPart part;
        JPH::BodyID holder, weight;
        JPH::Ref<JPH::Constraint> joint, flat;   // what it hangs by, and what it is stopped by behind it
    };
    std::vector<Hanging> hanging;                   // slots kept; a removed one has no joint
    struct Soft {
        SoftPart part;
        JPH::BodyID body;                           // its points, then for each that springs the place it springs to
        std::vector<Vec3> held;                     // where its points were last held
        std::vector<int> places;                    // the points that spring, in the order of their places
        bool world = false;                         // it meets all that stands still (letSoftMeet)
    };
    std::vector<Soft> soft;                         // slots kept; a removed one has no body
    // What a soft part meets: its body carries its slot
    struct SoftContacts final : JPH::SoftBodyContactListener {
        const std::vector<Soft>& soft;
        explicit SoftContacts(const std::vector<Soft>& all) : soft(all) {}
        JPH::SoftBodyValidateResult OnSoftBodyContactValidate(const JPH::Body& of, const JPH::Body& limb, JPH::SoftBodyContactSettings& how) override {
            const Soft& its = soft[static_cast<size_t>(of.GetUserData())];
            const std::vector<PhysicsBodyId>& meets = its.part.meets;
            how.mInvMassScale2 = how.mInvInertiaScale2 = 0;   // (its points weigh a kilogram each, for the solver's sake)
            const bool does = its.world && limb.IsStatic() ? !limb.IsSensor()
                              : (meets.empty() && !its.world) || std::find(meets.begin(), meets.end(), limb.GetID().GetIndexAndSequenceNumber()) != meets.end();
            return does ? JPH::SoftBodyValidateResult::AcceptContact : JPH::SoftBodyValidateResult::RejectContact;
        }
    } softContacts{soft};
    // Tells the body where all its points are held (`stroke`: they are put there)
    void hold(Soft& soft, const std::vector<Vec3>& held, bool stroke);

    // Wheeled vehicles (ADR-0059). Each owns a VehicleConstraint (also a step
    // listener) over a dynamic chassis body. Slots are never compacted so
    // VehicleIds stay valid; removeVehicle releases the ref and invalidates the id.
    struct Vehicle {
        JPH::Ref<JPH::VehicleConstraint> constraint;
        JPH::BodyID body;
        int wheels = 0;
        // For the yaw assist (VehicleConfig::yawAssist): the last steer
        // input, the steering lock and the wheelbase.
        float steer = 0.0f;
        float maxSteerRad = 0.0f;
        float wheelbase = 2.7f;
        float yawAssist = 0.0f;
        float gripAccel = 9.0f;   // the lateral acceleration the assist lets the car keep (m/s²; set from lateralGrip)
        std::vector<char> diffFront;   // per differential: a front axle's?
        float frontShare = 0.5f;
        float dragArea = 0.0f;         // Cd x A (m^2); > 0 applies quadratic aero drag each step
        float downforce = 0.0f;        // g at 100 km/h (VehicleConfig::downforce)
        float mass = 1500.0f;
        float centerLimitedSlip = 1.4f; // the coupling between axles in 4WD (open in 2WD)
        bool tractionSplit = false;     // VehicleConfig::tractionSplit
        float appliedShare = -1.0f;     // the front share the differentials carry this step
        // drift (ADR-0236)
        float throttle = 0.0f, brake = 0.0f, handBrake = 0.0f;
        bool driftEnabled = false;
        std::vector<char> wheelRear;    // per wheel: behind the middle?
        float rearGrip = 1.0f, frontGrip = 1.0f;   // the tyres' sideways grip scale this step
        bool drifting = false;
        float driftTime = 0.0f, boost = 0.0f, boosting = 0.0f, holdSpeed = 0.0f;
        float slip = 0.0f, lastTravelYaw = 0.0f;
        bool haveTravel = false;
        float driftRearGrip = 0.35f, driftSlipRad = 0.5585f, driftMinSpeed = 11.0f;   // VehicleConfig's drift feel
    };
    std::vector<Vehicle> vehicles;

    JPH::BodyInterface& bodies() { return physicsSystem.GetBodyInterface(); }
    const JPH::BodyInterface& bodies() const {
        return physicsSystem.GetBodyInterface();
    }
};

PhysicsWorld::PhysicsWorld() = default;
PhysicsWorld::~PhysicsWorld() { shutdown(); }

bool PhysicsWorld::initialize(engine::JobSystem* jobSystem) {
    if (impl) return true;
    globalAcquire();   // registers Jolt's allocator, needed before the job pool
    impl = std::make_unique<Impl>();
    // 4x Jolt's sample constant: cMaxPhysicsJobs (2048) sizes a demo scene,
    // and one metro-scale Update's job graph blew through it — the free list
    // came up empty at slot ~2047 and the adapter shipped a wild Job*
    // (the 0x27ff0 crash trio). Slots are ~128 bytes; 8192 is a megabyte of
    // insurance against a corruption class. Exhaustion within ONE Update
    // cannot be waited out (its barrier only releases refs at WaitForJobs),
    // so headroom is the fix and the adapter's retry loop is the backstop
    // for cross-frame transients only.
    constexpr JPH::uint kMaxJobs = JPH::cMaxPhysicsJobs * 4;
    if (jobSystem) {
        impl->jobSystem = std::make_unique<JoltJobAdapter>(
            *jobSystem, kMaxJobs, JPH::cMaxPhysicsBarriers);
    } else {
        impl->jobSystem =
            std::make_unique<JPH::JobSystemSingleThreaded>(kMaxJobs);
    }
    impl->physicsSystem.Init(MAX_BODIES, 0, MAX_BODY_PAIRS, MAX_CONTACT_CONSTRAINTS,
                             impl->broadPhaseLayers, impl->objectVsBroadPhase,
                             impl->objectVsObject);
    impl->physicsSystem.SetContactListener(&impl->contacts);
    impl->physicsSystem.SetSoftBodyContactListener(&impl->softContacts);
    return true;
}

void PhysicsWorld::setBreakable(PhysicsBodyId body, Real speed) {
    if (!impl) return;
    impl->contacts.setBreakable(body, static_cast<float>(speed));
}

std::vector<ContactEvent> PhysicsWorld::drainContactEvents() {
    if (!impl) return {};
    return impl->contacts.drain();
}

void PhysicsWorld::shutdown() {
    if (!impl) return;
    for (std::pair<const RagdollId, Impl::Muscles>& of : impl->muscles) impl->letGo(of.second);
    impl->muscles.clear();
    for (JPH::Ref<JPH::Ragdoll>& r : impl->ragdolls)   // out of the system before their bodies are destroyed
        if (r) r->RemoveFromPhysicsSystem();
    impl->ragdolls.clear();
    for (HangingId id = 0; id < impl->hanging.size(); ++id) removeHanging(id);
    impl.reset();
    globalRelease();
}

namespace {
JPH::EMotionType toMotionType(BodyMotion m) {
    switch (m) {
        case BodyMotion::Static: return JPH::EMotionType::Static;
        case BodyMotion::Kinematic: return JPH::EMotionType::Kinematic;
        default: return JPH::EMotionType::Dynamic;
    }
}
JPH::ObjectLayer toLayer(BodyMotion m) {
    return m == BodyMotion::Static ? Layers::NON_MOVING : Layers::MOVING;
}

PhysicsBodyId createBody(JPH::BodyInterface& bodies, const JPH::Shape* shape,
                         const Vec3& position, const Quat& orientation,
                         BodyMotion motion, Real restitution, Real friction,
                         bool lockRotation = false, bool continuous = false) {
    JPH::BodyCreationSettings settings(shape, toJoltR(position),
                                       toJolt(orientation), toMotionType(motion),
                                       toLayer(motion));
    settings.mRestitution = static_cast<float>(restitution);
    settings.mFriction = static_cast<float>(friction);
    // Continuous collision (linear sweep) for fast movers — keeps the player from
    // tunnelling through thin terrain colliders on a long fall.
    if (continuous)
        settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
    if (lockRotation) {
        settings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX |
                                JPH::EAllowedDOFs::TranslationY |
                                JPH::EAllowedDOFs::TranslationZ;
    }
    JPH::EActivation activation = motion == BodyMotion::Static
                                      ? JPH::EActivation::DontActivate
                                      : JPH::EActivation::Activate;
    JPH::BodyID id = bodies.CreateAndAddBody(settings, activation);
    return id.GetIndexAndSequenceNumber();
}
}  // namespace

PhysicsBodyId PhysicsWorld::addBox(const Vec3& halfExtent, const Vec3& position,
                                   const Quat& orientation, BodyMotion motion,
                                   Real restitution, Real friction,
                                   bool lockRotation, bool continuous) {
    if (!impl) return INVALID_PHYSICS_BODY;
    // (a thin box -- a car's door, its hood -- has a convex radius no more than its thinnest half: Jolt refuses one
    // thinner than its default 5 cm, and the part never got a body)
    const float thinnest = static_cast<float>(std::min({halfExtent.x, halfExtent.y, halfExtent.z}));
    JPH::BoxShapeSettings shapeSettings(toJolt(halfExtent), std::min(JPH::cDefaultConvexRadius, 0.5f * thinnest));
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return INVALID_PHYSICS_BODY;
    return createBody(impl->bodies(), result.Get(), position, orientation, motion,
                      restitution, friction, lockRotation, continuous);
}

PhysicsBodyId PhysicsWorld::addSphere(Real radius, const Vec3& position,
                                      const Quat& orientation, BodyMotion motion,
                                      Real restitution, Real friction,
                                      bool lockRotation) {
    if (!impl) return INVALID_PHYSICS_BODY;
    JPH::SphereShapeSettings shapeSettings(static_cast<float>(radius));
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return INVALID_PHYSICS_BODY;
    return createBody(impl->bodies(), result.Get(), position, orientation, motion,
                      restitution, friction, lockRotation);
}

PhysicsBodyId PhysicsWorld::addCapsule(Real halfHeight, Real radius,
                                        const Vec3& position,
                                        const Quat& orientation, BodyMotion motion,
                                        Real restitution, Real friction,
                                        bool lockRotation, bool continuous) {
    if (!impl) return INVALID_PHYSICS_BODY;
    JPH::CapsuleShapeSettings shapeSettings(static_cast<float>(halfHeight),
                                             static_cast<float>(radius));
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return INVALID_PHYSICS_BODY;
    return createBody(impl->bodies(), result.Get(), position, orientation, motion,
                      restitution, friction, lockRotation, continuous);
}

struct PreparedMeshShape {
    JPH::RefConst<JPH::Shape> shape;
};

std::shared_ptr<const PreparedMeshShape> PhysicsWorld::prepareMeshShape(const std::vector<Vec3>& vertices,
                                                                        const std::vector<uint32_t>& indices) {
    if (vertices.empty() || indices.size() < 3) return nullptr;
    JPH::VertexList verts;
    verts.reserve(vertices.size());
    for (const Vec3& v : vertices)
        verts.push_back(JPH::Float3(static_cast<float>(v.x), static_cast<float>(v.y),
                                    static_cast<float>(v.z)));
    // The engine winds front faces clockwise, but Jolt's one-sided mesh
    // collision follows counter-clockwise winding (its triangle normal is the
    // solid side). Reverse each triangle so the collision face matches the
    // visual outward normal — otherwise bodies fall through from "above".
    JPH::IndexedTriangleList tris;
    tris.reserve(indices.size() / 3);
    for (size_t i = 0; i + 2 < indices.size(); i += 3)
        tris.push_back(JPH::IndexedTriangle(indices[i], indices[i + 2], indices[i + 1], 0));

    JPH::MeshShapeSettings shapeSettings(verts, tris);
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return nullptr;
    auto out = std::make_shared<PreparedMeshShape>();
    out->shape = result.Get();
    return out;
}

PhysicsBodyId PhysicsWorld::addPreparedMesh(const PreparedMeshShape& shape, const Vec3& position, Real friction) {
    if (!impl || !shape.shape) return INVALID_PHYSICS_BODY;
    return createBody(impl->bodies(), shape.shape.GetPtr(), position, Quat::identity(),
                      BodyMotion::Static, 0.0, friction);
}

PhysicsBodyId PhysicsWorld::addMesh(const std::vector<Vec3>& vertices,
                                    const std::vector<uint32_t>& indices,
                                    const Vec3& position, Real friction) {
    if (!impl) return INVALID_PHYSICS_BODY;
    const auto shape = prepareMeshShape(vertices, indices);
    return shape ? addPreparedMesh(*shape, position, friction) : INVALID_PHYSICS_BODY;
}

void PhysicsWorld::removeBody(PhysicsBodyId id) {
    if (!impl || id == INVALID_PHYSICS_BODY) return;
    JPH::BodyID bid(id);
    impl->bodies().RemoveBody(bid);
    impl->bodies().DestroyBody(bid);
}

void PhysicsWorld::setLinearVelocity(PhysicsBodyId id, const Vec3& velocity) {
    if (!impl || id == INVALID_PHYSICS_BODY) return;
    impl->bodies().SetLinearVelocity(JPH::BodyID(id), toJolt(velocity));
}

bool PhysicsWorld::push(const Vec3& from, const Vec3& way, Real across, Real impulse, Real speed) {
    const Real reach = way.length();
    if (!impl || reach <= 0) return false;
    const Vec3 along = way / reach;
    std::vector<SweepHit> met;
    const Vec3 half(across / 2, across / 2, across / 2);
    sweepBoxAll(half, from, Quat(), along * std::max(reach - across / 2, Real(0)), {}, met);
    // (whoever pushes stands at `from` in a capsule of their own, and nobody else's is pushed from outside)
    const std::vector<SweepHit>::const_iterator first = std::find_if(met.begin(), met.end(), [](const SweepHit& h) { return !h.character; });
    if (first == met.end() || impl->bodies().GetMotionType(JPH::BodyID(first->body)) != JPH::EMotionType::Dynamic) return false;
    RayHit wall;   // (the sweep knows nothing of what stands still)
    if (castRayHit(from, first->point - from, wall) && !wall.dynamic) return false;
    // What a blow there has to move: the thing itself, or of somebody's body that part and all that hangs from it
    const JPH::CollisionGroup::GroupID whose = impl->bodies().GetCollisionGroup(JPH::BodyID(first->body)).GetGroupID();
    const JPH::Ragdoll* body = whose < impl->ragdolls.size() ? impl->ragdolls[whose].GetPtr() : nullptr;
    const auto weightOf = [&](JPH::BodyID id) {
        const JPH::BodyLockRead lock(impl->physicsSystem.GetBodyLockInterface(), id);
        return lock.Succeeded() && lock.GetBody().IsDynamic() ? Real(1) / lock.GetBody().GetMotionProperties()->GetInverseMass() : Real(0);
    };
    const auto partOf = [&](PhysicsBodyId id) {
        if (body == nullptr) return -1;
        const JPH::Array<JPH::BodyID>& parts = body->GetBodyIDs();
        const JPH::Array<JPH::BodyID>::const_iterator at = std::find(parts.begin(), parts.end(), JPH::BodyID(id));
        return at == parts.end() ? -1 : static_cast<int>(at - parts.begin());
    };
    const auto moves = [&](PhysicsBodyId id) {
        const int part = partOf(id);
        if (part < 0) return weightOf(JPH::BodyID(id));
        const JPH::Skeleton& skeleton = *body->GetRagdollSettings()->mSkeleton;
        Real all = 0;
        for (int p = 0; p < skeleton.GetJointCount(); ++p) {
            int above = p;
            while (above >= 0 && above != part) above = skeleton.GetJoint(above).mParentJointIndex;
            if (above == part) all += weightOf(body->GetBodyID(p));
        }
        return all;
    };
    // A hand held up in front of a chest is only in the way: of the parts of one body the push meets, the one that moves the most
    // with it takes it. On the half kilo of the hand alone, the blow that floors somebody flung that off at 40 m/s and left them standing.
    std::vector<SweepHit>::const_iterator struck = first;
    Real most = moves(first->body);
    for (std::vector<SweepHit>::const_iterator h = first; h != met.end() && partOf(first->body) >= 0; ++h) {
        if (h->character || partOf(h->body) < 0) continue;
        const Real its = moves(h->body);
        if (its > most) {
            most = its;
            struck = h;
        }
    }
    // Nothing leaves faster than what hits it goes
    const JPH::BodyID hit(struck->body);
    const Real goes = dot(fromJolt(impl->bodies().GetLinearVelocity(hit)), along);
    if (speed > 0) impulse = std::min(impulse, most * std::max(speed - goes, Real(0)));
    impl->bodies().AddImpulse(hit, toJolt(along * impulse), toJoltR(struck->point));
    return true;
}

void PhysicsWorld::setBodyMass(PhysicsBodyId id, Real kg, Real linearDamping, Real angularDamping) {
    if (!impl || id == INVALID_PHYSICS_BODY) return;
    JPH::BodyLockWrite lock(impl->physicsSystem.GetBodyLockInterface(), JPH::BodyID(id));
    if (!lock.Succeeded()) return;
    JPH::Body& body = lock.GetBody();
    JPH::MotionProperties* mp = body.GetMotionPropertiesUnchecked();
    if (!mp || !body.IsDynamic()) return;
    if (kg > 0) mp->ScaleToMass(static_cast<float>(kg));
    if (linearDamping >= 0) mp->SetLinearDamping(static_cast<float>(linearDamping));
    if (angularDamping >= 0) mp->SetAngularDamping(static_cast<float>(angularDamping));
}

Vec3 PhysicsWorld::getLinearVelocity(PhysicsBodyId id) const {
    if (!impl || id == INVALID_PHYSICS_BODY) return Vec3();
    return fromJolt(impl->bodies().GetLinearVelocity(JPH::BodyID(id)));
}

void PhysicsWorld::moveKinematic(PhysicsBodyId id, const Vec3& position,
                                 const Quat& orientation, Real dt) {
    if (!impl || id == INVALID_PHYSICS_BODY || dt <= 0) return;
    impl->bodies().MoveKinematic(JPH::BodyID(id), toJoltR(position),
                                 toJolt(orientation), static_cast<float>(dt));
}

void PhysicsWorld::teleport(PhysicsBodyId id, const Vec3& position,
                            const Quat& orientation) {
    if (!impl || id == INVALID_PHYSICS_BODY) return;
    impl->bodies().SetPositionAndRotation(JPH::BodyID(id), toJoltR(position),
                                          toJolt(orientation),
                                          JPH::EActivation::Activate);
    impl->bodies().SetLinearAndAngularVelocity(JPH::BodyID(id),
                                               JPH::Vec3::sZero(),
                                               JPH::Vec3::sZero());
}

void PhysicsWorld::setBodyMet(PhysicsBodyId id, bool met) {
    if (!impl || id == INVALID_PHYSICS_BODY || impl->bodies().GetMotionType(JPH::BodyID(id)) == JPH::EMotionType::Static) return;
    impl->bodies().SetObjectLayer(JPH::BodyID(id), met ? Layers::MOVING : Layers::NOTHING);
}

Vec3 PhysicsWorld::bodyPosition(PhysicsBodyId id) const {
    if (!impl || id == INVALID_PHYSICS_BODY) return Vec3();
    return fromJolt(impl->bodies().GetPosition(JPH::BodyID(id)));
}

Quat PhysicsWorld::bodyOrientation(PhysicsBodyId id) const {
    if (!impl || id == INVALID_PHYSICS_BODY) return Quat();
    return fromJolt(impl->bodies().GetRotation(JPH::BodyID(id)));
}

Real PhysicsWorld::gravity() const { return impl ? static_cast<Real>(impl->physicsSystem.GetGravity().Length()) : 0; }

void PhysicsWorld::setGravity(const Vec3& gravity) {
    if (impl) impl->physicsSystem.SetGravity(toJolt(gravity));
}

int PhysicsWorld::bodyCount() const {
    return impl ? static_cast<int>(impl->physicsSystem.GetNumBodies()) : 0;
}

CharacterId PhysicsWorld::addCharacter(Real halfHeight, Real radius,
                                       const Vec3& position, Real stepHeight,
                                       Real maxSlopeDegrees) {
    if (!impl) return INVALID_CHARACTER;
    JPH::CapsuleShapeSettings shapeSettings(static_cast<float>(halfHeight),
                                            static_cast<float>(radius));
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return INVALID_CHARACTER;

    JPH::Ref<JPH::CharacterVirtualSettings> settings =
        new JPH::CharacterVirtualSettings();
    settings->mShape = result.Get();
    settings->mMaxSlopeAngle =
        JPH::DegreesToRadians(static_cast<float>(maxSlopeDegrees));
    // Keep the capsule from catching on the inner edges of the baked walk-surface
    // mesh — the curb/sidewalk colliders are stitched triangle strips.
    settings->mEnhancedInternalEdgeRemoval = true;
    // The "feet" plane sits a hair below the capsule's bottom hemisphere, so a
    // contact has to be roughly underneath to count as ground (not a wall).
    settings->mSupportingVolume =
        JPH::Plane(JPH::Vec3::sAxisY(),
                   -static_cast<float>(halfHeight + radius) + 0.05f);

    Impl::Character ch;
    ch.stepHeight = static_cast<float>(stepHeight);
    ch.halfHeight = static_cast<float>(halfHeight);
    ch.radius = static_cast<float>(radius);
    ch.controller = new JPH::CharacterVirtual(settings, toJoltR(position),
                                              JPH::Quat::sIdentity(),
                                              &impl->physicsSystem);
    ch.controller->SetListener(&impl->decideContacts);
    impl->characters.push_back(std::move(ch));
    return static_cast<CharacterId>(impl->characters.size() - 1);
}

void PhysicsWorld::removeCharacter(CharacterId id) {
    if (!impl || id >= impl->characters.size()) return;
    impl->characters[id].controller = nullptr;   // release the ref, keep the slot
}

void PhysicsWorld::moveCharacter(CharacterId id, const Vec3& velocity, Real dt) {
    if (!impl || id >= impl->characters.size()) return;
    JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch) return;

    const JPH::Vec3 up = JPH::Vec3::sAxisY();
    JPH::Vec3 current = ch->GetLinearVelocity();
    JPH::Vec3 desired = toJolt(velocity);
    desired.SetComponent(1, 0.0f);   // horizontal intent only; we own the vertical

    // On flat ground, hold vertical velocity at zero so it doesn't accumulate;
    // otherwise carry it and integrate gravity so the character falls/settles.
    // A jump staged since the last step wins the vertical axis outright — it
    // must survive the on-ground zeroing below, because the character is by
    // definition still on the ground at the instant it launches.
    const float jump = impl->characters[id].pendingJump;
    impl->characters[id].pendingJump = 0.0f;

    // A MOVING floor carries the character (skyscrapers v2 M6: the elevator
    // cab, any kinematic mover): Jolt reports the ground body's velocity at
    // the contact — zero for everything static — and the character must add
    // it itself (CharacterVirtual owns no body). Not for a DYNAMIC body: the
    // character pushes it, inherits the push, pushes harder — a feedback
    // loop on a light crate.
    JPH::Vec3 groundVel = JPH::Vec3::sZero();
    if (ch->GetGroundState() == JPH::CharacterBase::EGroundState::OnGround) {
        const JPH::BodyID gid = ch->GetGroundBodyID();
        if (!gid.IsInvalid() &&
            impl->bodies().GetMotionType(gid) != JPH::EMotionType::Dynamic)
            groundVel = ch->GetGroundVelocity();
    }
    JPH::Vec3 newVel;
    if (jump > 0.0f) {
        newVel = desired + groundVel + up * jump;   // a jump in a cab keeps the cab's speed
    } else if (ch->GetGroundState() == JPH::CharacterBase::EGroundState::OnGround) {
        newVel = desired + groundVel;
    } else {
        newVel = desired + up * current.Dot(up);
    }
    newVel += impl->physicsSystem.GetGravity() * static_cast<float>(dt);
    ch->SetLinearVelocity(newVel);

    JPH::CharacterVirtual::ExtendedUpdateSettings settings;
    settings.mWalkStairsStepUp = up * impl->characters[id].stepHeight;
    // Step down by at least the step-up height so descending a curb keeps the
    // character grounded instead of briefly going airborne each step — but
    // NOT on the step that launches a jump, or the same stick-to-floor that
    // smooths curbs would pull the leap straight back onto the pavement.
    settings.mStickToFloorStepDown =
        jump > 0.0f ? JPH::Vec3::sZero()
                    : -up * std::max(impl->characters[id].stepHeight, 0.5f);

    ch->ExtendedUpdate(static_cast<float>(dt), impl->physicsSystem.GetGravity(),
                       settings,
                       impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(
                           Layers::MOVING),
                       impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING),
                       {}, {}, characterScratch());
}

void PhysicsWorld::moveCharacterFree(CharacterId id, const Vec3& velocity, Real dt) {
    if (!impl || id >= impl->characters.size()) return;
    JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch) return;
    impl->characters[id].pendingJump = 0.0f;   // no jumping off water
    const JPH::Vec3 up = JPH::Vec3::sAxisY();
    ch->SetLinearVelocity(toJolt(velocity));
    JPH::CharacterVirtual::ExtendedUpdateSettings settings;
    settings.mWalkStairsStepUp = up * impl->characters[id].stepHeight;
    settings.mStickToFloorStepDown = JPH::Vec3::sZero();
    ch->ExtendedUpdate(static_cast<float>(dt), JPH::Vec3::sZero(), settings,
                       impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
                       impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING),
                       {}, {}, characterScratch());
}

bool PhysicsWorld::jumpCharacter(CharacterId id, Real speed) {
    if (!impl || id >= impl->characters.size()) return false;
    JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch || speed <= 0.0) return false;
    // Grounded only: the ground state is the whole gate, so no caller has to
    // track "am I allowed to jump" (and none can get it wrong).
    if (ch->GetGroundState() != JPH::CharacterBase::EGroundState::OnGround)
        return false;
    impl->characters[id].pendingJump = static_cast<float>(speed);
    return true;
}

void PhysicsWorld::launchCharacter(CharacterId id, Real upSpeed) {
    if (!impl || id >= impl->characters.size() || upSpeed <= 0.0) return;
    if (!impl->characters[id].controller) return;
    impl->characters[id].pendingJump = static_cast<float>(upSpeed);
}

Vec3 PhysicsWorld::characterGroundNormal(CharacterId id) const {
    if (!impl || id >= impl->characters.size()) return Vec3(0, 1, 0);
    const JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch || ch->GetGroundState() == JPH::CharacterBase::EGroundState::InAir) return Vec3(0, 1, 0);
    const JPH::Vec3 n = ch->GetGroundNormal();
    return Vec3(n.GetX(), n.GetY(), n.GetZ());
}

bool PhysicsWorld::characterFitsAt(CharacterId id, const Vec3& centre) const {
    if (!impl || id >= impl->characters.size()) return false;
    const Impl::Character& rec = impl->characters[id];
    if (!rec.controller) return false;
    // The capsule a hair slimmer than the character's own: a body standing on a ledge touches it, and
    // touching is fitting (the same slop the crouch test allows, as a margin instead of a tolerance).
    JPH::CapsuleShape shape(rec.halfHeight, std::max(rec.radius - 0.03f, 0.05f));
    shape.SetEmbedded();
    JPH::CollideShapeSettings settings;
    settings.mMaxSeparationDistance = 0.0f;
    JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
    const JPH::RVec3 at = toJoltR(centre + Vec3(0, 0.03, 0));   // lifted by the trim, so the soles stay put
    impl->physicsSystem.GetNarrowPhaseQuery().CollideShape(
        &shape, JPH::Vec3::sReplicate(1.0f), JPH::RMat44::sTranslation(at), settings, at, hits,
        impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
        impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING));
    return !hits.HadHit();
}

bool PhysicsWorld::setCharacterHeight(CharacterId id, Real halfHeight,
                                      Real radius) {
    if (!impl || id >= impl->characters.size()) return false;
    Impl::Character& rec = impl->characters[id];
    JPH::CharacterVirtual* ch = rec.controller.GetPtr();
    if (!ch || halfHeight <= 0.0 || radius <= 0.0) return false;
    const auto newHalf = static_cast<float>(halfHeight);
    const auto newRadius = static_cast<float>(radius);
    if (std::fabs(newHalf - rec.halfHeight) < 1e-4f &&
        std::fabs(newRadius - rec.radius) < 1e-4f)
        return true;   // already that shape

    JPH::CapsuleShapeSettings shapeSettings(newHalf, newRadius);
    JPH::ShapeSettings::ShapeResult result = shapeSettings.Create();
    if (result.HasError()) return false;

    // FEET-ANCHORED: the capsule centre moves by the half-height delta so the
    // soles stay put — a crouch settles down instead of sinking, and standing
    // grows out of the top of the head. The position moves BEFORE the fit
    // test, so standing is tested where the taller capsule would actually be.
    const float deltaY = (newHalf + newRadius) - (rec.halfHeight + rec.radius);
    const JPH::RVec3 oldPos = ch->GetPosition();
    ch->SetPosition(oldPos + JPH::RVec3(0, deltaY, 0));

    // The fit test is the whole point, so the tolerance must be a real
    // number, not FLT_MAX (which skips the check): a resting character always
    // penetrates the floor slightly, so allow the solver's own slop and no
    // more — Jolt's own crouch sample uses exactly this bound.
    const float fitSlop =
        1.5f * impl->physicsSystem.GetPhysicsSettings().mPenetrationSlop;
    if (!ch->SetShape(result.Get(), fitSlop,
                      impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(
                          Layers::MOVING),
                      impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING),
                      {}, {}, impl->tempAllocator)) {
        ch->SetPosition(oldPos);   // no room overhead — stay as we were
        return false;
    }
    rec.halfHeight = newHalf;
    rec.radius = newRadius;
    return true;
}

bool PhysicsWorld::dynamicBodyNear(const Vec3& centre, const Vec3& halfExtent) const {
    if (!impl) return false;
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
    impl->physicsSystem.GetBroadPhaseQuery().CollideAABox(JPH::AABox(toJolt(centre - halfExtent), toJolt(centre + halfExtent)), hits,
                                                          impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
                                                          impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING));
    for (const JPH::BodyID& id : hits.mHits)
        if (impl->bodies().GetMotionType(id) == JPH::EMotionType::Dynamic) return true;
    return false;
}

void PhysicsWorld::movingBodyBoxes(const Vec3& centre, const Vec3& halfExtent, std::vector<std::pair<Vec3, Vec3>>& out,
                                   std::vector<PhysicsBodyId>* ids) const {
    if (!impl) return;
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
    impl->physicsSystem.GetBroadPhaseQuery().CollideAABox(JPH::AABox(toJolt(centre - halfExtent), toJolt(centre + halfExtent)), hits,
                                                          impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
                                                          impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING));
    for (const JPH::BodyID& id : hits.mHits) {
        if (impl->bodies().GetMotionType(id) == JPH::EMotionType::Static) continue;
        const JPH::AABox b = impl->bodies().GetTransformedShape(id).GetWorldSpaceBounds();
        out.emplace_back(fromJolt(b.mMin), fromJolt(b.mMax));
        if (ids) ids->push_back(id.GetIndexAndSequenceNumber());
    }
}

Vec3 PhysicsWorld::characterPosition(CharacterId id) const {
    if (!impl || id >= impl->characters.size()) return Vec3();
    const JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    return ch ? fromJolt(ch->GetPosition()) : Vec3();
}

bool PhysicsWorld::castRay(const Vec3& origin, const Vec3& dirAndLength,
                           Vec3& hitPoint) const {
    JPH::RRayCast ray{JPH::RVec3(origin.x, origin.y, origin.z),
                      JPH::Vec3(static_cast<float>(dirAndLength.x),
                                static_cast<float>(dirAndLength.y),
                                static_cast<float>(dirAndLength.z))};
    JPH::RayCastResult hit;
    if (!impl->physicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
                                                           impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING)))
        return false;
    JPH::RVec3 p = ray.GetPointOnRay(hit.mFraction);
    hitPoint = Vec3(p.GetX(), p.GetY(), p.GetZ());
    return true;
}

bool PhysicsWorld::castRayHit(const Vec3& origin, const Vec3& dirAndLength, RayHit& out, PhysicsBodyId ignore) const {
    return castRayHit(origin, dirAndLength, out, std::vector<PhysicsBodyId>{ignore});
}

bool PhysicsWorld::castRayHit(const Vec3& origin, const Vec3& dirAndLength, RayHit& out, const std::vector<PhysicsBodyId>& ignore) const {
    if (!impl) return false;
    JPH::RRayCast ray{JPH::RVec3(origin.x, origin.y, origin.z),
                      JPH::Vec3(static_cast<float>(dirAndLength.x), static_cast<float>(dirAndLength.y),
                                static_cast<float>(dirAndLength.z))};
    JPH::RayCastResult hit;
    // a filter, not a re-cast from the far side: a convex body is solid to a ray that starts inside it
    // (an invalid id matches no body)
    JPH::IgnoreMultipleBodiesFilter skip;
    skip.Reserve(static_cast<JPH::uint>(ignore.size()));
    for (const PhysicsBodyId id : ignore) skip.IgnoreBody(JPH::BodyID(id));
    if (!impl->physicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit, impl->physicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::MOVING),
                                                           impl->physicsSystem.GetDefaultLayerFilter(Layers::MOVING), skip)) return false;
    const JPH::RVec3 p = ray.GetPointOnRay(hit.mFraction);
    out.point = Vec3(p.GetX(), p.GetY(), p.GetZ());
    out.body = hit.mBodyID.GetIndexAndSequenceNumber();
    out.normal = Vec3(0, 1, 0);
    out.dynamic = false;
    JPH::BodyLockRead lock(impl->physicsSystem.GetBodyLockInterface(), hit.mBodyID);
    if (lock.Succeeded()) {
        const JPH::Body& b = lock.GetBody();
        JPH::Vec3 n = b.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, p);
        if (n.Dot(ray.mDirection) > 0.0f) n = -n;   // a mesh's back face: the side the ray came from
        out.normal = Vec3(n.GetX(), n.GetY(), n.GetZ());
        out.dynamic = b.GetMotionType() == JPH::EMotionType::Dynamic;
    }
    return true;
}

PhysicsBodyId PhysicsWorld::characterGroundBody(CharacterId id) const {
    if (!impl || id >= impl->characters.size()) return INVALID_PHYSICS_BODY;
    const JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch || ch->GetGroundState() == JPH::CharacterBase::EGroundState::InAir) return INVALID_PHYSICS_BODY;
    const JPH::BodyID b = ch->GetGroundBodyID();
    return b.IsInvalid() ? INVALID_PHYSICS_BODY : b.GetIndexAndSequenceNumber();
}

void PhysicsWorld::setBodySurface(PhysicsBodyId id, uint8_t surface) {
    if (!impl || id == INVALID_PHYSICS_BODY) return;
    impl->bodies().SetUserData(JPH::BodyID(id), surface);
}

uint8_t PhysicsWorld::bodySurface(PhysicsBodyId id) const {
    if (!impl || id == INVALID_PHYSICS_BODY) return 0;
    const JPH::BodyID b(id);
    if (!impl->bodies().IsAdded(b)) return 0;
    return static_cast<uint8_t>(impl->bodies().GetUserData(b) & 0xFF);
}

// (the one sweep both ask: every hit, or the nearest)
namespace {
class SkipSorted final : public JPH::BodyFilter {
public:
    explicit SkipSorted(const std::vector<PhysicsBodyId>& ids) : ids_(ids) {}
    bool ShouldCollide(const JPH::BodyID& id) const override {
        return !std::binary_search(ids_.begin(), ids_.end(), id.GetIndexAndSequenceNumber());
    }
    bool ShouldCollideLocked(const JPH::Body& b) const override { return ShouldCollide(b.GetID()); }

private:
    const std::vector<PhysicsBodyId>& ids_;
};
}  // namespace

void PhysicsWorld::sweepBoxAll(const Vec3& halfExtent, const Vec3& from, const Quat& orientation, const Vec3& motion,
                               const std::vector<PhysicsBodyId>& ignore, std::vector<SweepHit>& out) const {
    if (!impl) return;
    const std::size_t first = out.size();
    const JPH::BoxShape box(JPH::Vec3(static_cast<float>(halfExtent.x), static_cast<float>(halfExtent.y),
                                      static_cast<float>(halfExtent.z)));
    const JPH::Quat q(static_cast<float>(orientation.x), static_cast<float>(orientation.y),
                      static_cast<float>(orientation.z), static_cast<float>(orientation.w));
    const JPH::RMat44 start = JPH::RMat44::sRotationTranslation(q, JPH::RVec3(from.x, from.y, from.z));
    const JPH::Vec3 dir(static_cast<float>(motion.x), static_cast<float>(motion.y), static_cast<float>(motion.z));
    const JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(&box, JPH::Vec3::sReplicate(1.0f), start, dir);
    JPH::ShapeCastSettings settings;
    settings.mReturnDeepestPoint = true;   // (something already in the box at the start is met at fraction 0)
    JPH::AllHitCollisionCollector<JPH::CastShapeCollector> hits;
    const JPH::SpecifiedBroadPhaseLayerFilter moving(BroadPhaseLayers::MOVING);
    const JPH::SpecifiedObjectLayerFilter movingObjects(Layers::MOVING);
    const SkipSorted skip(ignore);
    impl->physicsSystem.GetNarrowPhaseQuery().CastShape(cast, settings, JPH::RVec3::sZero(), hits, moving, movingObjects,
                                                        skip);
    for (const JPH::ShapeCastResult& h : hits.mHits) {
        SweepHit s;
        s.fraction = static_cast<Real>(h.mFraction);
        const JPH::Vec3 p = h.mContactPointOn2;
        s.point = Vec3(p.GetX(), p.GetY(), p.GetZ());
        s.body = h.mBodyID2.GetIndexAndSequenceNumber();
        const JPH::Vec3 v = impl->bodies().GetLinearVelocity(h.mBodyID2);
        s.velocity = Vec3(v.GetX(), v.GetY(), v.GetZ());
        out.push_back(s);
    }
    // ...and the characters: a capsule is in the box's way when its middle comes within the box's half width and its
    // own radius of the line the box's middle runs along (measured in the box's turn), between the start and the end
    const Real length = motion.length();
    if (length > 0) {
        const Quat inv = orientation.conjugate();
        const Vec3 axis = inv.rotate(motion) * (1 / length);
        for (const Impl::Character& ch : impl->characters) {
            if (!ch.controller) continue;
            const JPH::RVec3 cp = ch.controller->GetPosition();
            const Vec3 local = inv.rotate(Vec3(cp.GetX(), cp.GetY(), cp.GetZ()) - from);
            const Real along = local.x * axis.x + local.y * axis.y + local.z * axis.z;
            const Vec3 across = local - axis * along;
            const Real reach = static_cast<Real>(ch.radius);
            if (std::fabs(across.x) > halfExtent.x + reach) continue;
            if (std::fabs(across.y) > halfExtent.y + static_cast<Real>(ch.halfHeight) + reach) continue;
            const Real front = along - halfExtent.z - reach;
            if (along + halfExtent.z + reach < 0 || front > length) continue;
            SweepHit s;
            s.fraction = std::max(Real(0), front / length);
            s.point = Vec3(cp.GetX(), cp.GetY(), cp.GetZ());
            const JPH::Vec3 v = ch.controller->GetLinearVelocity();
            s.velocity = Vec3(v.GetX(), v.GetY(), v.GetZ());
            s.character = true;
            out.push_back(s);
        }
    }
    std::sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
              [](const SweepHit& a, const SweepHit& b) { return a.fraction < b.fraction; });
}

bool PhysicsWorld::sweepBox(const Vec3& halfExtent, const Vec3& from, const Quat& orientation, const Vec3& motion,
                            const std::vector<PhysicsBodyId>& ignore, SweepHit& out) const {
    std::vector<SweepHit> all;
    sweepBoxAll(halfExtent, from, orientation, motion, ignore, all);
    if (all.empty()) return false;
    out = all.front();
    return true;
}

bool PhysicsWorld::characterMeets(CharacterId id, const std::vector<PhysicsBodyId>& bodies) const {
    if (!impl || id >= impl->characters.size() || !impl->characters[id].controller) return false;
    const JPH::CharacterVirtual::ContactList& met = impl->characters[id].controller->GetActiveContacts();
    return std::any_of(met.begin(), met.end(), [&](const JPH::CharacterVirtual::Contact& c) {
        return c.mHadCollision && std::find(bodies.begin(), bodies.end(), c.mBodyB.GetIndexAndSequenceNumber()) != bodies.end();
    });
}

Vec3 PhysicsWorld::characterVelocity(CharacterId id) const {
    if (!impl || id >= impl->characters.size()) return Vec3();
    const JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch) return Vec3();
    JPH::Vec3 v = ch->GetLinearVelocity();
    return Vec3(static_cast<Real>(v.GetX()), static_cast<Real>(v.GetY()),
                static_cast<Real>(v.GetZ()));
}

GroundState PhysicsWorld::characterGroundState(CharacterId id) const {
    if (!impl || id >= impl->characters.size()) return GroundState::InAir;
    const JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr();
    if (!ch) return GroundState::InAir;
    switch (ch->GetGroundState()) {
        case JPH::CharacterBase::EGroundState::OnGround:
            return GroundState::OnGround;
        case JPH::CharacterBase::EGroundState::OnSteepGround:
            return GroundState::OnSteepGround;
        case JPH::CharacterBase::EGroundState::NotSupported:
            return GroundState::NotSupported;
        default:
            return GroundState::InAir;
    }
}

void PhysicsWorld::setCharacterPosition(CharacterId id, const Vec3& position) {
    if (!impl || id >= impl->characters.size()) return;
    if (JPH::CharacterVirtual* ch = impl->characters[id].controller.GetPtr()) {
        ch->SetPosition(toJoltR(position));
        // A set-position is a teleport: drop any carried velocity, or a respawned
        // character arrives still falling at terminal speed and slams into (or
        // tunnels through) whatever it lands on.
        ch->SetLinearVelocity(JPH::Vec3::sZero());
    }
}

namespace {
// The closed shape stretched round some points, its corners rounded off by `rounded` (m). Null, and logged, when they make none.
JPH::ShapeRefC solidRound(const std::vector<Vec3>& points, float rounded) {
    JPH::Array<JPH::Vec3> corners;
    for (const Vec3& p : points) corners.push_back(toJolt(p));
    JPH::ConvexHullShapeSettings hull(corners, rounded);
    hull.mHullTolerance = 0.003f;   // (m: skin has far more points than its shape needs)
    const JPH::ShapeSettings::ShapeResult shape = hull.Create();
    if (shape.IsValid()) return shape.Get();
    LOG_WARN << "[physics] " << points.size() << " points make no solid: " << shape.GetError().c_str();
    return nullptr;
}
}  // namespace

// --- Ragdoll -----------------------------------------------------------------

Vec3 PhysicsWorld::middleOfHull(const std::vector<Vec3>& hull) const {
    if (const JPH::ShapeRefC solid = impl ? solidRound(hull, 0.01f) : JPH::ShapeRefC()) return fromJolt(solid->GetCenterOfMass());
    Vec3 middle;
    for (const Vec3& p : hull) middle = middle + p / static_cast<Real>(hull.size());
    return middle;
}

PhysicsWorld::RagdollId PhysicsWorld::addRagdoll(const std::vector<RagdollPart>& parts, const Vec3& velocity) {
    if (!impl || parts.empty()) return INVALID_RAGDOLL;
    JPH::Ref<JPH::Skeleton> skeleton = new JPH::Skeleton;
    JPH::Ref<JPH::RagdollSettings> settings = new JPH::RagdollSettings;
    settings->mSkeleton = skeleton;
    settings->mParts.resize(parts.size());
    const bool strong = std::any_of(parts.begin(), parts.end(), [](const RagdollPart& p) { return p.strong > 0; });
    bool solids = false;   // (their own shapes, not boxes)
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const RagdollPart& p = parts[i];
        skeleton->AddJoint("part" + std::to_string(i), p.parent);
        JPH::RagdollSettings::Part& part = settings->mParts[i];
        if (p.hull.empty()) {
            const JPH::Vec3 he = toJolt(p.halfExtent);
            part.SetShape(new JPH::BoxShape(he, std::min(0.03f, 0.5f * he.ReduceMin())));
        } else {
            const JPH::ShapeRefC solid = solidRound(p.hull, 0.01f);
            if (solid == nullptr) return INVALID_RAGDOLL;
            part.SetShape(solid);
            // (met along its way, not only where a step ends: an arm that was hit went through the floor between two)
            part.mMotionQuality = JPH::EMotionQuality::LinearCast;
            solids = true;
        }
        part.mPosition = toJoltR(p.position);
        part.mRotation = toJolt(p.orientation).Normalized();
        part.mMotionType = JPH::EMotionType::Dynamic;
        part.mObjectLayer = Layers::MOVING;
        part.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        part.mMassPropertiesOverride.mMass = static_cast<float>(p.mass);
        // Somebody who slides a foot takes their weight off it. Muscles know nothing of that: the floor would hold it back, and
        // what keeps the body to its place is carryRagdoll
        if (strong) part.mFriction = 0;
        part.mLinearDamping = 0.1f;
        part.mAngularDamping = 0.6f;   // a limp body, not a spinning top
        if (p.parent >= 0 && !p.hull.empty()) {
            JPH::Ref<JPH::SwingTwistConstraintSettings> c = new JPH::SwingTwistConstraintSettings;
            c->mSpace = JPH::EConstraintSpace::WorldSpace;
            c->mPosition1 = c->mPosition2 = toJoltR(p.joint);
            const JPH::Quat middle = toJolt(p.middle).Normalized(), own = toJolt(p.own).Normalized();
            c->mTwistAxis1 = middle.RotateAxisX();
            c->mPlaneAxis1 = middle.RotateAxisZ();
            c->mTwistAxis2 = own.RotateAxisX();
            c->mPlaneAxis2 = own.RotateAxisZ();
            c->mSwingType = JPH::ESwingType::Pyramid;
            c->mNormalHalfConeAngle = static_cast<float>(p.ahead);
            c->mPlaneHalfConeAngle = static_cast<float>(p.aside);
            c->mTwistMinAngle = static_cast<float>(-p.round);
            c->mTwistMaxAngle = static_cast<float>(p.round);
            c->mMaxFrictionTorque = static_cast<float>(p.stiff);
            part.mToParent = c;
        } else if (p.parent >= 0 && p.hinge) {
            JPH::Ref<JPH::HingeConstraintSettings> c = new JPH::HingeConstraintSettings;
            c->mSpace = JPH::EConstraintSpace::WorldSpace;
            c->mPoint1 = c->mPoint2 = toJoltR(p.joint);
            const JPH::Vec3 axis = toJolt(p.hingeAxis).Normalized();
            c->mHingeAxis1 = c->mHingeAxis2 = axis;
            c->mNormalAxis1 = c->mNormalAxis2 = axis.GetNormalizedPerpendicular();
            c->mLimitsMin = JPH::DegreesToRadians(static_cast<float>(std::min(Real(0), p.hingeMinDeg)));
            c->mLimitsMax = JPH::DegreesToRadians(static_cast<float>(std::max(Real(0), p.hingeMaxDeg)));
            c->mMaxFrictionTorque = static_cast<float>(p.hingeFriction);
            part.mToParent = c;
        } else if (p.parent >= 0) {
            JPH::Ref<JPH::SwingTwistConstraintSettings> c = new JPH::SwingTwistConstraintSettings;
            c->mSpace = JPH::EConstraintSpace::WorldSpace;
            c->mPosition1 = c->mPosition2 = toJoltR(p.joint);
            const JPH::Vec3 twist = toJolt(p.twistAxis).Normalized();
            c->mTwistAxis1 = c->mTwistAxis2 = twist;
            c->mPlaneAxis1 = c->mPlaneAxis2 = twist.GetNormalizedPerpendicular();
            c->mNormalHalfConeAngle = c->mPlaneHalfConeAngle = JPH::DegreesToRadians(static_cast<float>(p.swingDeg));
            c->mTwistMinAngle = -JPH::DegreesToRadians(static_cast<float>(p.twistDeg));
            c->mTwistMaxAngle = JPH::DegreesToRadians(static_cast<float>(p.twistDeg));
            part.mToParent = c;
        }
    }
    // Jolt's Stabilize evens the weights out, to within a fifth of one another, so that they need less solving. Solids keep the
    // weights they are given, and are solved for longer: at the usual 10 and 2 a foot came 9 cm off its shin as it landed.
    if (!solids) settings->Stabilize();
    // Muscles all pull on one another, and that takes longer still: at 40 a dancer's hands shook, 10 cm from where they should be.
    for (JPH::RagdollSettings::Part& part : settings->mParts) {
        constexpr JPH::uint kSpeeds = 40, kSpeedsStrong = 200, kPlaces = 10;
        if (!solids || part.mToParent == nullptr) continue;
        part.mToParent->mNumVelocityStepsOverride = strong ? kSpeedsStrong : kSpeeds;
        part.mToParent->mNumPositionStepsOverride = kPlaces;
    }
    std::vector<JPH::Mat44> made;  // (those that touch as they are made pass through each other)
    for (std::size_t i = 0; i < parts.size() && solids; ++i)
        made.push_back(JPH::Mat44::sRotationTranslation(settings->mParts[i].mRotation, toJolt(parts[i].position - parts[0].position)));
    settings->DisableParentChildCollisions(solids ? made.data() : nullptr);
    if (strong) {
        const JPH::Ref<JPH::GroupFilterTable> none = new JPH::GroupFilterTable(static_cast<JPH::uint>(parts.size()));
        for (JPH::uint a = 0; a < parts.size(); ++a)
            for (JPH::uint b = a + 1; b < parts.size(); ++b) none->DisableCollision(a, b);
        for (JPH::RagdollSettings::Part& part : settings->mParts) part.mCollisionGroup.SetGroupFilter(none);
    }
    settings->CalculateBodyIndexToConstraintIndex();
    settings->CalculateConstraintIndexToBodyIdxPair();
    JPH::Ref<JPH::Ragdoll> ragdoll =
        settings->CreateRagdoll(static_cast<JPH::CollisionGroup::GroupID>(impl->ragdolls.size()), 0, &impl->physicsSystem);
    if (!ragdoll) return INVALID_RAGDOLL;
    ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    ragdoll->SetLinearVelocity(toJolt(velocity));
    for (std::size_t i = 0; i < parts.size() && solids; ++i) {
        // (it is given where its origin goes; a body's velocity is its middle's)
        const JPH::BodyID body = ragdoll->GetBodyID(static_cast<int>(i));
        const JPH::Vec3 spin = toJolt(parts[i].spin), out(impl->bodies().GetCenterOfMassPosition(body) - toJoltR(parts[i].position));
        impl->bodies().SetLinearAndAngularVelocity(body, toJolt(velocity + parts[i].velocity) + spin.Cross(out), spin);
    }
    impl->ragdolls.push_back(ragdoll);
    const RagdollId id = static_cast<RagdollId>(impl->ragdolls.size() - 1);
    if (!strong) return id;
    Impl::Muscles& muscles = impl->muscles[id];
    muscles.beyond.assign(parts.size(), 0);
    for (std::size_t i = 0; i < parts.size(); ++i) {
        muscles.strong.push_back(static_cast<float>(parts[i].strong));
        const float mass = static_cast<float>(parts[i].mass);
        muscles.weight += mass;
        // Its weight is a load on every joint above it
        const JPH::RVec3 middle = impl->bodies().GetCenterOfMassPosition(ragdoll->GetBodyID(static_cast<int>(i)));
        for (int j = static_cast<int>(i); j >= 0; j = parts[static_cast<std::size_t>(j)].parent)
            muscles.beyond[static_cast<std::size_t>(j)] += mass * JPH::Vec3(middle - toJoltR(parts[static_cast<std::size_t>(j)].joint)).LengthSq();
    }
    return id;
}

void PhysicsWorld::flexRagdoll(RagdollId id, const std::vector<Quat>& turned, const std::vector<Real>& quick, bool recorded) {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return;
    const std::unordered_map<RagdollId, Impl::Muscles>::const_iterator its = impl->muscles.find(id);
    JPH::Ragdoll& r = *impl->ragdolls[id];
    if (its == impl->muscles.end() || turned.size() != r.GetBodyCount() || quick.size() != turned.size()) return;
    const JPH::RagdollSettings& made = *r.GetRagdollSettings();
    for (std::size_t i = 0; i < turned.size(); ++i) {
        const int joint = made.GetConstraintIndexForBodyIndex(static_cast<int>(i));
        if (joint < 0 || r.GetConstraint(joint)->GetSubType() != JPH::EConstraintSubType::SwingTwist) continue;
        JPH::SwingTwistConstraint& c = static_cast<JPH::SwingTwistConstraint&>(*r.GetConstraint(joint));
        const float most = its->second.strong[i];
        if (most <= 0) continue;
        c.SetSwingMotorState(JPH::EMotorState::Position);
        c.SetTwistMotorState(JPH::EMotorState::Position);
        // (Jolt's own "frequency" goes by the two parts at the joint, not by the whole arm that hangs from a shoulder)
        const float w = static_cast<float>(quick[i]), hold = its->second.beyond[i] * w * w;
        JPH::MotorSettings pull;
        pull.mSpringSettings = JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, hold, 2 * hold / w);
        pull.SetTorqueLimit(most);
        c.GetSwingMotorSettings() = c.GetTwistMotorSettings() = pull;
        const std::size_t over = static_cast<std::size_t>(made.mSkeleton->GetJoint(static_cast<int>(i)).mParentJointIndex);
        const JPH::Quat aim = (toJolt(turned[over]).Conjugated() * toJolt(turned[i])).Normalized();
        // A recorded movement may go past the joint's range (`recorded`), and then the range goes with it: jammed at its end, the
        // joint would turn the whole arm another way. After that the range closes behind the joint as it comes back, and never opens
        const JPH::SwingTwistConstraintSettings& range = static_cast<const JPH::SwingTwistConstraintSettings&>(*made.mParts[i].mToParent);
        JPH::Quat bend = recorded ? (c.GetConstraintToBody1().Conjugated() * aim * c.GetConstraintToBody2()).Normalized() : c.GetRotationInConstraintSpace(), swing, twist;
        if (bend.GetW() < 0) bend = -bend;
        bend.GetSwingTwist(swing, twist);
        const auto angle = [](float sine, float cosine) { return 2 * std::atan2(sine, cosine); };
        const auto reaches = [&](float most, float now, float is) {
            constexpr float kSpare = 0.1f;   // (radians, for where the body is late)
            return std::max(most, recorded ? std::min(is + kSpare, JPH::JPH_PI) : std::min(now, is));
        };
        c.SetNormalHalfConeAngle(reaches(range.mNormalHalfConeAngle, c.GetNormalHalfConeAngle(), std::abs(angle(swing.GetZ(), swing.GetW()))));
        c.SetPlaneHalfConeAngle(reaches(range.mPlaneHalfConeAngle, c.GetPlaneHalfConeAngle(), std::abs(angle(swing.GetY(), swing.GetW()))));
        c.SetTwistMaxAngle(reaches(range.mTwistMaxAngle, c.GetTwistMaxAngle(), angle(twist.GetX(), twist.GetW())));
        c.SetTwistMinAngle(-reaches(-range.mTwistMinAngle, -c.GetTwistMinAngle(), -angle(twist.GetX(), twist.GetW())));
        c.SetTargetOrientationBS(aim);
    }
}

void PhysicsWorld::gripRagdoll(RagdollId id, Real friction) {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return;
    for (const JPH::BodyID part : impl->ragdolls[id]->GetBodyIDs()) impl->bodies().SetFriction(part, static_cast<float>(friction));
}

void PhysicsWorld::carryRagdoll(RagdollId id, const Carried& how, Real dt) {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return;
    const std::unordered_map<RagdollId, Impl::Muscles>::iterator its = impl->muscles.find(id);
    if (its == impl->muscles.end()) return;
    Impl::Muscles& m = its->second;
    if (how.pushed.lengthSquared() > 0) impl->bodies().AddForce(impl->ragdolls[id]->GetBodyID(0), toJolt(how.pushed));
    if (how.up <= 0 && how.aside <= 0 && how.upright <= 0) {
        impl->letGo(m);
        return;
    }
    const float quick = static_cast<float>(how.quick);
    // (a spring sags under what it carries: it is held that much higher)
    const Vec3 to = how.at + fromJolt(-impl->physicsSystem.GetGravity() / (quick * quick));
    if (m.grip == nullptr) {
        // It takes hold of the part where that is now. The hand itself never turns, so that up is always up to it
        const JPH::BodyID part = impl->ragdolls[id]->GetBodyID(0);
        const JPH::RVec3 here = impl->bodies().GetPosition(part);
        JPH::BodyCreationSettings hand(new JPH::EmptyShape(), here, JPH::Quat::sIdentity(), JPH::EMotionType::Kinematic, Layers::NOTHING);
        hand.mAllowSleeping = false;
        m.hand = impl->bodies().CreateAndAddBody(hand, JPH::EActivation::Activate);
        if (m.hand.IsInvalid()) return;
        JPH::SixDOFConstraintSettings grip;   // (free to go anywhere: only its springs pull)
        grip.mPosition1 = grip.mPosition2 = here;
        const JPH::Quat own = (impl->bodies().GetRotation(part) * toJolt(how.stands).Conjugated()).Normalized();
        grip.mAxisX2 = own.RotateAxisX();
        grip.mAxisY2 = own.RotateAxisY();
        m.grip = static_cast<JPH::SixDOFConstraint*>(impl->bodies().CreateConstraint(&grip, m.hand, part));
        for (int axis = 0; axis < JPH::SixDOFConstraintSettings::Num; ++axis)
            m.grip->SetMotorState(static_cast<JPH::SixDOFConstraintSettings::EAxis>(axis), JPH::EMotorState::Position);
        impl->physicsSystem.AddConstraint(m.grip);
    }
    for (int axis = 0; axis < JPH::SixDOFConstraintSettings::Num; ++axis) {
        const bool turns = axis >= JPH::SixDOFConstraintSettings::NumTranslation;
        const bool aside = axis == JPH::SixDOFConstraintSettings::TranslationX || axis == JPH::SixDOFConstraintSettings::TranslationZ;
        const Real own = aside ? how.quickAside : axis == JPH::SixDOFConstraintSettings::RotationY ? how.quickRound : 0;
        const float w = own > 0 ? static_cast<float>(own) : quick;
        const float hold = (turns ? m.beyond.front() : m.weight) * w * w;
        JPH::MotorSettings& pull = m.grip->GetMotorSettings(static_cast<JPH::SixDOFConstraintSettings::EAxis>(axis));
        pull.mSpringSettings = JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, hold, 2 * hold / w);
        // (Jolt turns it about the part's own axes)
        if (turns) pull.SetTorqueLimit(static_cast<float>(axis == JPH::SixDOFConstraintSettings::RotationY ? how.round : how.upright));
        else pull.SetForceLimit(static_cast<float>(aside ? how.aside : how.up));
    }
    m.grip->SetTargetOrientationBS(toJolt(how.turned).Normalized());
    impl->bodies().MoveKinematic(m.hand, toJoltR(to), JPH::Quat::sIdentity(), static_cast<float>(dt));
    m.over = dt;
}

std::optional<Real> PhysicsWorld::ragdollCarried(RagdollId id) const {
    if (!impl) return {};
    const std::unordered_map<RagdollId, Impl::Muscles>::const_iterator its = impl->muscles.find(id);
    if (its == impl->muscles.end() || its->second.grip == nullptr || its->second.over <= 0) return {};
    return static_cast<Real>(its->second.grip->GetTotalLambdaMotorTranslation().GetY()) / its->second.over;
}

PhysicsBodyId PhysicsWorld::ragdollBody(RagdollId id, int part) const {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return INVALID_PHYSICS_BODY;
    const JPH::Ragdoll& r = *impl->ragdolls[id];
    if (part < 0 || static_cast<std::size_t>(part) >= r.GetBodyCount()) return INVALID_PHYSICS_BODY;
    return r.GetBodyID(part).GetIndexAndSequenceNumber();
}

void PhysicsWorld::removeRagdoll(RagdollId id) {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return;
    const std::unordered_map<RagdollId, Impl::Muscles>::iterator its = impl->muscles.find(id);
    if (its != impl->muscles.end()) {
        impl->letGo(its->second);
        impl->muscles.erase(its);
    }
    impl->ragdolls[id]->RemoveFromPhysicsSystem();
    impl->ragdolls[id] = nullptr;
}

bool PhysicsWorld::ragdollPart(RagdollId id, int part, Vec3& position, Quat& orientation) const {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return false;
    const JPH::Ragdoll& r = *impl->ragdolls[id];
    if (part < 0 || static_cast<std::size_t>(part) >= r.GetBodyCount()) return false;
    JPH::RVec3 p;
    JPH::Quat q;
    impl->bodies().GetPositionAndRotation(r.GetBodyID(part), p, q);
    position = fromJolt(p);
    orientation = fromJolt(q);
    return true;
}

Real PhysicsWorld::ragdollSpeed(RagdollId id) const {
    if (!impl || id >= impl->ragdolls.size() || !impl->ragdolls[id]) return 0;
    const JPH::Ragdoll& r = *impl->ragdolls[id];
    float fastest = 0;
    for (std::size_t i = 0; i < r.GetBodyCount(); ++i)
        fastest = std::max(fastest, impl->bodies().GetLinearVelocity(r.GetBodyID(static_cast<int>(i))).Length());
    return fastest;
}

// --- A hanging part (ADR-0826) ----------------------------------------------

PhysicsWorld::HangingId PhysicsWorld::addHanging(const HangingPart& part, const Vec3& hinge, const Quat& carrier) {
    if (!impl || part.length <= 0) return INVALID_HANGING;
    // Both bodies have their own space at the hinge, turned as the carrier. A rod swings as a weight on a thread two thirds as
    // long. The weight sits a little way down, and the rest of the thread is made up by how hard it is to turn: then the
    // damping, which works on turning alone, holds back the swing and not the ride along with the carrier.
    constexpr float kRod = 2.0f / 3.0f, kDown = 0.25f, kMass = 1.0f;   // (the carrier is driven, so what it weighs changes nothing)
    const float length = kRod * static_cast<float>(part.length), down = kDown * length;
    const float swings = std::sqrt(impl->physicsSystem.GetGravity().Length() / length);   // (radians a second)
    const JPH::Vec3 along = toJolt(part.along).Normalized(), away = toJolt(part.away).Normalized();

    JPH::BodyCreationSettings holder(new JPH::EmptyShape(), toJoltR(hinge), toJolt(carrier).Normalized(), JPH::EMotionType::Kinematic, Layers::NOTHING);
    JPH::BodyCreationSettings weight(new JPH::EmptyShape(along * down), toJoltR(hinge), toJolt(carrier).Normalized(), JPH::EMotionType::Dynamic, Layers::NOTHING);
    weight.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
    weight.mMassPropertiesOverride.mMass = kMass;
    weight.mMassPropertiesOverride.mInertia = JPH::Mat44::sScale(kMass * down * (length - down));
    weight.mLinearDamping = 0;
    weight.mAngularDamping = 2 * swings * static_cast<float>(part.damping) / (1 - kDown);
    weight.mAllowSleeping = holder.mAllowSleeping = false;   // (it would sleep through a slow turn of what carries it)
    Impl::Hanging made;
    made.part = part;
    made.holder = impl->bodies().CreateAndAddBody(holder, JPH::EActivation::Activate);
    made.weight = impl->bodies().CreateAndAddBody(weight, JPH::EActivation::Activate);
    if (made.holder.IsInvalid() || made.weight.IsInvalid()) {
        for (const JPH::BodyID& id : {made.holder, made.weight})
            if (!id.IsInvalid()) {
                impl->bodies().RemoveBody(id);
                impl->bodies().DestroyBody(id);
            }
        return INVALID_HANGING;
    }

    // The joint's limits are the same both ways, so its middle is halfway out
    const float middle = 0.5f * static_cast<float>(part.lift - part.behind);
    JPH::SwingTwistConstraintSettings joint;
    joint.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
    joint.mPosition1 = JPH::RVec3::sZero();
    joint.mPosition2 = JPH::RVec3(along * -down);
    joint.mTwistAxis1 = along * std::cos(middle) + away * std::sin(middle);
    joint.mTwistAxis2 = along;
    joint.mPlaneAxis1 = joint.mPlaneAxis2 = away.Cross(along).Normalized();
    joint.mSwingType = JPH::ESwingType::Pyramid;
    joint.mNormalHalfConeAngle = 0.5f * static_cast<float>(part.lift + part.behind);   // about the plane's axis: in and out
    joint.mPlaneHalfConeAngle = static_cast<float>(part.side);
    joint.mTwistMinAngle = joint.mTwistMaxAngle = 0;
    made.joint = impl->bodies().CreateConstraint(&joint, made.holder, made.weight);
    impl->physicsSystem.AddConstraint(made.joint);

    // What lies behind it is flat, which the joint's limits are not once it swings to a side: its tip is kept out of a ball
    // so big that its side is as good as flat
    const float back = 50 * length;
    JPH::DistanceConstraintSettings flat;
    flat.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
    flat.mPoint1 = JPH::RVec3(along * (0.5f * length) - away * back);
    flat.mPoint2 = JPH::RVec3(along * (length - down));
    flat.mMinDistance = back - length * std::sin(static_cast<float>(part.behind));
    flat.mMaxDistance = 2 * back;
    made.flat = impl->bodies().CreateConstraint(&flat, made.holder, made.weight);
    impl->physicsSystem.AddConstraint(made.flat);
    impl->hanging.push_back(made);
    const HangingId id = static_cast<HangingId>(impl->hanging.size() - 1);
    placeHanging(id, hinge, carrier);
    return id;
}

void PhysicsWorld::removeHanging(HangingId id) {
    if (!impl || id >= impl->hanging.size() || !impl->hanging[id].joint) return;
    Impl::Hanging& h = impl->hanging[id];
    impl->physicsSystem.RemoveConstraint(h.joint);
    impl->physicsSystem.RemoveConstraint(h.flat);
    h.joint = h.flat = nullptr;
    for (const JPH::BodyID& body : {h.holder, h.weight}) {
        impl->bodies().RemoveBody(body);
        impl->bodies().DestroyBody(body);
    }
}

void PhysicsWorld::moveHanging(HangingId id, const Vec3& hinge, const Quat& carrier, Real dt) {
    if (!impl || id >= impl->hanging.size() || !impl->hanging[id].joint || dt <= 0) return;
    impl->bodies().MoveKinematic(impl->hanging[id].holder, toJoltR(hinge), toJolt(carrier).Normalized(), static_cast<float>(dt));
}

void PhysicsWorld::placeHanging(HangingId id, const Vec3& hinge, const Quat& carrier) {
    if (!impl || id >= impl->hanging.size() || !impl->hanging[id].joint) return;
    const Impl::Hanging& h = impl->hanging[id];
    // straight down, or down along what is behind it
    const Vec3 made = carrier.rotate(h.part.along), out = carrier.rotate(h.part.away);
    Vec3 way(0, -1, 0);
    if (dot(way, out) < 0) way = way - out * dot(way, out);
    if (way.length() < 0.05) way = made;   // (what is behind it lies flat beneath: it stays as it was made)
    const JPH::Quat turned = toJolt(Quat::between(made, way) * carrier).Normalized();
    for (const JPH::BodyID& body : {h.holder, h.weight}) {
        impl->bodies().SetPositionAndRotation(body, toJoltR(hinge), body == h.holder ? toJolt(carrier).Normalized() : turned, JPH::EActivation::Activate);
        impl->bodies().SetLinearAndAngularVelocity(body, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    }
}

bool PhysicsWorld::hangingTurn(HangingId id, Quat& orientation) const {
    if (!impl || id >= impl->hanging.size() || !impl->hanging[id].joint) return false;
    const Impl::Hanging& h = impl->hanging[id];
    orientation = fromJolt(impl->bodies().GetRotation(h.weight));
    // A stop pushes back from the step after the one it was met in. What is told is where it was met.
    const Vec3 way = orientation.rotate(h.part.along), out = fromJolt(impl->bodies().GetRotation(h.holder)).rotate(h.part.away);
    const Real deepest = std::sin(h.part.behind);
    const Vec3 flat = way - out * dot(way, out);
    if (dot(way, out) < -deepest && flat.length() > 1e-3)
        orientation = Quat::between(way, normalize(flat) * std::cos(h.part.behind) - out * deepest) * orientation;
    return true;
}

// --- A soft part (ADR-0826) -------------------------------------------------

PhysicsWorld::SoftId PhysicsWorld::addSoft(const SoftPart& part, const std::vector<Vec3>& at) {
    if (!impl || part.points.empty() || part.points.size() != at.size()) return INVALID_SOFT;
    Impl::Soft made;
    made.part = part;
    made.held = at;
    Vec3 middle;
    for (const Vec3& p : at) middle = middle + p / static_cast<Real>(at.size());

    JPH::Ref<JPH::SoftBodySharedSettings> net = new JPH::SoftBodySharedSettings;
    // One point: its place, which it is told of each step (as the skin of a bone of its own), and how far it may be from there
    const auto point = [&](const Vec3& p, float inverseMass, float strays, float sinks) {
        const JPH::uint32 i = static_cast<JPH::uint32>(net->mVertices.size());
        const JPH::Vec3 local = toJolt(p - middle);
        JPH::Float3 stored;
        local.StoreFloat3(&stored);
        net->mVertices.push_back(JPH::SoftBodySharedSettings::Vertex(stored, JPH::Float3(0, 0, 0), inverseMass));
        net->mInvBindMatrices.push_back(JPH::SoftBodySharedSettings::InvBind(i, JPH::Mat44::sTranslation(-local)));
        constexpr float kFlat = 10;   // (m: the ball behind it that it stays out of, as good as a plane to a point this near)
        JPH::SoftBodySharedSettings::Skinned held(i, strays, sinks, kFlat);
        held.mWeights[0] = JPH::SoftBodySharedSettings::SkinWeight(i, 1);
        net->mSkinnedConstraints.push_back(held);
        return i;
    };
    const auto tie = [&](JPH::uint32 a, JPH::uint32 b, Real length, Real give) {
        JPH::SoftBodySharedSettings::Edge edge(a, b, static_cast<float>(give));
        edge.mRestLength = static_cast<float>(length);
        net->mEdgeConstraints.push_back(edge);
    };
    for (size_t i = 0; i < at.size(); ++i) {
        const SoftPart::Point& p = part.points[i];
        point(at[i], p.spring > 0 ? 1 : 0, p.spring <= 0 ? 0 : p.strays > 0 ? static_cast<float>(p.strays) : FLT_MAX,
              p.sinks >= 0 ? static_cast<float>(p.sinks) : FLT_MAX);
    }
    for (const SoftPart::Face& f : part.faces)
        net->AddFace(JPH::SoftBodySharedSettings::Face(static_cast<JPH::uint32>(f.a), static_cast<JPH::uint32>(f.b), static_cast<JPH::uint32>(f.c)));
    for (size_t i = 0; i < at.size(); ++i) {
        const Real pull = TAU * part.points[i].spring;   // (the spring of a kilogram that swings so often is its square)
        if (pull <= 0) continue;
        made.places.push_back(static_cast<int>(i));
        tie(static_cast<JPH::uint32>(i), point(at[i], 0, 0, FLT_MAX), 0, 1 / (pull * pull));
    }
    net->CalculateSkinnedConstraintNormals();
    for (const SoftPart::Tie& t : part.ties)
        tie(static_cast<JPH::uint32>(t.a), static_cast<JPH::uint32>(t.b), (at[static_cast<size_t>(t.a)] - at[static_cast<size_t>(t.b)]).length(), t.give);
    net->Optimize();

    JPH::SoftBodyCreationSettings body(net, toJoltR(middle), JPH::Quat::sIdentity(), Layers::SOFT);
    body.mNumIterations = 8;
    body.mLinearDamping = 0;   // (its own damping is against what holds it, moveSoft)
    body.mVertexRadius = static_cast<float>(part.thick);
    body.mAllowSleeping = false;
    body.mUserData = impl->soft.size();   // (its slot: SoftContacts)
    made.body = impl->bodies().CreateAndAddSoftBody(body, JPH::EActivation::Activate);
    if (made.body.IsInvalid()) return INVALID_SOFT;
    impl->hold(made, at, true);
    impl->soft.push_back(made);
    return static_cast<SoftId>(impl->soft.size() - 1);
}

void PhysicsWorld::removeSoft(SoftId id) {
    if (!impl || id >= impl->soft.size() || impl->soft[id].body.IsInvalid()) return;
    impl->bodies().RemoveBody(impl->soft[id].body);
    impl->bodies().DestroyBody(impl->soft[id].body);
    impl->soft[id].body = JPH::BodyID();
}

void PhysicsWorld::Impl::hold(Soft& s, const std::vector<Vec3>& held, bool stroke) {
    s.held = held;
    JPH::BodyLockWrite lock(physicsSystem.GetBodyLockInterface(), s.body);
    if (!lock.Succeeded()) return;
    JPH::Body& body = lock.GetBody();
    const JPH::RMat44 stands = body.GetCenterOfMassTransform();
    std::vector<JPH::Mat44> places;
    places.reserve(held.size() + s.places.size());
    const auto place = [&](const Vec3& p) { places.push_back(JPH::Mat44::sTranslation(JPH::Vec3(toJoltR(p) - stands.GetTranslation()))); };
    for (const Vec3& p : held) place(p);
    for (const int p : s.places) place(held[static_cast<size_t>(p)]);
    static_cast<JPH::SoftBodyMotionProperties*>(body.GetMotionProperties())
        ->SkinVertices(stands, places.data(), static_cast<JPH::uint>(places.size()), stroke, tempAllocator);
}

void PhysicsWorld::moveSoft(SoftId id, const std::vector<Vec3>& held, const Quat& turned, Real dt) {
    if (!impl || id >= impl->soft.size() || impl->soft[id].body.IsInvalid() || dt <= 0) return;
    Impl::Soft& s = impl->soft[id];
    if (held.size() != s.held.size()) return;
    {
        // What it does past what holds it dies away; and the weight that its shape carries as it was made is taken off it
        JPH::BodyLockWrite lock(impl->physicsSystem.GetBodyLockInterface(), s.body);
        if (!lock.Succeeded()) return;
        JPH::SoftBodyMotionProperties& motion = static_cast<JPH::SoftBodyMotionProperties&>(*lock.GetBody().GetMotionProperties());
        const JPH::RMat44 stands = lock.GetBody().GetCenterOfMassTransform();
        const float lost = static_cast<float>(1 - std::exp(-s.part.damping * dt));
        const JPH::Vec3 weight = impl->physicsSystem.GetGravity();
        const JPH::Vec3 carried = s.part.shaped ? toJolt(turned).Normalized() * weight * static_cast<float>(-dt) : JPH::Vec3::sZero();
        for (const int p : s.places) {
            const size_t i = static_cast<size_t>(p);
            JPH::SoftBodyVertex& v = motion.GetVertex(static_cast<JPH::uint>(p));
            const JPH::Vec3 goes = toJolt((held[i] - s.held[i]) / dt);
            // Further than it strays, a limb holds it there, and it is on the wrong side of that: it starts again from its place
            const Real strays = s.world ? 0 : s.part.points[i].strays;
            const JPH::Vec3 place(stands.Inversed() * toJoltR(s.held[i]));
            if (strays > 0 && (v.mPosition - place).Length() > static_cast<float>(strays + s.part.thick)) {
                v.mPosition = place;
                v.mVelocity = goes;
            }
            v.mVelocity += (goes - v.mVelocity) * lost + carried;
        }
    }
    impl->hold(s, held, false);
}

void PhysicsWorld::placeSoft(SoftId id, const std::vector<Vec3>& held) {
    if (!impl || id >= impl->soft.size() || impl->soft[id].body.IsInvalid() || held.size() != impl->soft[id].held.size()) return;
    impl->hold(impl->soft[id], held, true);
}

void PhysicsWorld::letSoftMeet(SoftId id, const std::vector<PhysicsBodyId>& meets, bool world) {
    if (!impl || id >= impl->soft.size() || impl->soft[id].body.IsInvalid()) return;
    Impl::Soft& s = impl->soft[id];
    s.part.meets = meets;
    s.world = world;
    impl->bodies().SetObjectLayer(s.body, world ? Layers::SOFT_OUT : Layers::SOFT);
    JPH::BodyLockWrite lock(impl->physicsSystem.GetBodyLockInterface(), s.body);
    if (lock.Succeeded()) static_cast<JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties())->SetEnableSkinConstraints(!world);
}

bool PhysicsWorld::softPoints(SoftId id, std::vector<Vec3>& at) const {
    if (!impl || id >= impl->soft.size() || impl->soft[id].body.IsInvalid()) return false;
    const Impl::Soft& s = impl->soft[id];
    JPH::BodyLockRead lock(impl->physicsSystem.GetBodyLockInterface(), s.body);
    if (!lock.Succeeded()) return false;
    const JPH::Body& body = lock.GetBody();
    const JPH::SoftBodyMotionProperties& motion = static_cast<const JPH::SoftBodyMotionProperties&>(*body.GetMotionProperties());
    at.resize(s.held.size());
    for (size_t i = 0; i < at.size(); ++i) at[i] = fromJolt(body.GetCenterOfMassTransform() * motion.GetVertex(static_cast<JPH::uint>(i)).mPosition);
    return true;
}

PhysicsBodyId PhysicsWorld::addLimb(const std::vector<Vec3>& points, const Vec3& position, const Quat& orientation) {
    if (!impl) return INVALID_PHYSICS_BODY;
    const JPH::ShapeRefC shape = solidRound(points, 0);   // (its corners not rounded off: a net's own thickness keeps it away)
    if (shape == nullptr) return INVALID_PHYSICS_BODY;
    JPH::BodyCreationSettings limb(shape, toJoltR(position), toJolt(orientation).Normalized(), JPH::EMotionType::Kinematic, Layers::LIMB);
    limb.mAllowSleeping = false;
    const JPH::BodyID id = impl->bodies().CreateAndAddBody(limb, JPH::EActivation::Activate);
    return id.IsInvalid() ? INVALID_PHYSICS_BODY : id.GetIndexAndSequenceNumber();
}

// --- Wheeled vehicle (ADR-0059) --------------------------------------------
// Compiled against the vendored Jolt submodule and exercised headlessly by
// tests/test_driving_lab.cpp (launch envelope, lane hold, kerb climb + its
// no-clearance control, wall stop) — drive the gates there before tuning here.

Real PhysicsWorld::spawnHeight(const VehicleConfig& config) {
    Real h = config.chassisHalfExtent.y;
    for (const VehicleWheel& w : config.wheels) h = std::max(h, w.suspensionMax + w.radius - w.position.y);
    return h + 0.01;
}

Real PhysicsWorld::launchAccel(const VehicleConfig& config, Real friction, Real toSpeed) {
    PhysicsWorld w;
    if (!w.initialize()) return 0;
    w.addBox(Vec3(3000, 1, 3000), Vec3(0, -1, 0), Quat::identity(), BodyMotion::Static, 0.0, friction);
    w.optimizeBroadPhase();
    const VehicleId car = w.addVehicle(config, Vec3(0, spawnHeight(config), 0), Quat::identity());
    if (car == INVALID_VEHICLE) return 0;
    const Real dt = kDefaultFixedStep;   // (the step the city's cars drive on)
    const int perSecond = static_cast<int>(std::lround(1.0 / dt));
    for (int i = 0; i < perSecond; ++i) w.update(dt);   // settle on the springs
    for (int i = 1; i <= perSecond * 15; ++i) {
        w.setVehicleInput(car, 1.0, 0, 0);
        w.update(dt);
        if (w.vehicleVelocity(car).length() >= toSpeed) return toSpeed / (i * dt);
    }
    return 0;
}

PhysicsWorld::CarMeasures PhysicsWorld::measureCar(const VehicleConfig& config, Real friction) {
    constexpr Real kLaunchTo = 10.0, kBrakeFrom = 15.0;   // m/s (launchAccel's own 10)
    CarMeasures out;
    PhysicsWorld w;
    if (!w.initialize()) return out;
    w.addBox(Vec3(3000, 1, 3000), Vec3(0, -1, 0), Quat::identity(), BodyMotion::Static, 0.0, friction);
    w.optimizeBroadPhase();
    const VehicleId car = w.addVehicle(config, Vec3(0, spawnHeight(config), 0), Quat::identity());
    if (car == INVALID_VEHICLE) return out;
    const Real dt = kDefaultFixedStep;
    const int perSecond = static_cast<int>(std::lround(1.0 / dt));
    // standing: four seconds held on the brake, the springs' bounce died away
    for (int i = 0; i < perSecond * 4; ++i) {
        w.setVehicleInput(car, 0, 0, 1);
        w.update(dt);
    }
    out.restHeight = w.vehiclePosition(car).y;
    // pulling away at full throttle
    for (int i = 1; i <= perSecond * 15; ++i) {
        w.setVehicleInput(car, 1.0, 0, 0);
        w.update(dt);
        if (w.vehicleVelocity(car).length() >= kLaunchTo) {
            out.launch = kLaunchTo / (i * dt);
            break;
        }
    }
    // braking from 15 m/s with the full pedal
    w.setVehicleMotion(car, w.vehicleOrientation(car).rotate(Vec3(0, 0, kBrakeFrom)));
    for (int i = 1; i <= perSecond * 15; ++i) {
        w.setVehicleInput(car, 0, 0, 1.0);
        w.update(dt);
        if (w.vehicleVelocity(car).length() < 0.1) {
            out.brake = kBrakeFrom / (i * dt);
            break;
        }
    }
    return out;
}

void PhysicsWorld::setVehicleMotion(VehicleId id, const Vec3& velocity) {
    if (!impl || id >= impl->vehicles.size()) return;
    Impl::Vehicle& v = impl->vehicles[id];
    if (v.body.IsInvalid() || !v.constraint) return;
    JPH::BodyInterface& bi = impl->bodies();
    bi.SetLinearVelocity(v.body, JPH::Vec3(static_cast<float>(velocity.x), static_cast<float>(velocity.y),
                                           static_cast<float>(velocity.z)));
    bi.SetAngularVelocity(v.body, JPH::Vec3::sZero());
    const JPH::Vec3 fwd = bi.GetRotation(v.body).RotateAxisZ();
    const float forward = fwd.GetX() * static_cast<float>(velocity.x) + fwd.GetY() * static_cast<float>(velocity.y) +
                          fwd.GetZ() * static_cast<float>(velocity.z);
    for (JPH::Wheel* w : v.constraint->GetWheels()) {
        const float r = w->GetSettings()->mRadius;
        if (r > 0) w->SetAngularVelocity(forward / r);
    }
}

PhysicsWorld::VehicleId PhysicsWorld::addVehicle(const VehicleConfig& cfg,
                                                 const Vec3& position,
                                                 const Quat& orientation) {
    if (!impl) return INVALID_VEHICLE;

    // Chassis: a dynamic box, mass overridden, sleeping disabled so the controller
    // keeps stepping. The COLLISION box is the config box minus a slice off the
    // underside (floorClearance): the specs pass the full body box, whose floor
    // rides at kerb height and rammed every kerb face nose-first. The slice is
    // carved by shrinking the half-height and shifting the box UP within the
    // body frame, so the roof stays where the spec put it and the wheels (whose
    // attach points are body-frame) are unaffected.
    const float carve = std::min(static_cast<float>(cfg.floorClearance),
                                 static_cast<float>(cfg.chassisHalfExtent.y));
    JPH::ShapeSettings::ShapeResult floorRes;
    if (cfg.approachDegrees > 0.0 || cfg.departureDegrees > 0.0) {
        // The carved box as a hull, its lower nose and tail cut back along the approach and departure
        // lines: each rises from the ground (the body box's floor, where the drawn tyres stand) under
        // its axle, and the floor runs between where the two lines cross it.
        const float hx = static_cast<float>(cfg.chassisHalfExtent.x);
        const float hy = static_cast<float>(cfg.chassisHalfExtent.y);
        const float hz = static_cast<float>(cfg.chassisHalfExtent.z);
        float frontAxle = -hz, rearAxle = hz;
        for (const VehicleWheel& w : cfg.wheels) {
            frontAxle = std::max(frontAxle, static_cast<float>(w.position.z));
            rearAxle = std::min(rearAxle, static_cast<float>(w.position.z));
        }
        if (cfg.wheels.empty()) { frontAxle = hz; rearAxle = -hz; }
        const float ground = -hy, floorY = -hy + carve, roofCut = hy - 0.1f;
        JPH::Array<JPH::Vec3> pts;
        auto end = [&](float sign, float axleZ, Real deg) {   // sign +1 = the nose (+z), -1 = the tail
            const float edgeZ = sign * hz;
            if (deg <= 0.0) {   // square: the floor runs to the end
                for (float x : {-hx, hx}) pts.push_back(JPH::Vec3(x, floorY, edgeZ));
            } else {
                const float t = std::tan(JPH::DegreesToRadians(static_cast<float>(std::min(deg, Real(80)))));
                const float over = sign * (edgeZ - axleZ);   // overhang past the axle (>= 0 normally)
                const float lipY = std::min(roofCut, std::max(floorY, ground + std::max(over, 0.0f) * t));
                const float floorEnd = axleZ + sign * std::max(0.0f, (floorY - ground) / t);
                const float fz = sign > 0 ? std::min(floorEnd, edgeZ) : std::max(floorEnd, edgeZ);
                for (float x : {-hx, hx}) {
                    pts.push_back(JPH::Vec3(x, floorY, fz));
                    pts.push_back(JPH::Vec3(x, lipY, edgeZ));
                }
            }
            for (float x : {-hx, hx}) pts.push_back(JPH::Vec3(x, hy, edgeZ));
        };
        end(1.0f, frontAxle, cfg.approachDegrees);
        end(-1.0f, rearAxle, cfg.departureDegrees);
        JPH::ConvexHullShapeSettings hull(pts, 0.03f);
        floorRes = hull.Create();
        if (floorRes.HasError()) return INVALID_VEHICLE;
    } else {
        JPH::Vec3 half = toJolt(cfg.chassisHalfExtent);
        half.SetY(half.GetY() - carve * 0.5f);
        JPH::BoxShapeSettings shapeSettings(half);
        JPH::ShapeSettings::ShapeResult shapeRes = shapeSettings.Create();
        if (shapeRes.HasError()) return INVALID_VEHICLE;
        JPH::RotatedTranslatedShapeSettings floorSettings(
            JPH::Vec3(0, carve * 0.5f, 0), JPH::Quat::sIdentity(), shapeRes.Get());
        floorRes = floorSettings.Create();
        if (floorRes.HasError()) return INVALID_VEHICLE;
    }
    // Lower the centre of mass below the chassis centre so the car resists rolling
    // in corners (the classic anti-tip tweak).
    JPH::OffsetCenterOfMassShapeSettings comSettings(
        JPH::Vec3(0, static_cast<float>(cfg.comOffsetY), 0), floorRes.Get());
    JPH::ShapeSettings::ShapeResult bodyShapeRes = comSettings.Create();
    if (bodyShapeRes.HasError()) return INVALID_VEHICLE;

    JPH::BodyCreationSettings bodySettings(bodyShapeRes.Get(), toJoltR(position),
                                           toJolt(orientation),
                                           JPH::EMotionType::Dynamic, Layers::MOVING);
    bodySettings.mOverrideMassProperties =
        JPH::EOverrideMassProperties::CalculateInertia;
    bodySettings.mMassPropertiesOverride.mMass = static_cast<float>(cfg.mass);
    bodySettings.mFriction = static_cast<float>(cfg.friction);
    if (cfg.dragArea > 0.0) bodySettings.mLinearDamping = 0.0f;   // real aero drag instead (update())
    bodySettings.mAllowSleeping = false;
    JPH::Body* chassis = impl->bodies().CreateBody(bodySettings);
    if (!chassis) return INVALID_VEHICLE;
    impl->bodies().AddBody(chassis->GetID(), JPH::EActivation::Activate);

    JPH::VehicleConstraintSettings vs;
    vs.mUp = JPH::Vec3(0, 1, 0);
    vs.mForward = JPH::Vec3(0, 0, 1);
    // The roll cone: Jolt keeps the chassis up axis inside it with a rotation
    // constraint, so a trip lifts two wheels and drops back rather than going
    // over (tests/test_vehicle_handling.cpp: the slanted kerb at 65 km/h).
    if (cfg.maxPitchRollDegrees < 180.0)
        vs.mMaxPitchRollAngle = JPH::DegreesToRadians(static_cast<float>(cfg.maxPitchRollDegrees));
    for (const VehicleWheel& w : cfg.wheels) {
        JPH::WheelSettingsWV* ws = new JPH::WheelSettingsWV();
        ws->mPosition = toJolt(w.position);
        ws->mRadius = static_cast<float>(w.radius);
        ws->mWidth = static_cast<float>(w.width);
        ws->mSuspensionMinLength = static_cast<float>(w.suspensionMin);
        ws->mSuspensionMaxLength = static_cast<float>(w.suspensionMax);
        ws->mSuspensionSpring.mFrequency = static_cast<float>(w.suspensionFrequency);
        ws->mSuspensionSpring.mDamping = static_cast<float>(w.suspensionDamping);
        ws->mMaxSteerAngle = w.steered
            ? JPH::DegreesToRadians(static_cast<float>(cfg.maxSteerDegrees))
            : 0.0f;
        {   // brake balance: brakeTorque is the per-wheel average; the front axle takes brakeFrontBias of it
            int nFront = 0, nRear = 0;
            Real lo = 1e30, hi = -1e30;
            for (const VehicleWheel& o : cfg.wheels) { lo = std::min(lo, o.position.z); hi = std::max(hi, o.position.z); }
            const Real mid = 0.5 * (lo + hi);
            for (const VehicleWheel& o : cfg.wheels) (o.position.z > mid ? nFront : nRear) += 1;
            const Real total = cfg.brakeTorque * static_cast<Real>(cfg.wheels.size());
            const Real bias = std::clamp(cfg.brakeFrontBias, Real(0), Real(1));
            Real t = cfg.brakeTorque;
            if (nFront > 0 && nRear > 0)
                t = w.position.z > mid ? total * bias / nFront : total * (1.0 - bias) / nRear;
            ws->mMaxBrakeTorque = static_cast<float>(t);
        }
        // The lateral slip curve at the config's grip (Jolt's shape: a peak
        // at 3 degrees of slip, 85 % of it once sliding past 20).
        ws->mLateralFriction.Clear();
        ws->mLateralFriction.AddPoint(0.0f, 0.0f);
        ws->mLateralFriction.AddPoint(3.0f, static_cast<float>(cfg.lateralGrip));
        ws->mLateralFriction.AddPoint(20.0f, static_cast<float>(cfg.lateralGrip * 0.85));
        ws->mMaxHandBrakeTorque =
            w.handBrake ? static_cast<float>(cfg.handBrakeTorque) : 0.0f;
        vs.mWheels.push_back(ws);
    }

    // Anti-roll bars: one per axle, pairing the wheels that share a z (an
    // axle line) on opposite sides.
    if (cfg.antiRollStiffness > 0.0) {
        for (int i = 0; i < static_cast<int>(cfg.wheels.size()); ++i) {
            for (int j = i + 1; j < static_cast<int>(cfg.wheels.size()); ++j) {
                const Vec3& a = cfg.wheels[i].position;
                const Vec3& b = cfg.wheels[j].position;
                if (std::fabs(a.z - b.z) > 0.10 || a.x * b.x >= 0.0) continue;
                JPH::VehicleAntiRollBar bar;
                bar.mLeftWheel = a.x > b.x ? i : j;
                bar.mRightWheel = a.x > b.x ? j : i;
                bar.mStiffness = static_cast<float>(cfg.antiRollStiffness);
                vs.mAntiRollBars.push_back(bar);
            }
        }
    }

    JPH::WheeledVehicleControllerSettings* controller;
    if (cfg.twoWheeler) {
        JPH::MotorcycleControllerSettings* bike = new JPH::MotorcycleControllerSettings();
        bike->mMaxLeanAngle = JPH::DegreesToRadians(static_cast<float>(cfg.maxLeanDegrees));
        // THE LEAN SPRING, sized to this bike. Jolt's defaults (5000 / 1000) suit its sample's heavy hull; on a
        // narrow box (roll inertia ~12 kg m^2 for a 220 kg motorcycle) one step of that damping overshot the roll
        // rate and the bike flipped on touchdown. Stiff enough to beat gravity's pull at the centre of mass
        // (m g h per radian, with margin); damped so a 60 Hz step takes at most ~40% of the roll rate off.
        const float m = static_cast<float>(cfg.mass);
        const float wx = 2.0f * static_cast<float>(cfg.chassisHalfExtent.x);
        const float hy = 2.0f * static_cast<float>(cfg.chassisHalfExtent.y);
        const float rollInertia = m / 12.0f * (wx * wx + hy * hy);
        bike->mLeanSpringConstant = 2.5f * m * 9.81f * (0.5f * hy + 0.3f);
        bike->mLeanSpringDamping = 0.4f * rollInertia * 60.0f;
        controller = bike;
    } else {
        controller = new JPH::WheeledVehicleControllerSettings();
    }
    controller->mEngine.mMaxTorque = static_cast<float>(cfg.engineTorque);
    controller->mEngine.mMaxRPM = static_cast<float>(cfg.maxRPM);
    controller->mEngine.mAngularDamping = static_cast<float>(cfg.engineDamping);
    controller->mEngine.mInertia = static_cast<float>(cfg.engineInertia);

    // ONE DIFFERENTIAL PER DRIVEN AXLE (VehicleConfig drivetrain): driven wheels grouped by their z, the
    // left one the larger x (as the anti-roll bars take it), front axles those ahead of the axles' middle.
    struct Axle { Real z; std::vector<int> wheels; };
    std::vector<Axle> axles;
    for (int i = 0; i < static_cast<int>(cfg.wheels.size()); ++i) {
        if (!cfg.wheels[i].driven) continue;
        const Real z = cfg.wheels[i].position.z;
        Axle* hit = nullptr;
        for (Axle& a : axles) if (std::fabs(a.z - z) < 0.10) { hit = &a; break; }
        if (hit) hit->wheels.push_back(i);
        else axles.push_back({z, {i}});
    }
    Real zMid = 0.0;
    {
        Real lo = 1e30, hi = -1e30;
        for (const VehicleWheel& w : cfg.wheels) { lo = std::min(lo, w.position.z); hi = std::max(hi, w.position.z); }
        if (!cfg.wheels.empty()) zMid = 0.5 * (lo + hi);
    }
    std::vector<char> diffFront;
    bool anyFront = false, anyRear = false;
    for (const Axle& a : axles) {
        int left = a.wheels.front(), right = a.wheels.front();
        for (int i : a.wheels) {
            if (cfg.wheels[i].position.x > cfg.wheels[left].position.x) left = i;
            if (cfg.wheels[i].position.x < cfg.wheels[right].position.x) right = i;
        }
        JPH::VehicleDifferentialSettings d;
        d.mLeftWheel = left;
        d.mRightWheel = right == left ? -1 : right;
        d.mLimitedSlipRatio = static_cast<float>(cfg.axleLimitedSlip);
        controller->mDifferentials.push_back(d);
        const bool front = a.z > zMid;
        diffFront.push_back(front ? 1 : 0);
        (front ? anyFront : anyRear) = true;
    }
    float share = cfg.frontDriveShare >= 0.0 ? static_cast<float>(std::clamp(cfg.frontDriveShare, Real(0), Real(1)))
                                             : (anyFront && anyRear ? 0.5f : (anyFront ? 1.0f : 0.0f));
    // THE CENTRE COUPLING. Jolt's between-differentials limited slip sends ALL torque to the slower axle once
    // the other spins past the ratio -- at its default 1.4 a "rear-drive" car handed its torque to the fronts
    // the moment the rears slipped, and drove as a 4x4 (measured: RWD, FWD and 4WD climbed identically). A
    // one-axle split therefore runs it OPEN (FLT_MAX), as a part-time 4x4's transfer case in 2WD does.
    const bool oneAxle = share <= 0.001f || share >= 0.999f;
    controller->mDifferentialLimitedSlipRatio =
        oneAxle || cfg.centerLimitedSlip >= 1e29 ? FLT_MAX : static_cast<float>(cfg.centerLimitedSlip);
    // GEARBOX (VehicleConfig): quicker shifts, optional ratios
    controller->mTransmission.mSwitchTime = static_cast<float>(cfg.shiftTime);
    controller->mTransmission.mClutchReleaseTime = static_cast<float>(cfg.clutchReleaseTime);
    controller->mTransmission.mSwitchLatency = static_cast<float>(cfg.shiftLatency);
    if (!cfg.gearRatios.empty()) {
        controller->mTransmission.mGearRatios.clear();
        for (Real g : cfg.gearRatios) controller->mTransmission.mGearRatios.push_back(static_cast<float>(g));
    }
    auto applyShare = [](JPH::Array<JPH::VehicleDifferentialSettings>& diffs, const std::vector<char>& isFront, float frontShare) {
        int nf = 0, nr = 0;
        for (char f : isFront) (f ? nf : nr) += 1;
        float fs = frontShare;
        if (nf == 0) fs = 0.0f;
        if (nr == 0) fs = 1.0f;
        for (std::size_t i = 0; i < diffs.size(); ++i)
            diffs[i].mEngineTorqueRatio = isFront[i] ? (nf ? fs / nf : 0.0f) : (nr ? (1.0f - fs) / nr : 0.0f);
    };
    applyShare(controller->mDifferentials, diffFront, share);
    vs.mController = controller;

    JPH::VehicleConstraint* constraint = new JPH::VehicleConstraint(*chassis, vs);
    // Cast the wheel's actual CYLINDER, not a single ray. A ray only samples
    // straight down from the hub, so a kerb's vertical face was invisible to
    // the suspension and the chassis just rammed it — the "car stops dead at a
    // kerb" bug. The cylinder cast sees the step's edge, rides the contact up,
    // and the car mounts kerb-height steps; walls still read as walls because
    // their contact normal is horizontal (and the chassis box still collides).
    constraint->SetVehicleCollisionTester(
        new JPH::VehicleCollisionTesterCastCylinder(Layers::MOVING));
    impl->physicsSystem.AddConstraint(constraint);
    impl->physicsSystem.AddStepListener(constraint);

    Impl::Vehicle v;
    v.constraint = constraint;
    v.body = chassis->GetID();
    v.wheels = static_cast<int>(cfg.wheels.size());
    v.maxSteerRad = JPH::DegreesToRadians(static_cast<float>(cfg.maxSteerDegrees));
    v.yawAssist = static_cast<float>(std::max(Real(0), cfg.yawAssist));
    v.diffFront = diffFront;
    v.frontShare = share;
    v.centerLimitedSlip = cfg.centerLimitedSlip >= 1e29 ? FLT_MAX : static_cast<float>(cfg.centerLimitedSlip);
    v.dragArea = static_cast<float>(std::max(Real(0), cfg.dragArea));
    v.downforce = static_cast<float>(std::max(Real(0), cfg.downforce));
    impl->contacts.watch(chassis->GetID().GetIndexAndSequenceNumber(), true);   // its scrapes (ADR-0353)
    v.mass = static_cast<float>(cfg.mass);
    v.tractionSplit = cfg.tractionSplit;
    v.appliedShare = share;
    for (const VehicleWheel& w : cfg.wheels) v.wheelRear.push_back(w.position.z < zMid ? 1 : 0);   // (the drift's)
    // The assist's yaw-rate cap: the grip on a 0.85 road (the city's), with
    // 10 % in hand so it only ever trims a slide, never a cornering car.
    v.gripAccel = static_cast<float>(1.1 * cfg.lateralGrip * std::sqrt(0.85) * 9.81);
    if (!cfg.wheels.empty()) {
        Real zMin = cfg.wheels.front().position.z, zMax = zMin;
        for (const VehicleWheel& w : cfg.wheels) {
            zMin = std::min(zMin, w.position.z);
            zMax = std::max(zMax, w.position.z);
        }
        v.wheelbase = static_cast<float>(std::max(Real(1.0), zMax - zMin));
    }
    v.driftRearGrip = static_cast<float>(cfg.driftRearGrip);
    v.driftSlipRad = static_cast<float>(cfg.driftSlipDegrees * DEG_TO_RAD);
    v.driftMinSpeed = static_cast<float>(cfg.driftMinSpeed);
    impl->vehicles.push_back(std::move(v));
    return static_cast<VehicleId>(impl->vehicles.size() - 1);
}

void PhysicsWorld::removeVehicle(VehicleId id) {
    if (!impl || id >= impl->vehicles.size()) return;
    Impl::Vehicle& v = impl->vehicles[id];
    if (v.constraint) {
        impl->physicsSystem.RemoveStepListener(v.constraint.GetPtr());
        impl->physicsSystem.RemoveConstraint(v.constraint.GetPtr());
        v.constraint = nullptr;
    }
    if (!v.body.IsInvalid()) {
        impl->bodies().RemoveBody(v.body);
        impl->bodies().DestroyBody(v.body);
        v.body = JPH::BodyID();
    }
}

void PhysicsWorld::setVehicleInput(VehicleId id, Real forward, Real right,
                                   Real brake, Real handBrake) {
    if (!impl || id >= impl->vehicles.size()) return;
    JPH::VehicleConstraint* c = impl->vehicles[id].constraint.GetPtr();
    if (!c) return;
    auto* wc = static_cast<JPH::WheeledVehicleController*>(c->GetController());
    wc->SetDriverInput(static_cast<float>(forward), static_cast<float>(right),
                       static_cast<float>(brake), static_cast<float>(handBrake));
    impl->vehicles[id].steer = static_cast<float>(std::clamp(right, Real(-1), Real(1)));
    impl->vehicles[id].throttle = static_cast<float>(forward);
    impl->vehicles[id].handBrake = static_cast<float>(handBrake);
    impl->vehicles[id].brake = static_cast<float>(brake);
    // Throttle/steer is meaningless on a sleeping body — wake it.
    if (forward != 0.0 || right != 0.0 || brake != 0.0 || handBrake != 0.0)
        impl->bodies().ActivateBody(impl->vehicles[id].body);
}

// --- drift (ADR-0236) --------------------------------------------------------

void PhysicsWorld::setVehicleDriftEnabled(VehicleId id, bool on) {
    if (!impl || id >= impl->vehicles.size()) return;
    Impl::Vehicle& v = impl->vehicles[id];
    if (!v.constraint) return;
    v.driftEnabled = on;
    if (!on) { v.drifting = false; v.rearGrip = v.frontGrip = 1.0f; }
    // the tyres' grip, scaled per wheel each step (front / rear) -- Jolt's own rule otherwise
    auto* wc = static_cast<JPH::WheeledVehicleController*>(v.constraint->GetController());
    Impl* im = impl.get();
    const std::size_t index = id;
    wc->SetTireMaxImpulseCallback([im, index](JPH::uint wheel, float& outLong, float& outLat, float suspension,
                                              float longFriction, float latFriction, float, float, float) {
        const Impl::Vehicle& veh = im->vehicles[index];
        const bool rear = wheel < veh.wheelRear.size() && veh.wheelRear[wheel];
        outLong = longFriction * suspension;
        outLat = latFriction * suspension * (rear ? veh.rearGrip : veh.frontGrip);
    });
}

PhysicsWorld::DriftState PhysicsWorld::vehicleDrift(VehicleId id) const {
    DriftState d;
    if (!impl || id >= impl->vehicles.size()) return d;
    const Impl::Vehicle& v = impl->vehicles[id];
    d.drifting = v.drifting;
    d.slipDeg = JPH::RadiansToDegrees(v.slip);
    d.time = v.driftTime;
    d.boost = v.boost;
    d.boosting = v.boosting;
    return d;
}

void PhysicsWorld::boostVehicle(VehicleId id) {
    if (!impl || id >= impl->vehicles.size()) return;
    Impl::Vehicle& v = impl->vehicles[id];
    if (v.boost < 0.1f || v.boosting > 0) return;
    v.boosting = 2.5f * v.boost;   // a full bank is 2.5 s of burst
    v.boost = 0;
}

void PhysicsWorld::applyDrift(std::size_t index, float dt) {
    Impl::Vehicle& v = impl->vehicles[index];
    if (!v.driftEnabled || !v.constraint) return;
    JPH::BodyInterface& bi = impl->bodies();
    const JPH::Quat q = bi.GetRotation(v.body);
    const JPH::Vec3 fwd = q * JPH::Vec3(0, 0, 1);
    JPH::Vec3 vel = bi.GetLinearVelocity(v.body);
    const JPH::Vec3 flatV(vel.GetX(), 0, vel.GetZ());
    const float speed = flatV.Length();
    const float headYaw = std::atan2(fwd.GetX(), fwd.GetZ());
    const float travelYaw = speed > 0.5f ? std::atan2(flatV.GetX(), flatV.GetZ()) : headYaw;
    auto wrap = [](float a) { return std::remainder(a, 2.0f * JPH::JPH_PI); };
    v.slip = speed > 2.0f ? wrap(headYaw - travelYaw) : 0.0f;
    const float travelRate = v.haveTravel ? wrap(travelYaw - v.lastTravelYaw) / std::max(dt, 1e-4f) : 0.0f;
    v.lastTravelYaw = travelYaw;
    v.haveTravel = true;
    float m = 1500.0f;
    {
        JPH::BodyLockRead lock(impl->physicsSystem.GetBodyLockInterface(), v.body);
        if (lock.Succeeded() && lock.GetBody().GetMotionProperties())
            m = 1.0f / std::max(lock.GetBody().GetMotionProperties()->GetInverseMass(), 1e-6f);
    }
    // the boost: a push along the nose for as long as it lasts
    if (v.boosting > 0) {
        v.boosting = std::max(0.0f, v.boosting - dt);
        bi.AddForce(v.body, fwd * (m * 7.0f));
    }
    // INTO A SLIDE: a handbrake tap while steering at speed -- or, Burnout-style (Glenn, 2026-11-06: "slam on the
    // break and then simply turn your car into a drift"), the brake hard on with the wheel turned well over
    const bool flick = v.handBrake > 0.5f && std::fabs(v.steer) > 0.3f;
    const bool stab = v.brake > 0.6f && std::fabs(v.steer) > 0.45f;
    if (!v.drifting && (flick || stab) && speed > v.driftMinSpeed) {
        v.drifting = true;
        v.driftTime = 0;
        v.holdSpeed = speed;
    }
    if (!v.drifting) { v.rearGrip = v.frontGrip = 1.0f; return; }
    v.driftTime += dt;
    v.boost = std::min(1.0f, v.boost + dt * 0.25f);
    // OUT: straightened up and nearly straight again, too slow, or spun past saving
    if ((std::fabs(v.steer) < 0.15f && std::fabs(v.slip) < JPH::DegreesToRadians(10.0f)) || speed < 6.0f ||
        std::fabs(v.slip) > JPH::DegreesToRadians(100.0f)) {
        v.drifting = false;
        v.rearGrip = v.frontGrip = 1.0f;
        return;
    }
    v.rearGrip = v.driftRearGrip;
    v.frontGrip = 0.9f;
    // hold the slip the steering asks for: the body yaws at the travel's rate plus a pull toward the target
    const float target = -v.steer * v.driftSlipRad;
    const float wantRate = travelRate + 3.0f * wrap(target - v.slip);
    const JPH::Vec3 up(0, 1, 0);
    const float yawRate = bi.GetAngularVelocity(v.body).Dot(up);
    const JPH::Mat44 invI = bi.GetInverseInertia(v.body);
    const float invIup = (invI * up).Dot(up);
    if (invIup > 1e-9f) bi.AddTorque(v.body, up * (6.0f * (wantRate - yawRate) / invIup));
    // THE CARVE: a slide is turning, not just sliding -- the travel swings toward where the nose points, harder the
    // further round it is (an arcade drift's tight line; the tyres alone left a 55 m arc at 30 degrees)
    if (speed > 0.5f) {
        const JPH::Vec3 dir = flatV / speed;
        const JPH::Vec3 side = JPH::Vec3(0, 1, 0).Cross(dir);   // the travel's left
        const float toward = std::sin(v.slip);                   // + : the nose is round to the left
        bi.AddForce(v.body, side * (m * 14.0f * toward));
    }
    // keep the slide's speed on the throttle (it bleeds slowly), let it go off it
    v.holdSpeed *= 1.0f - 0.04f * dt;
    if (v.throttle > 0.3f && speed < v.holdSpeed && speed > 0.5f) {
        const float push = std::min(8.0f, 4.0f * (v.holdSpeed - speed));
        bi.AddForce(v.body, flatV.Normalized() * (m * push));
    }
}

void PhysicsWorld::resetVehicleUpright(VehicleId id, Real lift) {
    if (!impl || id >= impl->vehicles.size()) return;
    JPH::BodyID b = impl->vehicles[id].body;
    if (b.IsInvalid()) return;
    JPH::BodyInterface& bi = impl->bodies();
    // Keep the heading (yaw about world Y), drop the pitch/roll that flipped it.
    JPH::Vec3 fwd = bi.GetRotation(b).RotateAxisZ();      // local +Z (forward) in world
    float yaw = std::atan2(fwd.GetX(), fwd.GetZ());
    JPH::Quat upright = JPH::Quat::sRotation(JPH::Vec3::sAxisY(), yaw);
    JPH::RVec3 pos = bi.GetPosition(b);
    bi.SetPositionAndRotation(b, pos + JPH::RVec3(0, static_cast<float>(lift), 0), upright,
                              JPH::EActivation::Activate);
    bi.SetLinearVelocity(b, JPH::Vec3::sZero());
    bi.SetAngularVelocity(b, JPH::Vec3::sZero());
}

Vec3 PhysicsWorld::vehiclePosition(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return Vec3();
    return fromJolt(impl->bodies().GetPosition(impl->vehicles[id].body));
}

Quat PhysicsWorld::vehicleOrientation(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return Quat();
    return fromJolt(impl->bodies().GetRotation(impl->vehicles[id].body));
}

Vec3 PhysicsWorld::vehicleVelocity(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return Vec3();
    return fromJolt(impl->bodies().GetLinearVelocity(impl->vehicles[id].body));
}

int PhysicsWorld::vehicleWheelCount(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return 0;
    return impl->vehicles[id].wheels;
}

Mat4 PhysicsWorld::wheelTransform(VehicleId id, int wheel) const {
    if (!impl || id >= impl->vehicles.size()) return Mat4::identity();
    const JPH::VehicleConstraint* c = impl->vehicles[id].constraint.GetPtr();
    if (!c || wheel < 0 || wheel >= impl->vehicles[id].wheels) return Mat4::identity();
    // The wheel's own axes are the chassis's: its axle on X, Y up, Z ahead. (Jolt's "right" is forward x up, which is
    // -X here: named +X, the wheel came back turned half round -- invisible on a plain cylinder, not on an alloy.)
    JPH::Mat44 m = c->GetWheelWorldTransform(static_cast<JPH::uint>(wheel),
                                             -JPH::Vec3::sAxisX(), JPH::Vec3::sAxisY());
    return fromJolt(m);
}

PhysicsBodyId PhysicsWorld::vehicleBody(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return INVALID_PHYSICS_BODY;
    return impl->vehicles[id].body.GetIndexAndSequenceNumber();
}

void PhysicsWorld::optimizeBroadPhase() {
    if (impl) impl->physicsSystem.OptimizeBroadPhase();
}

// The yaw assist (VehicleConfig::yawAssist): damp the chassis' yaw rate in
// excess of the steered one. Jolt turns a wheel by -right * lock about the
// up axis, so +steer is a NEGATIVE yaw about up (the lab's sign probe: "+steer
// turns toward -x" with forward +z); the Ackermann target is v tan(delta) / L,
// capped at the yaw rate gripAccel allows at this speed (~2 g at the default
// lateralGrip 2.0: 1.1 * grip * sqrt(0.85) g, set in addVehicle).
void PhysicsWorld::applyYawAssist(std::size_t index) {
    Impl::Vehicle& v = impl->vehicles[index];
    if (v.yawAssist <= 0.0f || !v.constraint) return;
    bool grounded = false;
    for (const JPH::Wheel* w : v.constraint->GetWheels())
        if (w->HasContact()) { grounded = true; break; }
    if (!grounded) return;
    JPH::BodyInterface& bi = impl->bodies();
    const JPH::Quat q = bi.GetRotation(v.body);
    const JPH::Vec3 up = q * JPH::Vec3(0, 1, 0);
    const JPH::Vec3 fwd = q * JPH::Vec3(0, 0, 1);
    const float speed = bi.GetLinearVelocity(v.body).Dot(fwd);
    if (std::fabs(speed) < 3.0f) return;             // parking: leave it alone
    const float yawRate = bi.GetAngularVelocity(v.body).Dot(up);
    const float delta = -v.steer * v.maxSteerRad;
    float target = speed * std::tan(delta) / v.wheelbase;
    const float gripLimit = v.gripAccel / std::fabs(speed);
    target = std::clamp(target, -gripLimit, gripLimit);
    float excess = yawRate - target;
    // Lagging the steered rate on the same side is the driver's business
    // (turn-in, understeer): the assist never adds yaw.
    if (target != 0.0f && yawRate * target >= 0.0f && std::fabs(yawRate) < std::fabs(target))
        excess = 0.0f;
    if (std::fabs(excess) < 0.02f) return;           // a dead band: noise is not a spin
    const JPH::Mat44 invI = bi.GetInverseInertia(v.body);
    const float invIup = (invI * up).Dot(up);
    if (invIup <= 1e-9f) return;
    bi.AddTorque(v.body, up * (-v.yawAssist * excess / invIup));
}

namespace {
// Write a front/rear torque split onto the differentials (each axle's share divided among its differentials).
float writeDriveShare(JPH::WheeledVehicleController* wc, const std::vector<char>& diffFront, float share) {
    JPH::Array<JPH::VehicleDifferentialSettings>& diffs = wc->GetDifferentials();
    int nf = 0, nr = 0;
    for (char f : diffFront) (f ? nf : nr) += 1;
    float fs = std::clamp(share, 0.0f, 1.0f);
    if (nf == 0) fs = 0.0f;
    if (nr == 0) fs = 1.0f;
    for (std::size_t i = 0; i < diffs.size() && i < diffFront.size(); ++i)
        diffs[i].mEngineTorqueRatio = diffFront[i] ? (nf ? fs / nf : 0.0f) : (nr ? (1.0f - fs) / nr : 0.0f);
    return fs;
}
}  // namespace

void PhysicsWorld::setVehicleFrontDriveShare(VehicleId id, Real share) {
    if (!impl || id >= impl->vehicles.size()) return;
    Impl::Vehicle& v = impl->vehicles[id];
    if (!v.constraint) return;
    auto* wc = static_cast<JPH::WheeledVehicleController*>(v.constraint->GetController());
    const float fs = writeDriveShare(wc, v.diffFront, static_cast<float>(share));
    // the centre coupling: open with one axle driven, limited-slip in 4WD (see addVehicle)
    wc->SetDifferentialLimitedSlipRatio(fs <= 0.001f || fs >= 0.999f ? FLT_MAX : v.centerLimitedSlip);
    v.frontShare = fs;
    v.appliedShare = fs;
}

// THE TRACTION SPLIT (VehicleConfig::tractionSplit): in 4WD, an axle with no tyre touching hands its torque to
// the axle that has one; both down (or both up), the driver's split.
void PhysicsWorld::applyTractionSplit(std::size_t index) {
    Impl::Vehicle& v = impl->vehicles[index];
    if (!v.tractionSplit || !v.constraint) return;
    float want = v.frontShare;
    if (v.frontShare > 0.001f && v.frontShare < 0.999f) {
        auto* wc = static_cast<JPH::WheeledVehicleController*>(v.constraint->GetController());
        const JPH::Array<JPH::VehicleDifferentialSettings>& diffs = wc->GetDifferentials();
        bool frontDown = false, rearDown = false;
        for (std::size_t i = 0; i < diffs.size() && i < v.diffFront.size(); ++i)
            for (int wi : {diffs[i].mLeftWheel, diffs[i].mRightWheel})
                if (wi >= 0 && v.constraint->GetWheel(static_cast<JPH::uint>(wi))->HasContact())
                    (v.diffFront[i] ? frontDown : rearDown) = true;
        if (frontDown && !rearDown) want = 1.0f;
        else if (rearDown && !frontDown) want = 0.0f;
    }
    if (want != v.appliedShare) {
        writeDriveShare(static_cast<JPH::WheeledVehicleController*>(v.constraint->GetController()), v.diffFront, want);
        v.appliedShare = want;
    }
}

Real PhysicsWorld::vehicleFrontDriveShare(VehicleId id) const {
    if (!impl || id >= impl->vehicles.size()) return 0.0;
    return impl->vehicles[id].frontShare;
}

PhysicsWorld::VehicleTelemetry PhysicsWorld::vehicleTelemetry(VehicleId id) const {
    VehicleTelemetry t;
    if (!impl || id >= impl->vehicles.size()) return t;
    const Impl::Vehicle& v = impl->vehicles[id];
    if (!v.constraint) return t;
    const JPH::BodyInterface& bi = impl->bodies();
    const JPH::Vec3 fwd = bi.GetRotation(v.body) * JPH::Vec3(0, 0, 1);
    t.speed = bi.GetLinearVelocity(v.body).Dot(fwd);
    const auto* wc = static_cast<const JPH::WheeledVehicleController*>(v.constraint->GetController());
    t.rpm = wc->GetEngine().GetCurrentRPM();
    t.gear = wc->GetTransmission().GetCurrentGear();
    for (int i = 0; i < v.wheels; ++i) {
        const JPH::Wheel* w = v.constraint->GetWheel(static_cast<JPH::uint>(i));
        t.wheelSpin.push_back(w->GetAngularVelocity());
        t.wheelContact.push_back(w->HasContact() ? 1 : 0);
        t.wheelSlip.push_back(static_cast<const JPH::WheelWV*>(w)->mLongitudinalSlip);
    }
    return t;
}

// AERO DRAG (VehicleConfig::dragArea): 0.5 rho CdA |v| v against the chassis' motion, each step.
void PhysicsWorld::applyAeroDrag(std::size_t index) {
    Impl::Vehicle& v = impl->vehicles[index];
    if (v.dragArea <= 0.0f || !v.constraint) return;
    JPH::BodyInterface& bi = impl->bodies();
    const JPH::Vec3 vel = bi.GetLinearVelocity(v.body);
    const float speed = vel.Length();
    if (speed < 0.1f) return;
    bi.AddForce(v.body, vel * (-0.5f * 1.225f * v.dragArea * speed));
}

// DOWNFORCE (VehicleConfig::downforce): mass x g x downforce x (v / 100 km/h)^2, capped at 1 g, down the chassis' up
// axis while a wheel touches -- so it presses the tyres onto the road, never pulls a car off a wall it climbs.
void PhysicsWorld::applyDownforce(std::size_t index) {
    Impl::Vehicle& v = impl->vehicles[index];
    if (v.downforce <= 0.0f || !v.constraint) return;
    bool grounded = false;
    for (const JPH::Wheel* w : v.constraint->GetWheels())
        if (w->HasContact()) { grounded = true; break; }
    if (!grounded) return;
    JPH::BodyInterface& bi = impl->bodies();
    const float speed = bi.GetLinearVelocity(v.body).Length();
    const float g = std::min(1.0f, v.downforce * (speed / 27.78f) * (speed / 27.78f));
    if (g <= 0.0f) return;
    const JPH::Vec3 up = bi.GetRotation(v.body) * JPH::Vec3(0, 1, 0);
    bi.AddForce(v.body, up * (-v.mass * 9.81f * g));
}

void PhysicsWorld::update(Real deltaTime, int collisionSteps) {
    if (impl) {
        for (std::size_t i = 0; i < impl->vehicles.size(); ++i) {
            applyDrift(i, static_cast<float>(deltaTime));
            if (!impl->vehicles[i].drifting) applyYawAssist(i);   // the slide is the drift's to hold
            applyAeroDrag(i);
            applyDownforce(i);
            applyTractionSplit(i);
        }
        impl->physicsSystem.Update(static_cast<float>(deltaTime), collisionSteps,
                                   &impl->tempAllocator, impl->jobSystem.get());
        impl->contacts.ageIgnored();
        sanitize();
    }
}

// A BODY GONE BAD (Glenn, 2026-11-06: "the doors flew off and the game look like it crashed"): a body whose position or
// velocity is not finite, or that moves faster than anything in the world can (a car past 150 m/s, anything else past
// 1000: a bullet does 300), poisons whatever touches it --
// a walker's ragdoll at NaN hung Jolt's swing-twist solver for good (its ellipse search never ends on NaN). Each step
// such a body is parked far below the world, still and asleep, and reported; it is not removed (a ragdoll's joints
// still hold it).
void PhysicsWorld::sanitize() {
    if (!impl) return;
    JPH::BodyIDVector active;
    impl->physicsSystem.GetActiveBodies(JPH::EBodyType::RigidBody, active);
    JPH::BodyInterface& bi = impl->bodies();
    for (const JPH::BodyID& id : active) {
        const JPH::RVec3 p = bi.GetPosition(id);
        const JPH::Vec3 v = bi.GetLinearVelocity(id), w = bi.GetAngularVelocity(id);
        const bool finite = std::isfinite(p.GetX()) && std::isfinite(p.GetY()) && std::isfinite(p.GetZ()) &&
                            std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ()) &&
                            std::isfinite(w.GetX()) && std::isfinite(w.GetY()) && std::isfinite(w.GetZ());
        const float speed = finite ? v.Length() : 0.0f;
        // (a car past 150 m/s has been flung; a bullet does 300, so anything else only past 1000 -- the cars looked
        // for only among the fast)
        if (finite && speed < 150.0f) continue;
        bool chassis = false;
        for (const Impl::Vehicle& veh : impl->vehicles) chassis |= veh.body == id;
        if (finite && speed < (chassis ? 150.0f : 1000.0f)) continue;
        // a KINEMATIC body is driven (the city's traffic): its velocity is the step its owner moved it, and a jump of
        // a hundred metres reads as six thousand m/s. Not parked (its owner moves it back at once: a fight, every
        // step); reported once, so the jump can be found
        if (bi.GetMotionType(id) != JPH::EMotionType::Dynamic) {
            if (finite && !kinematicJumped_.insert(id.GetIndexAndSequenceNumber()).second) continue;
            SanitizedBody r;
            r.body = id.GetIndexAndSequenceNumber();
            r.finite = finite;
            r.speed = speed;
            r.kinematic = true;
            if (finite) r.position = fromJolt(p);
            sanitized_.push_back(r);
            continue;
        }
        SanitizedBody r;
        r.body = id.GetIndexAndSequenceNumber();
        r.finite = finite;
        r.speed = speed;
        if (finite) r.position = fromJolt(p);
        r.vehicle = chassis;
        sanitized_.push_back(r);
        bi.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        if (chassis && finite) continue;   // (a car flung: stopped where it is, not taken away)
        bi.SetPositionAndRotation(id, JPH::RVec3(0, -100000, 0), JPH::Quat::sIdentity(), JPH::EActivation::DontActivate);
        bi.DeactivateBody(id);
    }
}

std::vector<PhysicsWorld::SanitizedBody> PhysicsWorld::drainSanitized() {
    std::vector<SanitizedBody> out;
    out.swap(sanitized_);
    return out;
}

void PhysicsWorld::ignoreContacts(PhysicsBodyId a, PhysicsBodyId b, int graceSteps) {
    if (!impl || a == INVALID_PHYSICS_BODY || b == INVALID_PHYSICS_BODY) return;
    impl->contacts.ignore(a, b, std::max(1, graceSteps));
}

}  // namespace engine

