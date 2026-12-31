#ifndef RAYTRACER_ENGINE_PHYSICS_WORLD_H
#define RAYTRACER_ENGINE_PHYSICS_WORLD_H

#include "../../rt_math.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <unordered_set>
#include <vector>

namespace engine {

// Thin wrapper that seals Jolt behind a Jolt-free interface (ADR-0012), the same
// way Window seals GLFW: no JPH:: type appears in this header, so engine/game
// code and tests depend only on our own math types. The PhysicsSystem (ECS
// integration, Step C) and tests drive bodies through this.

enum class BodyMotion { Static, Kinematic, Dynamic };

// Opaque handle to a physics body (Jolt's BodyID encoded as a uint32).
using PhysicsBodyId = uint32_t;
constexpr PhysicsBodyId INVALID_PHYSICS_BODY = 0xFFFFFFFFu;

// Opaque handle to a virtual character controller (an index into the world's
// character list). Distinct from PhysicsBodyId — a CharacterVirtual is a
// kinematic collide-and-slide proxy, not a simulated rigid body, so it can step
// up curbs and stairs instead of bouncing off them.
using CharacterId = uint32_t;
constexpr CharacterId INVALID_CHARACTER = 0xFFFFFFFFu;

// Mirrors Jolt's CharacterBase::EGroundState through the Jolt-free seal.
enum class GroundState { OnGround, OnSteepGround, NotSupported, InAir };

// A NEW touch between two bodies, captured from Jolt's ContactListener during
// update() (ADR-0071). Edge-triggered by construction (Jolt's OnContactAdded —
// persisted/resting contacts don't refire), so it is the natural trigger for
// impact reactions: sound cues, hit decals, gameplay damage. `approachSpeed`
// is the closing speed along the contact normal at the touch (m/s) — the
// severity knob.
struct ContactEvent {
    PhysicsBodyId bodyA = INVALID_PHYSICS_BODY;
    PhysicsBodyId bodyB = INVALID_PHYSICS_BODY;
    Vec3 position;       // world-space contact point
    Vec3 normal;         // world-space contact normal
    Real approachSpeed = 0;
    // A SCRAPE (ADR-0353): the touch persists -- reported each step only for a WATCHED body (a vehicle's chassis),
    // with the speed the two surfaces slide past each other at the point
    bool persisted = false;
    Real slideSpeed = 0;
    // A BREAK (ADR-0354): a watched body (a car) met a BREAKABLE one at its breaking speed or more -- the touch was let
    // through (no push back on the car) and the owner of the breakable knocks it loose
    bool broke = false;
};

class JobSystem;   // our thread pool (src/job_system.h)

// A static mesh's collision shape, built ahead (PhysicsWorld::prepareMeshShape) -- opaque.
struct PreparedMeshShape;

class PhysicsWorld {
public:
    PhysicsWorld();
    ~PhysicsWorld();

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    // Pass a JobSystem to run Jolt's step on our shared pool (ADR-0014); leave it
    // null to run single-threaded (the ADR-0012 default — used by unit tests).
    bool initialize(engine::JobSystem* jobSystem = nullptr);
    void shutdown();

    // Body creation. orientation defaults to identity; static bodies are added
    // asleep, dynamic/kinematic active.
    PhysicsBodyId addBox(const Vec3& halfExtent, const Vec3& position,
                         const Quat& orientation, BodyMotion motion,
                         Real restitution = 0.0, Real friction = 0.2,
                         bool lockRotation = false, bool continuous = false);
    PhysicsBodyId addSphere(Real radius, const Vec3& position,
                            const Quat& orientation, BodyMotion motion,
                            Real restitution = 0.0, Real friction = 0.2,
                            bool lockRotation = false);
    PhysicsBodyId addCapsule(Real halfHeight, Real radius, const Vec3& position,
                             const Quat& orientation, BodyMotion motion,
                             Real restitution = 0.0, Real friction = 0.2,
                             bool lockRotation = false, bool continuous = false);
    // A static triangle mesh (terrain, baked geometry). vertices/indices are in
    // world space; the body is always static. Indexed triangles, 3 indices each.
    PhysicsBodyId addMesh(const std::vector<Vec3>& vertices,
                          const std::vector<uint32_t>& indices,
                          const Vec3& position, Real friction = 0.5);
    // TWO-PHASE addMesh: building the shape (its bounding-volume tree -- ~50 ms for a terrain
    // tile) is safe on any thread and touches no world; adding the body is the cheap part and
    // stays on the simulation thread. Null on an empty or degenerate mesh.
    static std::shared_ptr<const PreparedMeshShape> prepareMeshShape(const std::vector<Vec3>& vertices,
                                                                     const std::vector<uint32_t>& indices);
    PhysicsBodyId addPreparedMesh(const PreparedMeshShape& shape, const Vec3& position, Real friction = 0.5);
    void removeBody(PhysicsBodyId id);
    // Live bodies in the world (ADR-0080 gates: "body count back to
    // baseline" after an interior releases). 0 before initialize().
    int bodyCount() const;

    void setLinearVelocity(PhysicsBodyId id, const Vec3& velocity);
    // A hand `across` metres wide goes from `from` along `way`, and gives the first thing it meets a blow of `impulse` (N s) that
    // way, where it meets it. True if that was something that can move; a wall, or what is driven, is in the way. Of somebody's
    // body it is the part it reaches that has the most hanging from it: an arm in front of a chest does not stop it. The hand goes
    // at `speed` (m/s), and sends nothing off faster than that, however light it is; 0 leaves that open.
    bool push(const Vec3& from, const Vec3& way, Real across, Real impulse, Real speed = 0);
    // A dynamic body's weight (its inertia scaled to match) and its air drag (< 0: left as it is). A part knocked off a
    // car is a box of the shape's density -- a door weighed what a slab of water would (ADR-0353).
    void setBodyMass(PhysicsBodyId id, Real kg, Real linearDamping = -1, Real angularDamping = -1);
    Vec3 getLinearVelocity(PhysicsBodyId id) const;

    // Drive a KINEMATIC body toward a target pose over `dt` (Jolt MoveKinematic):
    // the body moves with the velocity needed to arrive, so it pushes dynamic
    // bodies and blocks characters instead of tunnelling. For sim-owned movers
    // (e.g. agent-driven cars) whose pose is decided outside the physics step.
    void moveKinematic(PhysicsBodyId id, const Vec3& position,
                       const Quat& orientation, Real dt);
    // TELEPORT a body: set the pose directly and zero its velocities — no
    // sweep, so nothing on the straight line to the target gets hit. For
    // discontinuous moves (parking a possessed car's proxy far away, respawn):
    // MoveKinematic across such a jump is a one-frame hypersonic sweep that
    // batters everything it passes through.
    void teleport(PhysicsBodyId id, const Vec3& position, const Quat& orientation);
    // False: nothing meets a moving body any more, and no ray finds it, until it is true again
    void setBodyMet(PhysicsBodyId id, bool met);
    Vec3 bodyPosition(PhysicsBodyId id) const;
    Quat bodyOrientation(PhysicsBodyId id) const;

    void setGravity(const Vec3& gravity);
    Real gravity() const;   // how strong it is (m/s2)

    // --- Character controller (CharacterVirtual) -----------------------------
    // A capsule controller that walks the world by collide-and-slide and steps up
    // ledges up to stepHeight (curbs, stairs, low cubes) instead of being blocked
    // by them. `position` is the capsule centre, matching the Capsule collider
    // convention. Returns INVALID_CHARACTER on failure.
    CharacterId addCharacter(Real halfHeight, Real radius, const Vec3& position,
                             Real stepHeight = 0.4, Real maxSlopeDegrees = 50.0);
    void removeCharacter(CharacterId id);
    // Drive the character for one step: `velocity` is the desired horizontal
    // velocity (y is ignored — gravity and ground-sticking are applied here), dt
    // the step length. Call once per fixed update.
    void moveCharacter(CharacterId id, const Vec3& velocity, Real dt);
    // SWIMMING (#43): the caller owns all three axes -- no gravity, no stick-to-floor (the water holds you),
    // but the step-up stays, so a swimmer can climb out onto a shelving bank.
    void moveCharacterFree(CharacterId id, const Vec3& velocity, Real dt);
    // JUMP. moveCharacter owns the vertical axis (and zeroes it on the
    // ground), so a jump cannot be a velocity the caller passes in — it is
    // staged here and consumed by the next moveCharacter, which also releases
    // the ground-stick for that step so the leap isn't sucked back down.
    // Refused (returns false) unless the character is on the ground: no
    // mid-air jumps, no double jumps, without the caller tracking state.
    bool jumpCharacter(CharacterId id, Real speed);
    // The UNGATED half of a jump: stage `upSpeed` for the next moveCharacter whatever the ground state. The
    // player's JumpGate (engine/locomotion.h) decides when it may -- a moment after running off an edge, off
    // steep ground, out of a wedge -- so those rules are tunable and tested there, not buried here.
    void launchCharacter(CharacterId id, Real upSpeed);
    // The ground contact's normal (unit, world); straight up when nothing is under the character.
    Vec3 characterGroundNormal(CharacterId id) const;
    // Would this character's capsule fit with its centre at `centre`? A ledge you can't stand on, a gap
    // you can't rise through, is refused before the move is started (engine/locomotion.h).
    bool characterFitsAt(CharacterId id, const Vec3& centre) const;
    // Resize the capsule (crouch / stand), keeping the FEET planted rather
    // than the centre — a crouch settles down, it doesn't sink into the floor.
    // Returns false when the new capsule would not fit where the character is
    // standing, which is what keeps a crouched player under a ledge crouched.
    bool setCharacterHeight(CharacterId id, Real halfHeight, Real radius);
    Vec3 characterPosition(CharacterId id) const;
    // Whether its last move brought it up against one of `bodies`
    bool characterMeets(CharacterId id, const std::vector<PhysicsBodyId>& bodies) const;
    // IS ANY DYNAMIC BODY (a crate, a ragdoll's block, a car on its wheels) within the box `halfExtent` about `centre`,
    // among what a character can touch? A character with none near can be moved on any thread, alongside others: it
    // pushes nothing (ADR-0562).
    bool dynamicBodyNear(const Vec3& centre, const Vec3& halfExtent) const;
    // ...EVERY MOVING BODY's world box (dynamic and kinematic: a car on its wheels, the city's cars' and walkers' boxes)
    // within the box about `centre`, appended to `out` as (lo, hi) -- what the rain splashes on the tops of (#377)
    // `ids` (optional): each box's body, in the same order
    void movingBodyBoxes(const Vec3& centre, const Vec3& halfExtent, std::vector<std::pair<Vec3, Vec3>>& out,
                         std::vector<PhysicsBodyId>* ids = nullptr) const;
    // MOVING CHARACTERS AT ONCE (ADR-0562): moveCharacter may be called for different characters on different threads
    // while nothing adds, removes or moves a body. Inside a decide (sim_phase.h) a character pushes no body (an impulse's
    // order would follow the threads): one with a dynamic body near is moved after the phase.

    // Cast a ray against every body (static + dynamic). Returns true on hit
    // and fills hitPoint. Powers point-and-teleport (device: "click somewhere
    // and immediately jump there") and any future picking.
    bool castRay(const Vec3& origin, const Vec3& dirAndLength,
                 Vec3& hitPoint) const;
    // ...and what it hit: the surface normal there (unit, facing the ray), the body, and whether that body
    // is a simulated one (a crate, a car) -- what a climber can't hold on to.
    struct RayHit {
        Vec3 point;
        Vec3 normal{0, 1, 0};
        PhysicsBodyId body = INVALID_PHYSICS_BODY;
        bool dynamic = false;
    };
    // `ignore`: a body the ray passes through (the player's own car, for `aim?`)
    bool castRayHit(const Vec3& origin, const Vec3& dirAndLength, RayHit& hit,
                    PhysicsBodyId ignore = INVALID_PHYSICS_BODY) const;
    bool castRayHit(const Vec3& origin, const Vec3& dirAndLength, RayHit& hit, const std::vector<PhysicsBodyId>& ignore) const;
    Vec3 characterVelocity(CharacterId id) const;
    // WHAT A BOX SWEPT ALONG A LINE MEETS FIRST (ADR-0451: what is in a driver's way). The box (half extents
    // `halfExtent`, turned by `orientation`, its middle at `from`) moved by `motion`, against everything that MOVES --
    // every dynamic and kinematic body (the moving layer) and every character's capsule -- and never the fixed world:
    // the ground, the roads, buildings and the fixed street furniture are static bodies, which a swept box would always
    // meet. `ignore` (sorted): bodies passed through (the car's own, the cars the caller already knows of). True when it
    // meets something: the nearest, by how far along `motion` (0: already overlapping at the start).
    struct SweepHit {
        Real fraction = 0;
        Vec3 point;                                 // where it meets it (a character: its middle)
        Vec3 velocity;                              // how the thing met moves
        PhysicsBodyId body = INVALID_PHYSICS_BODY;  // the body met, or none for a character
        bool character = false;
    };
    bool sweepBox(const Vec3& halfExtent, const Vec3& from, const Quat& orientation, const Vec3& motion,
                  const std::vector<PhysicsBodyId>& ignore, SweepHit& out) const;
    // ...EVERYTHING it meets, nearest first (appended to `out`).
    void sweepBoxAll(const Vec3& halfExtent, const Vec3& from, const Quat& orientation, const Vec3& motion,
                     const std::vector<PhysicsBodyId>& ignore, std::vector<SweepHit>& out) const;
    GroundState characterGroundState(CharacterId id) const;
    // The body the character stands on (INVALID_PHYSICS_BODY in the air): what a footstep lands on.
    PhysicsBodyId characterGroundBody(CharacterId id) const;
    // A small tag per body saying what its surface IS to the ear -- engine::ColliderSurface values
    // (components.h); 0 = untagged. Stored on the body, so bodies made outside the ECS (the terrain's
    // collider window) carry one too.
    void setBodySurface(PhysicsBodyId id, uint8_t surface);
    uint8_t bodySurface(PhysicsBodyId id) const;
    void setCharacterPosition(CharacterId id, const Vec3& position);

    // --- Ragdoll (Jolt Ragdoll) ---------------------------------------------
    // A body gone limp: boxes joined by swing-twist joints or hinges (engine/block_body.h's ten blocks, for a person),
    // simulated with the world and colliding with it, never with itself at a joint. Parts are listed parents
    // first; each joint is a world point with the axis from parent to child, limited to `swingDeg` off it and
    // `twistDeg` round it.
    using RagdollId = uint32_t;
    static constexpr RagdollId INVALID_RAGDOLL = 0xFFFFFFFFu;
    struct RagdollPart {
        Vec3 halfExtent;
        Vec3 position;
        Quat orientation;
        Real mass = 5;
        int parent = -1;
        Vec3 joint;                 // world, where it meets its parent
        Vec3 twistAxis{0, -1, 0};   // world, parent -> child
        Real swingDeg = 45, twistDeg = 20;
        // A HINGE instead (an elbow, a knee): turning only about hingeAxis (world), between the limits -- degrees
        // from where it is made, + turning the child right-handed about the axis
        bool hinge = false;
        Vec3 hingeAxis{1, 0, 0};
        Real hingeMinDeg = 0, hingeMaxDeg = 0;
        Real hingeFriction = 0;   // N m it takes to turn it (a joint's own stiffness: a limp knee still holds a little)
        // A SOLID of its own shape instead of a box (ADR-0827): the closed shape round these points, in its own space, whose
        // origin is at `position`. Its joint goes `ahead`, `aside` and `round`, either way (radians), from where two frames
        // are one: x the way the part points, z what it goes ahead about (world, as it is made: `own` turns with the part,
        // `middle` with its parent). Parts that touch as they are made pass through each other.
        std::vector<Vec3> hull;
        Quat own, middle;
        Real ahead = 0, aside = 0, round = 0;
        Real stiff = 0;             // N m it takes to turn it
        Real strong = 0;            // N m its muscles pull with at most (flexRagdoll); 0: it has none. A body with muscles
                                    // does not meet itself: the movement it does keeps its parts apart
        Vec3 velocity, spin;        // how it moves as it is made, besides the whole's (m/s, radians/s)
    };
    RagdollId addRagdoll(const std::vector<RagdollPart>& parts, const Vec3& velocity);
    // Where the middle of the weight of a part with that `hull` is (the middle of the points, if they make no solid)
    Vec3 middleOfHull(const std::vector<Vec3>& hull) const;
    void removeRagdoll(RagdollId id);
    // A part as a body of the world
    PhysicsBodyId ragdollBody(RagdollId id, int part) const;
    // A part's pose now (false for a removed ragdoll or a bad index).
    bool ragdollPart(RagdollId id, int part, Vec3& position, Quat& orientation) const;
    // The fastest any of its parts moves (m/s): how settled it is.
    Real ragdollSpeed(RagdollId id) const;
    // ITS MUSCLES (ADR-0828), for one whose parts are `strong`. Every joint pulls towards having its parts turned as `turned`
    // (world, one a part), as a spring that swings `quick` radians a second and is damped so that it does not swing past, with
    // no more than its strength. A spring comes 2 / quick seconds late. `quick`: one a part. `recorded`: where that asks for more
    // than a joint's range, the joint goes there. Otherwise it stops at the end of its range.
    void flexRagdoll(RagdollId id, const std::vector<Quat>& turned, const std::vector<Real>& quick, bool recorded);
    // ...and its first part is carried from outside, as its legs would: to `at` by the end of the next step, and turned towards
    // `turned` (a spring too: it comes late).
    struct Carried {
        Vec3 at;
        Quat turned;
        Real quick = 0, quickAside = 0;   // how readily, up and down and turning; and sideways (radians a second)
        Real up = 0, aside = 0;           // with at most that much force (N)
        Real upright = 0;                 // ...and torque (N m). 0 of all three: nothing carries it
        Real round = 0, quickRound = 0;   // ...but about its own length with no more than this, and as readily as that (0: as `quick`)
        Quat stands;                      // how it is turned when that is straight up
        Vec3 pushed;                      // a force besides (N), for the next step
    };
    void carryRagdoll(RagdollId id, const Carried& how, Real dt);
    // How hard that held it up over the last step (N): the rest of its weight, it stands on. Nothing: not carried
    std::optional<Real> ragdollCarried(RagdollId id) const;
    // How well its parts grip what they touch (0: they slide)
    void gripRagdoll(RagdollId id, Real friction);

    // --- A hanging part (ADR-0826) ------------------------------------------
    // Something small that swings from a thing that moves: a zip's pull, an earring. It is a weight on a joint, and what it
    // hangs from is driven where its owner says. It meets nothing in the world -- no ray, foot or bullet finds it -- and what
    // lies behind it is kept out by how far the joint lets it go. Directions are in the carrier's own space, of length 1.
    using HangingId = uint32_t;
    static constexpr HangingId INVALID_HANGING = 0xFFFFFFFFu;
    struct HangingPart {
        Vec3 along{0, -1, 0};       // from the hinge to its tip, as it was made
        Vec3 away{0, 0, 1};         // out from what lies behind it, at right angles to `along`
        Real length = 0.03;         // to its tip (m): it swings as a rod of that length does
        Real behind = 0, lift = 0, side = 0;   // how far it goes from `along`: towards what is behind it, out, and to a side (radians)
        Real damping = 0;           // 0: it swings for ever .. 1: it only just does not swing past
    };
    HangingId addHanging(const HangingPart& part, const Vec3& hinge, const Quat& carrier);
    void removeHanging(HangingId id);
    // Where its carrier is to be at the end of the next step of `dt`
    void moveHanging(HangingId id, const Vec3& hinge, const Quat& carrier, Real dt);
    // Put there at a stroke, hanging still
    void placeHanging(HangingId id, const Vec3& hinge, const Quat& carrier);
    // Its turn now: the carrier's when it hangs as it was made. False for a removed one.
    bool hangingTurn(HangingId id, Quat& orientation) const;

    // --- A soft part (ADR-0826) ----------------------------------------------
    // A net of points tied to one another: a lock of hair, a skirt. Each point has a place where it is HELD, which its owner
    // moves: a point is either always there, or springs back towards it. The points meet only limbs (addLimb), until
    // letSoftMeet says otherwise, and push nothing.
    using SoftId = uint32_t;
    static constexpr SoftId INVALID_SOFT = 0xFFFFFFFFu;
    struct SoftPart {
        struct Point {
            Real spring = 0;            // how many times a second it would swing about its place, alone. 0: it is always there
            Real strays = 0;            // the furthest it gets from there (m); 0: as far as its ties let it
            Real sinks = -1;            // ...and to the back of the faces round it (m, less than it strays); below 0: no less far
        };
        struct Face {
            int a = 0, b = 0, c = 0;    // counterclockwise seen from its front
        };
        struct Tie {
            int a = 0, b = 0;           // two points that keep the distance they have when they are made...
            Real give = 0;              // ...0: exactly .. as a spring that gives this much (m/N, a point weighing 1 kg)
        };
        std::vector<Point> points;
        std::vector<Tie> ties;
        std::vector<Face> faces;        // only for `sinks`
        Real damping = 0;               // how much of their movement past what holds them is lost (per second)
        Real thick = 0;                 // how far they keep from the middle of what they are to what they meet (m)
        bool shaped = false;            // the shape it is made in carries its own weight: it only sags once it is turned
        std::vector<PhysicsBodyId> meets;   // the limbs it meets; empty: any
    };
    SoftId addSoft(const SoftPart& part, const std::vector<Vec3>& at);
    void removeSoft(SoftId id);
    // Where its points are held at the end of the next step of `dt`, and how it is turned there from how it was made
    void moveSoft(SoftId id, const std::vector<Vec3>& held, const Quat& turned, Real dt);
    // Put there at a stroke, still
    void placeSoft(SoftId id, const std::vector<Vec3>& held);
    // What it meets from now on, in place of SoftPart::meets. `world`: all that stands still too, such as the floor under
    // somebody who lies on it; `strays` and `sinks` hold no longer, since a point may be held inside that.
    void letSoftMeet(SoftId id, const std::vector<PhysicsBodyId>& meets, bool world);
    // Where its points are now. False for a removed one.
    bool softPoints(SoftId id, std::vector<Vec3>& at) const;
    // A solid piece of somebody, the closed shape stretched round `points` (its own space), driven by moveKinematic: only soft
    // parts meet it
    PhysicsBodyId addLimb(const std::vector<Vec3>& points, const Vec3& position, const Quat& orientation);

    // --- Wheeled vehicle (Jolt VehicleConstraint, ADR-0059) ------------------
    // A physics-driven car: a dynamic box chassis with raycast wheels, suspension,
    // steering, engine + brakes — Jolt's WheeledVehicleController, tuned arcade-
    // forgiving by the caller's VehicleConfig. All Jolt-free here; the constraint
    // lives in the .cpp. Exercised headlessly against the vendored Jolt by
    // tests/test_driving_lab.cpp — drive those gates when tuning.

    // One wheel, positioned relative to the chassis origin (chassis-local metres).
    // THE STREET-CAR SUSPENSION RULE, shared by every path that builds a car
    // from a drawn body (the drivable spec in vehicle_spec.cpp, a commandeered
    // fleet car in city_vehicles.cpp). `VehicleWheel::position` is the
    // ATTACHMENT point; Jolt hangs the wheel below it by the spring's settle,
    // which for these values is clamp(max - staticDeflection, min, max) =
    // 0.075 m, mass-independent (tests/test_driving_lab.cpp measures it). A
    // spec that publishes the DRAWN resting centre must therefore lift the
    // attach point by that drop, or the chassis parks the drop too high —
    // with the stock 0.20/0.45 travel that was 0.375 m: the player's car rode
    // jacked up with its wheels dangling while the sim's cars sat on the road
    // (device: "inconsistencies with the simulated cars versus the player's
    // physics based car").
    //
    // TRAVEL (Glenn, 2026-09-14: "rolls easily"). The first street rig was
    // 0.05..0.15 at the 1.5 Hz default: it settled 0.075 below the attach
    // point with 2.5 cm of bump travel left before Jolt's hard stop — a rigid
    // velocity constraint that hands the wheel's whole closing speed to the
    // chassis corner. A 0.15 m kerb crossed at 65 km/h at a slant hit that
    // stop, launched one corner 1.7 m and rolled the car over
    // (tests/test_vehicle_handling.cpp measured it). Now the spring rests
    // with more than a kerb's height of bump travel under it (min 0, the
    // rest drop below), at 1.8 Hz so the rest drop stays modest and the body
    // does not wallow, damped 0.6 so the corner settles in one bounce. The
    // static deflection scales with 1/f²: 0.075 at 1.5 Hz -> 0.052 at 1.8.
    static constexpr Real kStreetSuspensionMin = 0.0;
    static constexpr Real kStreetSuspensionMax = 0.22;
    static constexpr Real kStreetSuspensionFrequency = 1.8;
    static constexpr Real kStreetSuspensionDamping = 0.6;
    static constexpr Real kStreetStaticDeflection = 0.052;   // at 1.8 Hz
    static constexpr Real kStreetSuspensionRestDrop =
        kStreetSuspensionMax - kStreetStaticDeflection;

    struct VehicleWheel {
        Vec3 position{0, 0, 0};        // attachment point (chassis-local)
        Real radius = 0.35;
        Real width = 0.25;
        Real suspensionMin = 0.20;     // suspension travel (m)
        Real suspensionMax = 0.45;
        Real suspensionFrequency = 1.5;// spring frequency (Hz)
        Real suspensionDamping = 0.5;  // spring damping ratio
        bool steered = false;          // turns with steering input (front wheels)
        bool driven = true;            // receives engine torque
        bool handBrake = false;        // gets the handbrake (rear wheels)
    };

    struct VehicleConfig {
        Vec3 chassisHalfExtent{1.0, 0.5, 2.1};   // x=half-width, y=half-height, z=half-length
        Real mass = 1500.0;            // kg
        Real maxSteerDegrees = 30.0;
        Real engineTorque = 500.0;     // peak engine torque (Nm)
        Real maxRPM = 6000.0;
        Real brakeTorque = 1500.0;
        Real handBrakeTorque = 4000.0;
        Real friction = 1.0;           // chassis material friction
        Real comOffsetY = -0.4;        // centre-of-mass offset below the chassis centre (m);
                                       // lower = harder to roll in corners (anti-tip)
        // Metres carved off the UNDERSIDE of the collision box (the visual body
        // is untouched). The specs use the full BODY box as the chassis, and the
        // fleet layout parks each wheel one radius above that box's floor — so a
        // commandeered car's collision floor rested exactly ON the road, and a
        // 0.15 m kerb face was a wall its bumper corner hit before the wheels
        // could climb: the car stopped dead at kerbs. 0.22 lifts the collision
        // floor to bumper-lip height, comfortably over the city's 0.15 kerbs,
        // while a real wall still hits the box (see driving_lab kerb/wall gates).
        Real floorClearance = 0.22;
        // APPROACH / DEPARTURE ANGLES (#41; Glenn: "if I go over slabs and rocks even with 4WD I get stuck").
        // 0 = the square box above. > 0 chamfers the collision's lower nose (tail) up from the ground under
        // the front (rear) axle at this angle, as a convex hull -- the angle an off-roader is sold on. With
        // a square box the bumper's bottom edge sat a full overhang ahead of the front tyres at floor height
        // and caught every rock the wheels could have climbed.
        Real approachDegrees = 0.0;
        Real departureDegrees = 0.0;
        // TRACTION SPLIT (a part-time 4x4's transfer case; Glenn: "two wheels down (front) and they're not moving
        // in 4wd mode"). In four-wheel drive an axle with no tyre on the ground hands its torque to the axle that
        // has one. Without it the hanging pair spun up, the engine hit its limiter and cut its torque, and the
        // grounded pair got nothing. (Jolt's centre limited slip, near-locked, drives the grounded pair too but
        // throws ALL torque between the axles on a climb and lost the 30 degree hill.)
        bool tractionSplit = false;
        // BRAKE BALANCE (Glenn: "the brakes are really soft"): the front axle's share of the total brake
        // torque (brakeTorque is the per-wheel average). Braking loads the front and unloads the rear, so
        // equal torque locked the rears at once. Real cars run about two-thirds front. 100-0 km/h: 48-54 m
        // at 0.5, 45-51 at 0.68. (The rest of the gap to a real car's ~37 m is tyre grip: the longitudinal
        // curve is Jolt's 1.2 against lateralGrip 2.0 -- raising it stops in 35-43 m but makes the course's
        // mud grip enough for 2WD. An ABS lengthened stops: Jolt's locked tyre keeps 83% of its peak.)
        Real brakeFrontBias = 0.68;
        // The roll CONE keeps the body's up axis within this angle of world
        // up (>= 180 turns it off). OFF by default: Glenn, 2026-09-27: "rolling
        // over should be allowed for active drivers, everyone. That's what would
        // happen in reality." (It was 65, ADR-0087, so a kerb trip could never
        // roof a car; T rights one now.) A recipe may still set max_roll_deg.
        // ANTI-ROLL BARS (N/m across each axle's
        // wheel pair) are available but OFF by default: measured on the
        // slanted kerb they hand a one-wheel hit to the other side and lift
        // the whole car (26 deg of roll and a 0.7 m hop at 36 km/h against
        // 4 deg and 0.25 m without), and the street rig's cornering roll is
        // a few degrees without them.
        Real maxPitchRollDegrees = 180.0;
        // TWO WHEELS (a motorcycle, a moped, a bicycle): Jolt's MotorcycleController, which leans the chassis
        // into a turn and holds it up with a lean spring -- the four-wheel helpers (yaw assist, anti-roll,
        // traction split) leave it alone. The wheels sit on the centre line, one ahead of the other.
        bool twoWheeler = false;
        Real maxLeanDegrees = 45.0;
        // The engine's spin-down (Jolt: dw/dt = -c w) and inertia: what engine braking there is off the throttle.
        // A bicycle's "engine" is legs and a freewheel: next to nothing.
        Real engineDamping = 0.2;
        Real engineInertia = 0.5;
        Real antiRollStiffness = 0.0;
        // THE DRIFT's FEEL, per car (Glenn, 2026-11-06: "a way tall delivery truck feels different from driving an SUV
        // different from driving a sedan"; ADR-0236's numbers were one car's): the rear tyres' sideways grip in the
        // slide (lower slides more), the slip angle full lock asks for, and the speed (m/s) it starts from.
        Real driftRearGrip = 0.35;
        Real driftSlipDegrees = 32.0;
        Real driftMinSpeed = 11.0;
        // YAW ASSIST (the fishtail, measured in tests/test_vehicle_handling.cpp):
        // Jolt's tyre is a per-step impulse cap, so past a degree or two of
        // sideslip at speed all four tyres saturate at once and the net yaw
        // moment is whatever the front/rear LOAD split says. Lift the throttle
        // and the load walks forward, the rear cap drops, and the car rotates
        // with nothing to stop it — at 140 km/h a 0.6 s dab of steering then
        // a lifted throttle went from 3 to 22 degrees of sideslip in two
        // seconds, still turning. The assist is a stability control: each
        // step it damps the yaw rate IN EXCESS of what the steered angle asks
        // for (Ackermann, capped at the grip the road allows) with a torque
        // of yawAssist * I_up * excess (1/s: the excess decays on this time
        // scale). It never adds yaw the driver did not steer for and never
        // acts with all four wheels off the ground. 0 = off.
        Real yawAssist = 3.0;
        // TYRE GRIP: the peak of Jolt's lateral slip curve (its default is
        // 1.2 at 3 degrees, 1.0 past 20; the road's friction combines in by
        // its square root). The steady turn radius is v² over the grip the
        // road allows, so this is THE knob for how tight a car corners
        // without sliding — Glenn's drive (2026-09-14): "the turn radius is
        // really bad". Measured (tests/test_vehicle_handling.cpp): 1.2 gave
        // 28 m at 58 km/h, 1.7 gave 23, 2.0 gives ~20 (an arcade 1.3 g when
        // sliding). The yaw assist's cap follows it.
        Real lateralGrip = 2.0;
        // DRIVETRAIN (#41; Glenn: "offroad vehicles -- 2 wheel drive, 4 wheel drive"). One differential PER
        // AXLE (driven wheels grouped by position, left and right by x -- the old code paired them in
        // declaration order), the engine's torque split between the front and rear axles by
        // `frontDriveShare`: 0 rear-wheel drive, 1 front, 0.5 all/four-wheel drive; < 0 derives it from the
        // wheels' `driven` flags. A part-time 4x4 switches it at runtime (setVehicleFrontDriveShare).
        // Limited-slip ratios (Jolt's: the fastest wheel's speed over the slowest's; lower locks harder,
        // >= 1e29 is open): per axle, and between the axles. BETWEEN the axles Jolt's limited slip sends ALL
        // torque to the slower axle past the ratio, so it flips the drive back and forth on a climb --
        // measured on 30 deg dirt: centre 1.10 stuck (-0.8 m), 1.4 +14 m, open +28 m. An off-roader opens it
        // (1e30: the torque split stays `frontDriveShare`, as a part-time transfer case in 4WD) with near-
        // locking axles (1.15); street AWD cars keep Jolt's 1.4, which their kerb and roll tuning assumes.
        Real frontDriveShare = -1.0;
        Real axleLimitedSlip = 1.4;
        Real centerLimitedSlip = 1.4;
        // AERO DRAG: Cd x frontal area (m^2), a quadratic 0.5 rho CdA v^2 against the motion (a sedan
        // ~0.65, a truck ~1.1). 0 keeps the old linear body damping -- which at motorway speed was ~4x a
        // real car's drag and left no true top speed (the freeway-lag diagnosis measured it).
        Real dragArea = 0.0;
        // DOWNFORCE (Glenn, 2026-11-05: "the cars are also too light. They should hug the road a little more"): a push
        // down the chassis' own up axis, in g at 100 km/h and growing with the square of the speed (capped at 1 g),
        // while a wheel is on the ground -- a crest at speed no longer floats the car off its tyres. For play, not
        // aerodynamics. 0 = none (the default; the recipes set it).
        Real downforce = 0.0;
        // GEARBOX: Jolt's defaults cut the drive for 0.5 s per shift plus 0.3 s of clutch and 0.5 s of
        // latency -- a stall every upshift. Quicker here; ratios empty = Jolt's five.
        Real shiftTime = 0.5;
        Real clutchReleaseTime = 0.3;
        Real shiftLatency = 0.5;
        std::vector<Real> gearRatios;
        std::vector<VehicleWheel> wheels;
    };

    using VehicleId = uint32_t;
    static constexpr VehicleId INVALID_VEHICLE = 0xFFFFFFFFu;

    // Runtime drive split for vehicle `id` (the 2WD <-> 4WD switch): the engine torque share of its front
    // axles, 0..1 (see VehicleConfig::frontDriveShare).
    void setVehicleFrontDriveShare(VehicleId id, Real share);
    Real vehicleFrontDriveShare(VehicleId id) const;
    // Telemetry: forward speed (m/s), engine rpm, current gear (0 neutral, < 0 reverse).
    // speed (m/s along the nose), engine rpm, gear, and per wheel: spin (rad/s) and whether it touches ground
    struct VehicleTelemetry { Real speed = 0, rpm = 0; int gear = 0; std::vector<Real> wheelSpin; std::vector<char> wheelContact; std::vector<Real> wheelSlip; };
    VehicleTelemetry vehicleTelemetry(VehicleId id) const;
    // DRIFT (ADR-0236; Glenn: "how hard is it to make a car drift? Something like burnout"): an arcade slide the
    // player's car can be thrown into -- a handbrake tap while steering above 40 km/h, or the brake hard on with the
    // wheel well over (Burnout's brake-and-turn). In the slide the rear
    // tyres keep a third of their sideways grip, the yaw assist stands aside, and a controller holds the slip
    // angle the steering asks for (up to 32°) and the speed the slide began with while the throttle is on;
    // straightened up, it hands back to grip. Drift time fills a boost (`boostVehicle` spends it).
    struct DriftState {
        bool drifting = false;
        Real slipDeg = 0;        // the heading off the way it travels (+ is anticlockwise from above)
        Real time = 0;           // this slide's length
        Real boost = 0;          // 0..1 banked
        Real boosting = 0;       // s of burst left
    };
    void setVehicleDriftEnabled(VehicleId id, bool on);
    DriftState vehicleDrift(VehicleId id) const;
    void boostVehicle(VehicleId id);

    // Create a vehicle at the given pose; returns INVALID_VEHICLE on failure.
    VehicleId addVehicle(const VehicleConfig& config, const Vec3& position,
                         const Quat& orientation);
    void removeVehicle(VehicleId id);
    // WHAT A CAR CAN PULL AWAY AT (item 23, #117): `config` launched from rest at full throttle on flat ground of
    // `friction` (the city's road), its mean acceleration from 0 to `toSpeed` m/s -- in a world of its own, so any
    // host may ask (the city plans each car's launch with it). 0 when it never gets there in 15 s.
    static Real launchAccel(const VehicleConfig& config, Real friction = 0.85, Real toSpeed = 10.0);
    // WHERE A CAR IS PUT DOWN (#172): its chassis centre over the road, the tyres just touching with the springs at
    // full droop -- its own wheels' attach height, travel and radius, so it settles onto them from no height at all,
    // a truck's long travel as much as a sedan's. Never less than half the box (its floor on the road) and a hair over.
    static Real spawnHeight(const VehicleConfig& config);
    // WHAT A CAR DOES (ADR-0447, ADR-0448), measured in one world of its own on flat road of `friction`:
    //   restHeight  where its chassis centre stands over the road on its springs, settled under its own weight (where a
    //               car switched into physics is put, so it neither drops nor is thrown up);
    //   launch      its mean acceleration from rest to 10 m/s at full throttle (as launchAccel);
    //   brake       its mean deceleration from 15 m/s to rest with the full brake.
    // Each 0 when it could not be measured.
    struct CarMeasures {
        Real restHeight = 0, launch = 0, brake = 0;
    };
    static CarMeasures measureCar(const VehicleConfig& config, Real friction = 0.85);
    // SET A CAR MOVING (ADR-0447): its chassis at `velocity` (and no spin), each wheel turning at the rate that rolls it
    // along at its forward speed -- a car switched into physics carries on at the speed it had, without its tyres
    // skidding up to it.
    void setVehicleMotion(VehicleId id, const Vec3& velocity);
    // Driver input, each in [-1,1] (brake/handBrake in [0,1]): forward (throttle,
    // negative = reverse), right (steering), brake, handBrake. Wakes the chassis.
    void setVehicleInput(VehicleId id, Real forward, Real right, Real brake,
                         Real handBrake = 0.0);
    // Un-flip a rolled vehicle: keep its heading, level out pitch/roll, lift it a
    // little (`lift` m), and zero its velocity. Drives a "recover" button, and stands a fallen bike back up.
    void resetVehicleUpright(VehicleId id, Real lift = 1.5);
    Vec3 vehiclePosition(VehicleId id) const;
    Quat vehicleOrientation(VehicleId id) const;
    Vec3 vehicleVelocity(VehicleId id) const;
    int vehicleWheelCount(VehicleId id) const;
    // World transform of wheel `wheel` (for rendering a wheel mesh).
    Mat4 wheelTransform(VehicleId id, int wheel) const;
    // The chassis rigid-body handle (so the body's transform can be read like any
    // other, and the player can be parented/seated relative to it).
    PhysicsBodyId vehicleBody(VehicleId id) const;

    // Contacts recorded since the last drain (thread-safe internally: Jolt's
    // ContactListener fires on physics worker threads mid-step). Call after
    // update(); PhysicsSystem maps these to entities and publishes them on the
    // EventBus (ADR-0071).
    std::vector<ContactEvent> drainContactEvents();
    // A body a car knocks loose rather than stops at (a hydrant, a bin, ADR-0354): from `speed` m/s of closing speed
    // its contact with a watched body is let through and reported `broke`. speed <= 0 forgets it.
    void setBreakable(PhysicsBodyId body, Real speed);
    // Two bodies that must not touch while they overlap -- a part knocked off a car and the car (ADR-0353), a piece
    // knocked loose and the car that hit it (ADR-0354) -- and for `graceSteps` after they last overlapped.
    void ignoreContacts(PhysicsBodyId a, PhysicsBodyId b, int graceSteps = 30);
    // Bodies the last steps found gone bad (not finite; a car past 150 m/s, anything else past 1000) and parked below the
    // world (update() runs
    // sanitize()); the caller reports them.
    struct SanitizedBody {
        PhysicsBodyId body = INVALID_PHYSICS_BODY;
        bool finite = false;
        bool vehicle = false;   // a car's chassis (stopped, not parked)
        bool kinematic = false; // a driven body moved that far in a step (reported once, left alone)
        Real speed = 0;
        Vec3 position;
    };
    std::vector<SanitizedBody> drainSanitized();

    // Call once after the initial static bodies are added.
    void optimizeBroadPhase();

    // Advance the simulation. Driven from a fixed-timestep hook (ADR-0002).
    void update(Real deltaTime, int collisionSteps = 1);

private:
    void sanitize();
    std::vector<SanitizedBody> sanitized_;
    std::unordered_set<uint32_t> kinematicJumped_;

    struct Impl;
    std::unique_ptr<Impl> impl;

    // The per-step stability torque of VehicleConfig::yawAssist, for the
    // vehicle in slot `index` (called from update, before the Jolt step).
    void applyYawAssist(std::size_t index);
    void applyDrift(std::size_t index, float dt);
    void applyAeroDrag(std::size_t index);
    void applyDownforce(std::size_t index);
    void applyTractionSplit(std::size_t index);
};


}  // namespace engine

#endif
