#include "player_body_system.h"

#include "../asset_manager.h"
#include "../board_meshes.h"   // buildSkateboard, buildScooter
#include "../components.h"
#include "../../log.h"
#include "../interaction.h"   // Seated
#include "../mesh_builder.h"
#include "../player_pose.h"
#include "../player/driver_seat.h"   // seatedPose
#include "../procgen/person.h"
#include "../procgen/vehicle/occupant.h"   // seatedOccupantPose, chairOccupant

#include <algorithm>
#include <cmath>

namespace engine {

static_assert(sizeof(PlayerPose::ragdollPos) / sizeof(Vec3) == BlockBody::kParts, "a ragdoll pose per block");

namespace {

constexpr Real kDeg = 3.14159265358979 / 180.0;
constexpr Real kFaceSpeed = 0.3;      // walking: turn to face the way it goes above this (the walkers' rule)
constexpr Real kTeleportJump = 3.0;   // a step past this in one tick is a teleport (a respawn, a boarding), not a stride

Vec3 flat(const Vec3& v) {
    const Real l = std::sqrt(v.x * v.x + v.z * v.z);
    return l > 1e-6 ? Vec3(v.x / l, 0, v.z / l) : Vec3(0, 0, 0);
}

const Vec3 kAway(0, -100000, 0);

Quat yawTo(const Vec3& face) { return Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(face.x, face.z)); }

constexpr Real kTurnRate = 14.0;      // on its feet: how fast it turns to face the way it goes (1/s, eased)
constexpr Real kStopAfter = 0.05;     // s still before it stands: the player stops at once, where a walker is jostled
constexpr Real kIdleAfter = 5.0;      // s stood before it shifts about (the crowd's waiting loops)
constexpr Real kCrouchDown = 0.34;    // the hips' drop crouched, and at a hard landing (m, a 1.8 m person)
constexpr Real kLandDown = 0.22;
constexpr Real kCrouchLean = 0.5;     // the back's lean, crouched (radians)
constexpr Real kSprintFrom = 4.0;     // m/s: the run turns into the sprint from here...
constexpr Real kSprintAll = 10.0;     // ...to here
constexpr Real kStepDown = 0.1;       // s off the ground, not jumping, before it is a fall and not a stair or a kerb
constexpr Real kLeapFrom = 4.0;       // m/s: a jump from a run is a leap
constexpr Real kLongFall = 7.0;       // m/s down: past any jump's end
constexpr Real kMostStride = 1.4;     // the legs swing at most this much wider than the clip's

// STEPS A SECOND PAIR (cycles/s) at a speed: a runner goes faster by longer strides first, not by quicker feet
Real cadenceAt(Real speed) { return 1.35 + 0.1 * speed; }

// What the body is doing, for the blend between one thing and the next, and how long that takes (s)
constexpr int kSat = 100, kAboardSat = 101;
Real blendInto(int was, int now) {
    const int limp = static_cast<int>(PlayerPose::Mode::Ragdoll);
    if (now == limp) return 0.08;    // knocked: physics has it at once
    if (was == limp) return 0.5;     // up off the ground
    if (now == kAboardSat || was == kAboardSat) return 0;
    if (now == static_cast<int>(PlayerPose::Mode::Climb) || now == static_cast<int>(PlayerPose::Mode::Mantle) ||
        now == static_cast<int>(PlayerPose::Mode::Bars) || now == static_cast<int>(PlayerPose::Mode::Walk) ||
        now == static_cast<int>(PlayerPose::Mode::Air))
        return 0.15;
    return 0.25;
}

}  // namespace

void PlayerBodySystem::drawBoards(FrameContext& ctx, const PlayerPose* p, const Transform* body, Real lift) {
    World& world = ctx.world;
    const bool on = p && body && p->mode == PlayerPose::Mode::Board;
    if (!boardsMade_) {
        if (!on) return;
        const MeshHandle meshes[2] = {ctx.assets.acquireMesh(buildSkateboard(), "player:skateboard"),
                                      ctx.assets.acquireMesh(buildScooter(), "player:scooter")};
        for (int i = 0; i < 2; ++i) {
            board_[i] = world.create();
            Transform away;
            away.position = Vec3(0, -100000, 0);
            world.add<Transform>(board_[i], away);
            world.add<PrevTransform>(board_[i], PrevTransform{away});
            Renderable r;
            r.mesh = meshes[i];
            r.material.albedo = Vec3(1, 1, 1);   // (colour in the vertices)
            r.material.roughness = 0.6f;
            r.material.metallic = 0.0f;
            r.material.opacity = 1.0f;
            r.drawClass = DrawClass::SimBody;   // (a body moving through: no cover in the rain map, #377 review 2)
            world.add<Renderable>(board_[i], r);
        }
        boardsMade_ = true;
    }
    for (int i = 0; i < 2; ++i) {
        Transform* t = world.get<Transform>(board_[i]);
        PrevTransform* pt = world.get<PrevTransform>(board_[i]);
        if (!t) continue;
        const bool here = on && p->board == i;
        const bool wasAway = t->position.y < -1000;
        if (pt) pt->value = *t;
        if (here) {
            t->position = body->position - Vec3(0, lift, 0);   // wheels on the ground under the feet
            t->orientation = yawTo(p->boardHeading);
        } else {
            t->position = Vec3(0, -100000, 0);
        }
        if (pt && (wasAway || !here)) pt->value = *t;
    }
}

// THE BODY ON ITS FEET: the crowd's clips by how fast it goes, the knees bent by a crouch or a landing
anim::KitBody::Posed PlayerBodySystem::onFeet(const PlayerPose& p, const Vec3& feet, const Quat& facing, Real scale,
                                              Real speed, Real dt) {
    const int body = anim::kitBodyIndex(anim::peopleKit().player.body);
    const Real own = speed / scale;   // (as a 1.8 m person's)
    const bool runs = !p.crouched && own > anim::kKitRunFrom;
    const Real hard = runs ? std::clamp((own - kSprintFrom) / (kSprintAll - kSprintFrom), Real(0), Real(1)) : Real(0);
    const Real natural = runs ? anim::kitRunStrideLength(body) +
                                    (anim::kitSprintStrideLength(body) - anim::kitRunStrideLength(body)) * hard
                              : anim::kitStrideLength(body);
    const Real cycle = std::max(natural, own / cadenceAt(own));
    anim::KitClipTime want;
    if (!anim::kitStride(stride_, stillFor_, own, dt, body, cycle, runs ? cycle : Real(0), want, kStopAfter)) {
        const std::vector<std::string>* idles = p.crouched ? nullptr : anim::kitWaitIdles();
        if (idles && stillFor_ > kIdleAfter) want = anim::kitIdleClip(*idles, stillFor_ - kIdleAfter, body, 1u);
        if (want.clip.empty()) want = anim::KitClipTime{"stand", 0};
    }
    anim::kitAnimTo(anim_, want, anim::kitClipDuration(body, want.clip), dt);
    if (runs) anim_.hard += (hard - anim_.hard) * (1 - std::exp(-dt * 8.0));   // (stopping, the run fades as it was)
    anim::Pose locals = anim::kitAnimPose(body, anim_);
    const Real wider = std::min(kMostStride, natural > 0 ? cycle / natural : Real(1));
    if (own > kFaceSpeed && wider > 1) {
        static const int kStand = anim::kitClipId("stand");
        anim::KitAnim stood;
        stood.clip = kStand;
        locals = kit_.strided(locals, anim::kitAnimPose(body, stood), wider);
    }
    anim::KitBody::Posed posed = kit_.played(locals, feet, facing, scale);
    crouch_ += ((p.crouched ? Real(1) : Real(0)) - crouch_) * (1 - std::exp(-dt * 12.0));
    if (crouch_ < 1e-3) crouch_ = 0;
    const Real land = std::clamp(p.landed, Real(0), Real(1));
    const Real down = std::max(kCrouchDown * crouch_, kLandDown * land);
    kit_.crouch(posed, down * scale, kCrouchLean * down / kCrouchDown);
    return posed;
}

// THE BODY OFF THE GROUND: a jump, or from a run a leap, as far through as its speed up says; dropping on, the fall
anim::KitBody::Posed PlayerBodySystem::inAir(const PlayerPose& p, const Vec3& feet, const Quat& facing, Real scale, Real dt) {
    const int body = anim::kitBodyIndex(anim::peopleKit().player.body);
    anim::KitClipTime want;
    want.clip = p.velocity.y < -kLongFall ? "fall" : leaps_ ? "leap" : "jump";
    const Real length = anim::kitClipDuration(body, want.clip);
    want.seconds = want.clip == "fall" ? std::fmod(clock_, std::max(length, Real(0.1)))
                                       : anim::kitJumpShare(p.velocity.y) * 0.999 * length;   // (its end is not its start)
    anim::kitAnimTo(anim_, want, length, dt);
    return kit_.played(anim::kitAnimPose(body, anim_), feet, facing, scale);
}

void PlayerBodySystem::fixedUpdate(FrameContext& ctx) {
    World& world = ctx.world;
    Entity player;
    world.each<Transform, CharacterController, ControlledBy>(
        [&](Entity e, Transform&, CharacterController&, ControlledBy&) {
            if (!player.valid()) player = e;
        });
    const PlayerPose* p = player.valid() ? world.get<PlayerPose>(player) : nullptr;
    const Transform* body = player.valid() ? world.get<Transform>(player) : nullptr;
    const CharacterController* cc = player.valid() ? world.get<CharacterController>(player) : nullptr;
    const bool ragdoll = p && p->mode == PlayerPose::Mode::Ragdoll;
    drawBoards(ctx, p, body, cc ? cc->halfHeight + cc->radius : 0.7);
    // at the wheel: seen from the chase camera whichever view is set
    driving_ = p && body && cc && p->mode == PlayerPose::Mode::Drive && world.has<InVehicle>(player);
    // in third person (or limp) whatever it is doing; never in someone else's seat model or sat at a pose the
    // first-person camera holds (Seated: a bench, a bed)
    // SAT OR LYING ON SOMETHING (Seated: a chair, a bed, a prefab's seat; Glenn, 2026-11-23: "when laying down in
    // first person or sitting could be nice to see the body when looking down", "no third person view for the
    // prefabs"): the body is drawn there in either view -- in first person without its head, which the eye is in.
    const Seated* seated = player.valid() ? world.get<Seated>(player) : nullptr;
    const bool third = ctx.settings.getBool("playerThirdPerson", false);
    const bool visible = driving_ ||
                         (p && body && cc && !world.has<InVehicle>(player) && (seated != nullptr || ragdoll || third));
    if (!made_) {
        if (!visible) return;
        if (!kit_.make(anim::peopleKit(), anim::peopleKit().player)) LOG_WARN << "[player] no kit person: no body in third person";
        body_ = world.create();
        Transform away;
        away.position = kAway;
        world.add<Transform>(body_, away);
        world.add<PrevTransform>(body_, PrevTransform{away});
        Renderable r;
        r.material.albedo = Vec3(1, 1, 1);   // (the person's colours are in the vertices)
        r.material.roughness = 0.9f;
        r.material.metallic = 0.0f;
        r.material.opacity = 1.0f;
        r.drawClass = DrawClass::SimBody;
        world.add<Renderable>(body_, r);
        made_ = true;
    }
    if (!visible) {
        if (shown_) put(world, kAway, kAway);
        shown_ = false;
        haveLast_ = false;   // (the stride re-anchors when it shows again)
        aboard_ = false;
        return;
    }
    const bool firstShow = !shown_;
    shown_ = true;
    aboard_ = false;
    if (driving_) return;   // (render() sits it in the seat)
    const Real dt = ctx.clock.fixedStep();
    clock_ += dt;

    // How far the body went this step, for the stride and the facing: the capsule's move, or aboard, the feet's way
    // through the carrier. A jump (a respawn, a boarding) is no stride: the parts are put there, not drawn sliding.
    const Passenger* ps = world.get<Passenger>(player);
    const Vec3 jumped = haveLast_ ? body->position - lastPos_ : Vec3(0, 0, 0);
    const bool snap = std::sqrt(jumped.x * jumped.x + jumped.z * jumped.z) > kTeleportJump;
    Vec3 moved = snap ? Vec3(0, 0, 0) : jumped;
    lastPos_ = body->position;
    if (ps) {
        const Vec3 l = ps->local - (wasAboard_ ? lastLocal_ : ps->local);
        lastLocal_ = ps->local;
        const Vec3 f = ps->facing;   // the carrier's forward; its right is (f.z, -f.x) (a yaw)
        moved = Vec3(f.z * l.x + f.x * l.z, 0, -f.x * l.x + f.z * l.z);
    }
    wasAboard_ = ps != nullptr;
    haveLast_ = true;
    const Real hDist = std::sqrt(moved.x * moved.x + moved.z * moved.z);
    const Real hSpeed = dt > 0 ? hDist / dt : 0;

    Step step;
    // what the skeleton is put over, unless a clip plays: the blocks, and what of them holds on
    Blocks blocks;
    anim::KitBody::Held grips;
    Real size = (cc->halfHeight + cc->radius) / BlockBody::kHalfHeight;
    bool playing = false;
    int doing = p->mode == PlayerPose::Mode::Hidden ? static_cast<int>(PlayerPose::Mode::Walk) : static_cast<int>(p->mode);
    step.centre = body->position;
    // OFF THE GROUND, or only stepping down a kerb or a stair
    if (p->mode == PlayerPose::Mode::Air) {
        if (airFor_ == 0) leaps_ = std::sqrt(p->velocity.x * p->velocity.x + p->velocity.z * p->velocity.z) > kLeapFrom;
        airFor_ += dt;
    } else {
        airFor_ = 0;
    }
    const bool stepping = p->mode == PlayerPose::Mode::Air && airFor_ < kStepDown && p->velocity.y < 1.0 &&
                          doing_ == static_cast<int>(PlayerPose::Mode::Walk);
    if (stepping) doing = static_cast<int>(PlayerPose::Mode::Walk);
    step.headless = seated != nullptr && !third;
    if (ragdoll) {
        const Real s = (cc->halfHeight + cc->radius) / BlockBody::kHalfHeight;
        for (int i = 0; i < BlockBody::kParts; ++i) {
            blocks[static_cast<std::size_t>(i)].position = p->ragdollPos[i];
            blocks[static_cast<std::size_t>(i)].orientation = p->ragdollRot[i];
            blocks[static_cast<std::size_t>(i)].size = BlockBody::parts()[static_cast<std::size_t>(i)].size * s;
        }
    } else if (seated != nullptr) {
        const Real scale = (cc->halfHeight + cc->radius) / BlockBody::kHalfHeight;
        Vec3 face = flat(seated->look);
        face = face.lengthSquared() > 1e-6 ? normalize(face) : facing_;
        BodyPose pose;
        if (seated->look.y > 0.6) {
            // LYING on the back: the eye is the head's; the body runs from it along the way it looks, face up
            const Vec3 up(0, 1, 0);
            pose.scale = scale;
            pose.position = seated->eye - Vec3(0, 0.13 * scale, 0) + face * (0.78 * scale);
            pose.orientation = frameOf(normalize(cross(face * Real(-1), up)), face * Real(-1));
        } else {
            // SITTING: the chair pose the buses' riders sit in, its hip under the eye
            pose = seatedOccupantPose(chairOccupant(), scale, SeatSway{});
            const Quat yaw = yawTo(face);
            pose.position = seated->eye - Vec3(0, 0.72 * scale, 0) + face * (0.06 * scale) + yaw.rotate(pose.position);
            pose.orientation = yaw * pose.orientation;
        }
        facing_ = face;
        doing = kSat;
        grips.hip = true;
        blocks = poseBlocks(pose);
        size = pose.scale;
    } else if (ps && ps->sitting) {
        // SAT DOWN as a passenger: the body in the seat (procgen/vehicle/occupant.h) -- a car's, low and reclined
        // under its roof, or a bus's or a train's, upright -- its hip `hipBelow` under the rider's centre, facing the
        // way the carrier faces
        // thrown in the seat by what the carrier did (the riding component's sway: a bus pulling up, a cab cornering)
        const OccupantParams room = ps->carSeat ? carPassenger() : chairOccupant();
        const Real own = (cc->halfHeight + cc->radius) / BlockBody::kHalfHeight;
        BodyPose pose = seatedOccupantPose(room, ps->carSeat ? std::min(own, seatFit(room.sittingHeight)) : own, ps->sway);
        const Quat yaw = yawTo(ps->facing);
        pose.position = body->position - Vec3(0, ps->hipBelow, 0) + yaw.rotate(pose.position);
        pose.orientation = yaw * pose.orientation;
        if (flat(ps->facing).lengthSquared() > 0.5) facing_ = flat(ps->facing);
        doing = kAboardSat;
        grips.hip = true;
        blocks = poseBlocks(pose);
        size = pose.scale;
    } else {
        BodyPose pose;
        pose.position = body->position;
        // (as tall as it stands: a crouched capsule is a person with bent knees, not a smaller one)
        const Real now = cc->halfHeight + cc->radius, tall = p->standing > 0 ? p->standing : now;
        pose.scale = tall / BlockBody::kHalfHeight;
        pose.position = pose.position + Vec3(0, tall - now, 0);
        // which way the body faces: the wall it holds, else the way it moves, else as it was
        Vec3 face = facing_;
        const Vec3 moving = flat(p->velocity);
        const Real hspeed = std::sqrt(p->velocity.x * p->velocity.x + p->velocity.z * p->velocity.z);
        switch (p->mode) {
            case PlayerPose::Mode::Mantle:
            case PlayerPose::Mode::Climb:
            case PlayerPose::Mode::Ladder:
                if (flat(p->wallNormal).lengthSquared() > 0.5) face = flat(p->wallNormal) * -1.0;
                break;
            case PlayerPose::Mode::Parachute:
                if (flat(p->canopyHeading).lengthSquared() > 0.5) face = flat(p->canopyHeading);
                break;
            case PlayerPose::Mode::Board:
                face = flat(p->boardHeading);
                break;
            case PlayerPose::Mode::Grapple:   // turned to what it hangs from (the rope's hand is the right one: PlayerHands)
                if (flat(p->anchor - body->position).lengthSquared() > 0.5) face = flat(p->anchor - body->position);
                break;
            case PlayerPose::Mode::Walk:     // the way it actually goes (the walkers' rule): free to look round a body
            case PlayerPose::Mode::Hidden:   // standing still
                if (hSpeed > kFaceSpeed && hDist > 1e-6) face = moved * (1.0 / hDist);
                break;
            case PlayerPose::Mode::PlaySwing:
            case PlayerPose::Mode::Bars:
                if (flat(p->wallNormal).lengthSquared() > 0.5) face = flat(p->wallNormal);
                break;
            default:
                if (hspeed > 0.5) face = moving;
                break;
        }
        const bool roped = p->ropePoints >= 2;
        if (roped && hSpeed <= kFaceSpeed && (p->mode == PlayerPose::Mode::Walk || p->mode == PlayerPose::Mode::Air)) {
            const Vec3 out = flat(p->rope[p->ropePoints - 1] - body->position);   // stood throwing the hook: turned to it
            if (out.lengthSquared() > 0.5) face = out;
        }
        if (doing == static_cast<int>(PlayerPose::Mode::Walk) && doing_ == doing && !snap) {
            // a person turns, not flips
            const Real was = std::atan2(facing_.x, facing_.z);
            Real by = std::atan2(face.x, face.z) - was;
            by -= TAU * std::floor(by / TAU + 0.5);
            const Real to = was + by * (1 - std::exp(-dt * kTurnRate));
            face = Vec3(std::sin(to), 0, std::cos(to));
        }
        facing_ = face;
        Quat lean = Quat::identity();   // about the body's x: +ve tips the head forward
        const Real cyc = std::sin(p->climbCycle * 3.14159265358979);
        switch (p->mode) {
            case PlayerPose::Mode::Mantle:
            case PlayerPose::Mode::Climb:
            case PlayerPose::Mode::Ladder: {
                lean = Quat::fromAxisAngle(Vec3(1, 0, 0), 8 * kDeg);
                pose.orientation = yawTo(face) * lean;
                reachTo(pose, BlockBody::ArmL, p->handL);
                reachTo(pose, BlockBody::ArmR, p->handR);
                if (p->mode == PlayerPose::Mode::Mantle) {
                    const Vec3 hang = normalize(Vec3(0, -1, 0.15)), knee = normalize(Vec3(0, -0.35, 1));
                    const Real e = std::clamp((p->progress - 0.55) / 0.3, Real(0), Real(1));
                    pose.legL = normalize(hang + (knee - hang) * e);
                    pose.legR = hang;
                    pose.kneeL = 0.15 + 1.5 * e;   // the knee comes up onto the ledge
                    pose.kneeR = 0.15;
                } else {
                    // a foot up, a foot down, in turn as the hands go
                    pose.legL = normalize(Vec3(0, -1, 0.3 + 0.35 * std::max(Real(0), cyc)));
                    pose.legR = normalize(Vec3(0, -1, 0.3 + 0.35 * std::max(Real(0), -cyc)));
                    pose.kneeL = 0.35 + 0.9 * std::max(Real(0), cyc);   // the raised foot's knee folds up
                    pose.kneeR = 0.35 + 0.9 * std::max(Real(0), -cyc);
                }
                break;
            }
            case PlayerPose::Mode::Swim: {
                // GOING SOMEWHERE (swimStroke 1): prone, the crawl's arms round over the back, the feet fluttering;
                // lifted so the back is at the waterline (the capsule floats with its centre under the surface, the
                // eye just over it). STILL (0): upright treading water, the hands sculling out low at the sides, the
                // legs kicking in turn. Between, the body tips forward into the dive (a dip at the middle of it).
                const Real L = std::clamp(p->swimStroke, Real(0), Real(1));
                pose.orientation = yawTo(face) * Quat::fromAxisAngle(Vec3(1, 0, 0), (10 + 68 * L) * kDeg);
                pose.position = pose.position + Vec3(0, 0.38 * pose.scale / 0.78 * L - 0.12 * std::sin(L * 3.14159), 0);
                const Real tc = p->swimClock;
                for (int k = 0; k < 2; ++k) {
                    const Real s = k ? -1.0 : 1.0;
                    const Real ph = p->swimPhase + (k ? 0.5 : 0.0);
                    const Real a = TAU * (ph - std::floor(ph));
                    const Vec3 crawl(s * 0.12, std::cos(a), std::sin(a));
                    const Real sc = std::sin(tc * TAU * 1.1 + (k ? 3.14159 : 0.0));
                    const Vec3 scull(s * (0.85 + 0.2 * sc), -0.12, 0.45 + 0.25 * sc);   // out flat at the surface
                    (k ? pose.armR : pose.armL) = normalize(scull + (normalize(crawl) - normalize(scull)) * L);
                }
                const Real kick = std::sin(clock_ * 9.0);
                const Real tread = std::sin(tc * TAU * 1.0);   // a leg a beat: the lift that holds the head up
                const Vec3 trL(0.12, -1, 0.45 * tread), trR(-0.12, -1, -0.45 * tread);
                const Vec3 flL(0.04, -1, 0.15 * kick), flR(-0.04, -1, -0.15 * kick);
                pose.legL = normalize(normalize(trL) + (normalize(flL) - normalize(trL)) * L);
                pose.legR = normalize(normalize(trR) + (normalize(flR) - normalize(trR)) * L);
                // treading: the knees pump in turn; the crawl: a flutter from the hip, the knees nearly straight
                pose.kneeL = (0.55 + 0.45 * tread) * (1 - L) + 0.15 * L;
                pose.kneeR = (0.55 - 0.45 * tread) * (1 - L) + 0.15 * L;
                pose.elbowL = pose.elbowR = 0.35 * (1 - L) + 0.25 * L;
                break;
            }
            case PlayerPose::Mode::Parachute:
                pose.orientation = yawTo(face);
                pose.armL = normalize(Vec3(0.3, 1, 0.25));   // up on the toggles
                pose.armR = normalize(Vec3(-0.3, 1, 0.25));
                pose.legL = normalize(Vec3(0.05, -1, 0.25));
                pose.legR = normalize(Vec3(-0.05, -1, 0.15));
                pose.elbowL = pose.elbowR = 0.7;   // hands down on the toggles
                pose.kneeL = 0.4;                  // sat in the harness
                pose.kneeR = 0.55;
                break;
            case PlayerPose::Mode::Wingsuit: {
                // flat to the air along the way it flies: head first and down as it dives
                const Real speed = p->velocity.length();
                const Real dive = speed > 1 ? std::asin(std::clamp(p->velocity.y / speed, Real(-1), Real(1))) : 0;
                const Real tilt = std::clamp(90 * kDeg - dive, 60 * kDeg, 150 * kDeg);
                pose.orientation = yawTo(face) * Quat::fromAxisAngle(Vec3(1, 0, 0), tilt);
                pose.armL = normalize(Vec3(1, 0.2, 0));
                pose.armR = normalize(Vec3(-1, 0.2, 0));
                pose.legL = normalize(Vec3(0.35, -1, 0));
                pose.legR = normalize(Vec3(-0.35, -1, 0));
                break;
            }
            case PlayerPose::Mode::PlaySwing: {
                // sat on the seat, hands up on the chains, the legs out on the swing forward and tucked on the back
                const Real th = p->progress;
                pose.orientation = yawTo(face) * Quat::fromAxisAngle(Vec3(1, 0, 0), -0.6 * th - 0.1);
                // (the hip joint half a thigh over the seat)
                pose.position = p->anchor + Vec3(0, 0.1 * pose.scale, 0) -
                                pose.orientation.rotate(BlockBody::parts()[BlockBody::Torso].joint * pose.scale);
                reachTo(pose, BlockBody::ArmL, p->handL);
                reachTo(pose, BlockBody::ArmR, p->handR);
                const Vec3 legs = normalize(Vec3(0, -0.45 + 0.4 * std::max(Real(0), th), 1.0 - 0.6 * std::max(Real(0), -th)));
                pose.legL = normalize(legs + Vec3(0.05, 0, 0));
                pose.legR = normalize(legs - Vec3(0.05, 0, 0));
                pose.kneeL = pose.kneeR = std::clamp(1.4 - 1.6 * th, Real(0.15), Real(1.6));   // tucked back, out forward
                break;
            }
            case PlayerPose::Mode::Bars: {
                // hanging off the bar, the legs swinging a little with each reach
                pose.orientation = yawTo(face);
                reachTo(pose, BlockBody::ArmL, p->handL);
                reachTo(pose, BlockBody::ArmR, p->handR);
                const Real sw = 0.25 * std::sin(clock_ * 3.0);
                pose.legL = normalize(Vec3(0.04, -1, sw));
                pose.legR = normalize(Vec3(-0.04, -1, sw));
                pose.kneeL = pose.kneeR = 0.25 + 0.6 * std::max(Real(0), sw * 4.0);   // the knees lift as they swing up
                break;
            }
            case PlayerPose::Mode::Board: {
                if (p->board == 1) {
                    // the scooter: facing ahead, hands on the bar, a foot kicking back off the ground
                    pose.orientation = yawTo(face) * Quat::fromAxisAngle(Vec3(1, 0, 0), 6 * kDeg);
                    reachTo(pose, BlockBody::ArmL, p->handL);
                    reachTo(pose, BlockBody::ArmR, p->handR);
                    const Real k = std::sin(p->kick * 3.14159265358979);
                    pose.legL = normalize(Vec3(0.05, -1, 0.05));
                    pose.legR = normalize(Vec3(-0.08, -1, -0.6 * k));
                    pose.kneeL = 0.2;
                    pose.kneeR = 0.2 + 0.5 * k;   // the kicking leg bends to push
                } else {
                    // the skateboard: side-on to the way it rolls, knees soft, arms out; the back foot kicks
                    const Vec3 side(face.z, 0, -face.x);   // the stance: the body's front faces off the board's left
                    pose.orientation = yawTo(side * -1.0);
                    const Real k = std::sin(p->kick * 3.14159265358979);
                    pose.legL = normalize(Vec3(0.28, -1, 0));                 // the front foot (toward the nose)
                    pose.legR = normalize(Vec3(-0.28 - 0.4 * k, -1, 0.25 * k));   // the back foot, kicking
                    pose.armL = normalize(Vec3(1, -0.4, 0));
                    pose.armR = normalize(Vec3(-1, -0.4, 0));
                    pose.elbowL = pose.elbowR = 0.3;
                    // knees soft over the board (the kick folds the back one), the body down by what they took up
                    pose.kneeL = 0.5;
                    pose.kneeR = 0.5 + 0.4 * k;
                    pose.position = pose.position - Vec3(0, 0.025 * pose.scale, 0);
                }
                break;
            }
            case PlayerPose::Mode::Grapple: {
                // hanging off the right hand, the body swung along the rope a little, legs trailing
                const Vec3 rope = p->anchor - body->position;
                const Real swingLean = rope.length() > 1e-3 ? std::asin(std::clamp(dot(normalize(rope), face) * 0.6,
                                                                                    Real(-0.6), Real(0.6)))
                                                            : 0;
                pose.orientation = yawTo(face) * Quat::fromAxisAngle(Vec3(1, 0, 0), swingLean);
                pose.armR = normalize(Vec3(-0.1, 1, 0.2));   // (up; onto the rope below)
                pose.armL = normalize(Vec3(0.8, -0.4, 0.1));
                pose.legL = normalize(Vec3(0.1, -1, -0.3));
                pose.legR = normalize(Vec3(-0.1, -1, -0.15));
                pose.elbowL = 0.5;
                pose.kneeL = 0.3;
                pose.kneeR = 0.55;
                break;
            }
            case PlayerPose::Mode::Walk:
            case PlayerPose::Mode::Hidden:   // (the freecam: the body left standing where it was)
                step.posed = onFeet(*p, body->position - Vec3(0, now, 0), yawTo(face), pose.scale, hSpeed, dt);
                playing = true;
                break;
            case PlayerPose::Mode::Air: {
                const Vec3 feet = body->position - Vec3(0, now, 0);
                step.posed = stepping ? onFeet(*p, feet, yawTo(face), pose.scale, hSpeed, dt)
                                      : inAir(*p, feet, yawTo(face), pose.scale, dt);
                playing = true;
                break;
            }
            default:
                pose.orientation = yawTo(face);
                break;
        }
        // the hands that hold something land on it whatever the kit's arms measure
        const bool holds = p->mode == PlayerPose::Mode::Climb || p->mode == PlayerPose::Mode::Ladder ||
                           p->mode == PlayerPose::Mode::PlaySwing || p->mode == PlayerPose::Mode::Bars ||
                           (p->mode == PlayerPose::Mode::Mantle && p->progress <= 0.75) ||
                           (p->mode == PlayerPose::Mode::Board && p->board == 1);
        grips.hand[0] = grips.hand[1] = holds;
        grips.hip = p->mode == PlayerPose::Mode::PlaySwing;   // (sat on its seat)
        blocks = poseBlocks(pose);
        size = pose.scale;
        if (kit_.valid() && !playing) step.posed = kit_.pose(blocks, size, grips);
        // THE ARM ON THE ROPE: out along it from the shoulder, whatever the rest of the body does (the rope is drawn
        // from this hand: PlayerPose::drawnHand)
        if (kit_.valid() && roped && !holds)
            kit_.reach(step.posed, 1, p->rope[std::min(4, p->ropePoints - 1)]);
        playing = true;
    }
    if (!kit_.valid()) return;
    if (!playing) step.posed = kit_.pose(blocks, size, grips);
    // from what it was doing
    const bool fresh = firstShow || snap || now_.posed.joints.empty();
    if (doing != static_cast<int>(PlayerPose::Mode::Walk)) {
        stillFor_ = 0;   // (back on its feet it goes straight on)
        crouch_ = 0;
    }
    if (!fresh && doing != doing_) {
        left_ = anim::KitBody::moved(now_.posed, now_.centre * -1.0);
        leftFor_ = 0;
        leaveIn_ = blendInto(doing_, doing);
    }
    doing_ = doing;
    leftFor_ += dt;
    if (!fresh && leftFor_ < leaveIn_) {
        const Real k = leftFor_ / leaveIn_;
        step.posed = kit_.blend(anim::KitBody::moved(left_, step.centre), step.posed, k * k * (3 - 2 * k));
    } else {
        leaveIn_ = 0;
    }
    before_ = fresh ? step : now_;
    now_ = step;
    aboard_ = ps != nullptr && !ragdoll;
}

void PlayerBodySystem::put(World& world, const Vec3& at, const Vec3& was) {
    Transform* t = world.get<Transform>(body_);
    PrevTransform* pt = world.get<PrevTransform>(body_);
    if (!t) return;
    t->position = at;
    if (pt) {
        pt->value = *t;
        pt->value.position = was;
    }
}

void PlayerBodySystem::wear(FrameContext& ctx, const Step& step) {
    Renderable* r = ctx.world.get<Renderable>(body_);
    if (!r || !kit_.valid()) return;
    const Vec3 origin = kit_.hip(step.posed);
    const Vec3 was = haveMesh_ ? kit_.hip(drawn_.posed) : origin;
    bool same = haveMesh_ && step.headless == drawn_.headless && step.posed.size == drawn_.posed.size;
    for (std::size_t i = 0; same && i < step.posed.joints.size(); ++i) {
        const anim::KitBody::Move &a = step.posed.joints[i], &b = drawn_.posed.joints[i];
        const Quat &p = a.turn, &q = b.turn;
        same = ((a.shift - origin) - (b.shift - was)).lengthSquared() < 1e-10 &&
               std::abs(p.x - q.x) + std::abs(p.y - q.y) + std::abs(p.z - q.z) + std::abs(p.w - q.w) < 1e-5;
    }
    if (same) return;
    const MeshHandle old = r->mesh;
    r->mesh = ctx.assets.acquireMesh(kit_.mesh(step.posed, step.headless ? anim::KitBody::Headless : anim::KitBody::Whole, origin));
    ctx.assets.releaseMesh(old);
    drawn_ = step;
    haveMesh_ = true;
}

// Where the hands are as drawn, for what hangs from them; none: the body is not drawn.
void PlayerBodySystem::showHands(World& world, Entity player, const anim::KitBody& kit, const anim::KitBody::Posed* posed) {
    PlayerPose* p = player.valid() ? world.get<PlayerPose>(player) : nullptr;
    if (!p) return;
    p->handsDrawn = posed != nullptr;
    for (int k = 0; posed && k < 2; ++k) p->drawnHand[k] = kit.grip(*posed, k);
}

void PlayerBodySystem::render(FrameContext& ctx) {
    if (!made_ || !kit_.valid()) return;
    World& world = ctx.world;
    Entity player;
    world.each<Transform, CharacterController, ControlledBy>(
        [&](Entity e, Transform&, CharacterController&, ControlledBy&) {
            if (!player.valid()) player = e;
        });
    if (!shown_) return showHands(world, player, kit_, nullptr);
    if (Renderable* r = world.get<Renderable>(body_)) {
        const Wetness* wet = player.valid() ? world.get<Wetness>(player) : nullptr;   // (how wet, ADR-0616)
        r->instanceWet = wet ? wet->wet : 0.0f;
    }
    if (!driving_) {
        // between the last two steps, as everything that moves is drawn
        const Real k = std::clamp(static_cast<Real>(ctx.interpolation), Real(0), Real(1));
        const Vec3 hipWas = kit_.hip(before_.posed), hipNow = kit_.hip(now_.posed);
        Step frame = now_;
        // aboard: the rider is where RidingSystem's render put them (the carrier as drawn); the body goes with them
        const Transform* rider = aboard_ && player.valid() ? world.get<Transform>(player) : nullptr;
        if (rider) {
            frame.posed = kit_.blend(anim::KitBody::moved(before_.posed, rider->position - before_.centre),
                                     anim::KitBody::moved(now_.posed, rider->position - now_.centre), k);
        } else {
            frame.posed = kit_.blend(before_.posed, now_.posed, k);
        }
        wear(ctx, frame);
        const Vec3 at = kit_.hip(frame.posed);
        put(world, rider ? at : hipNow, rider ? at : hipWas);
        showHands(world, player, kit_, &frame.posed);
        return;
    }
    const PlayerPose* p = player.valid() ? world.get<PlayerPose>(player) : nullptr;
    const InVehicle* iv = player.valid() ? world.get<InVehicle>(player) : nullptr;
    const CharacterController* cc = player.valid() ? world.get<CharacterController>(player) : nullptr;
    const Vehicle* v = iv && world.alive(iv->vehicle) ? world.get<Vehicle>(iv->vehicle) : nullptr;
    const Transform* ct = v ? world.get<Transform>(iv->vehicle) : nullptr;
    const Passenger* rider = player.valid() ? world.get<Passenger>(player) : nullptr;
    if (!p || !cc || !v || !ct || !rider || !rider->haveDrawn) return;
    // the vehicle as the renderer draws it this frame: the riding component's (RidingSystem's render, which runs
    // first), the one place that knows -- the driver sits in it as every rider does
    Transform drawn;
    drawn.position = Vec3(rider->drawn.m[0][3], rider->drawn.m[1][3], rider->drawn.m[2][3]);
    drawn.orientation = Quat::fromRotationMatrix(rider->drawn);
    Step step;
    const Real size = std::min((cc->halfHeight + cc->radius) / BlockBody::kHalfHeight, seatFit(v->seat.headroom));
    anim::KitBody::Held grips;
    grips.hand[0] = grips.hand[1] = grips.feet = grips.hip = true;
    SeatSway sway;
    sway.lean = p->seatLean;
    sway.nod = p->seatNod;
    Blocks blocks = poseBlocks(seatedPose(v->seat, sway, p->steer, p->crank, size));
    const Vec3 hip = v->hipPoint();
    for (PartTransform& b : blocks) {
        b.position = drawn.position + drawn.orientation.rotate(hip + b.position);
        b.orientation = drawn.orientation * b.orientation;
    }
    step.posed = kit_.pose(blocks, size, grips);
    wear(ctx, step);
    // drawn where it is put: the interpolation is already in it
    const Vec3 at = kit_.hip(step.posed);
    put(world, at, at);
    showHands(world, player, kit_, &step.posed);
}

}  // namespace engine
