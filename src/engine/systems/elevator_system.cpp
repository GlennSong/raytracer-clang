#include "elevator_system.h"
#include "../interact_broker.h"

#include "physics_system.h"
#include "../components.h"
#include "../lights/light_kinds.h"   // lightKindId (ADR-0362)
#include "../world.h"
#include "../../log.h"
#include "../procgen/city/shape_grammar.h"
#include "../audio/sfx.h"
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <limits>
#ifdef RT_ENABLE_IMGUI
#include <imgui.h>
#endif

namespace engine {

namespace {
// The DEFAULT drop from the passed position to the feet (the lab capsule:
// halfHeight 0.6 + radius 0.3). The real one comes from the player's own
// CharacterController — see ElevatorSystem::step's `feetDrop`.
constexpr Real kFeet = 0.9;
constexpr Real kLeafW = 0.55;        // one leaf of the 1.1 m hoistway door
constexpr Real kLeafT = 0.04;
constexpr Real kWallMid = -0.075;    // the leaf slides inside the 0.15 m wall

Quat yawOf(const CoreShaft& hw) {
    // A box's local +Z along the shaft's v (the facing convention yaw = atan2(dir.x, dir.z)).
    return Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(hw.frame.v.x, hw.frame.v.y));
}

// The landing door of hoistway `i` on `storey`, mid-height (where a sound is heard from).
Vec3 doorAtImpl(const CorePlan& core, const std::vector<Real>& storeyY, std::size_t i, int storey) {
    const CoreShaft& hw = core.hoistways[i];
    const int k = std::max(0, std::min(static_cast<int>(storeyY.size()) - 1, storey));
    return hw.at(hw.doorX, -0.2, storeyY[static_cast<std::size_t>(k)] + 1.4);
}

long long leafKey(int storey, int hoistway, bool left) {
    return (static_cast<long long>(storey) << 9) | (static_cast<long long>(hoistway) << 1) | (left ? 1 : 0);
}

RenderMaterial steel() {
    // Brushed steel, but only a little metallic: a strongly metallic surface
    // inside a room with nothing to reflect renders black (the hoistway
    // leaves read as holes from the 22nd floor).
    RenderMaterial m;
    m.albedo = {0.62, 0.62, 0.64};
    m.metallic = 0.25f;
    m.roughness = 0.45f;
    m.flags |= RenderMaterial::FLAG_INDOOR;   // (a lift is indoors: the room's light and the storey's reflections, not the street's)
    return m;
}

// The CAB's own finish (Glenn's third walk, 2026-09-15: an open cab at the
// lobby "read as a shaft"): the steel above, inside a box lit only by its
// ceiling panel, went dark blue-grey — the same tone as the hoistway's own
// skins — so a rider could not tell the cab from the shaft. Pale, matte
// laminate, no metal: it takes the cab's light and reads as a room.
RenderMaterial cabWall() {
    RenderMaterial m;
    m.albedo = {0.74, 0.73, 0.70};
    m.metallic = 0.03f;
    m.roughness = 0.55f;
    m.flags |= RenderMaterial::FLAG_INDOOR;
    return m;
}
}  // namespace

void ElevatorSystem::onStart(FrameContext& ctx) {
    onRequest_ = ctx.events.listen<ElevatorRequest>([this](const ElevatorRequest& r) {
        if (r.call) callEdge_ = true;
        floorDelta_ += r.pick;
    });
    answers_.bind(ctx.commands, "ElevatorSystem", "elevator?", "no bank");
    // E is the interaction broker's (interact_broker.h): the lift OFFERS its call / go, and acts on the command.
    ctx.actions.bindButton("elevator_floor_up", KeyCode::Up);
    ctx.actions.bindButton("elevator_floor_down", KeyCode::Down);
    ctx.actions.bindButton("elevator_floor_ground", KeyCode::Left);
    ctx.actions.bindButton("elevator_floor_top", KeyCode::Right);
    ctx.actions.bindButton("elevator_fast", KeyCode::LeftShift);
    // ...and on a controller (Glenn, 2026-10-02: "use the arrow keys on the dpad to select floors"): the D-pad
    // picks, left trigger held for ten at a time.
    ctx.actions.bindButton("elevator_floor_up", GamepadButton::DpadUp);
    ctx.actions.bindButton("elevator_floor_down", GamepadButton::DpadDown);
    ctx.actions.bindButton("elevator_floor_ground", GamepadButton::DpadLeft);
    ctx.actions.bindButton("elevator_floor_top", GamepadButton::DpadRight);
    ctx.actions.bindButton("elevator_fast", GamepadAxis::LeftTrigger);
    // The sounds, made once (engine/audio/sfx.h).
    audioReady_ = ctx.audio.ready();
    if (audioReady_) {
        const uint32_t rate = ctx.audio.sampleRate();
        auto clip = [&](const std::vector<float>& pcm) { return ctx.audio.createClip(pcm.data(), pcm.size(), 1, rate); };
        clipButton_ = clip(sfx::elevatorButton(rate, 3));
        clipDoors_ = clip(sfx::elevatorDoors(rate, 5));
        clipDingUp_ = clip(sfx::elevatorDing(true, rate, 7));
        clipDingDown_ = clip(sfx::elevatorDing(false, rate, 7));
        clipHum_ = clip(sfx::elevatorHum(rate, 9));
    }
}

void ElevatorSystem::update(FrameContext& ctx) {
    // THE BROKER'S COMMAND (E at the lift) and this frame's OFFER: at a hoistway door, call that cab; in a cab,
    // go to the floor picked (or open the doors at this one). Edges latch for fixedUpdate.
    {
        Entity player;
        ctx.world.each<Transform, ControlledBy>([&](Entity e, Transform&, ControlledBy&) { if (!player.valid()) player = e; });
        InteractCommand cmd;
        if (player.valid() && takeInteractCommand(ctx.world, player, "elevator", cmd)) callEdge_ = true;
        if (player.valid() && !ctx.world.has<InVehicle>(player) && (status_.inCab || status_.atDoor)) {
            InteractOffer o;
            o.provider = "elevator";
            o.name = "elevator";
            o.anchor = status_.anchor;
            o.inVolume = true;
            o.needsSight = false;
            if (status_.inCab)
                o.tap = status_.moving ? std::string() : status_.selected != status_.floor
                                                              ? "go to floor " + std::to_string(status_.selected)
                                                              : "open the doors";
            else
                o.tap = "call the lift";
            if (!o.tap.empty()) offerInteraction(ctx.world, player, o);
        }
    }
    // THE FLOOR PICKER: a press steps one floor (ten with Shift); held, it repeats after 0.35 s and speeds up
    // to ~30 floors a second; Left / Right go straight to the ground / the top.
    const int stepN = ctx.actions.held("elevator_fast") ? 10 : 1;
    const Real fdt = std::max(0.0, std::min(ctx.frameDelta, 0.1));
    auto picker = [&](const char* action, Real& hold, int sign) {
        if (ctx.actions.pressed(action)) { floorDelta_ += sign * stepN; hold = 0; repeatAcc_ = 0; return; }
        if (!ctx.actions.held(action)) { hold = -1; return; }
        if (hold < 0) return;
        hold += fdt;
        if (hold < 0.35) return;
        const Real rate = 8.0 + 22.0 * std::min(Real(1), (hold - 0.35) / 1.5);   // floors a second
        repeatAcc_ += rate * fdt;
        while (repeatAcc_ >= 1.0) { floorDelta_ += sign * stepN; repeatAcc_ -= 1.0; }
    };
    picker("elevator_floor_up", holdUp_, 1);
    picker("elevator_floor_down", holdDown_, -1);
    if (ctx.actions.pressed("elevator_floor_ground")) floorDelta_ -= 100000;
    if (ctx.actions.pressed("elevator_floor_top")) floorDelta_ += 100000;
}

void ElevatorSystem::fixedUpdate(FrameContext& ctx) {
    Vec3 player;
    Real feetDrop = kFeet;
    bool found = false;
    ctx.world.each<Transform, ControlledBy>([&](Entity e, Transform& t, ControlledBy&) {
        if (found) return;
        if (ctx.world.has<InVehicle>(e)) return;   // no elevators from a car seat
        player = t.position;
        // The player's OWN capsule, not the one the tests happen to use.
        if (const CharacterController* cc = ctx.world.get<CharacterController>(e))
            feetDrop = cc->halfHeight + cc->radius;
        found = true;
    });
    if (!found) { callEdge_ = false; floorDelta_ = 0; status_ = Status{}; return; }
    PhysicsWorld* phys = physics_ ? &physics_->physicsWorld() : nullptr;
    step(ctx.world, phys, ctx.assets, player, ctx.clock.fixedStep(), callEdge_, floorDelta_, feetDrop);
    // THE SOUNDS: this step's events, and the rider's cab humming with its speed.
    if (audioReady_) {
        for (const SfxEvent& ev : sfx_) {
            AudioPlayParams pp;
            pp.bus = AudioBus::Sfx;
            switch (ev.kind) {
                case Sfx::Button: pp.volume = 0.6f; ctx.audio.play(clipButton_, pp); break;
                case Sfx::Doors: pp.volume = 0.7f; ctx.audio.playAt(clipDoors_, ev.at, 18.0f, pp); break;
                case Sfx::DingUp: pp.volume = 0.8f; ctx.audio.playAt(clipDingUp_, ev.at, 30.0f, pp); break;
                case Sfx::DingDown: pp.volume = 0.8f; ctx.audio.playAt(clipDingDown_, ev.at, 30.0f, pp); break;
            }
        }
        const float hum = status_.inCab ? static_cast<float>(std::min(Real(1), status_.speed / SPEED)) : 0.0f;
        if (hum > 0.01f && !humVoice_.valid()) {
            AudioPlayParams pp;
            pp.loop = true; pp.volume = 0.0f; pp.bus = AudioBus::Sfx;
            humVoice_ = ctx.audio.play(clipHum_, pp);
        }
        if (humVoice_.valid()) {
            if (hum <= 0.01f) { ctx.audio.stop(humVoice_); humVoice_ = AudioVoiceHandle{}; }
            else {
                ctx.audio.setVoiceVolume(humVoice_, 0.15f + 0.45f * hum);
                ctx.audio.setVoicePitch(humVoice_, 0.85f + 0.3f * hum);
            }
        }
    }
    // The CAB LIGHT: a warm point in each cab, on the light board's cab channel (ADR-0362).
    // Without it the cab was lit by its ceiling panel's emission alone —
    // which lights nothing — and its floor went black in the shaft
    // (Glenn's third walk, 2026-09-15).
    std::vector<LightCandidate>& cabLights = ctx.view.lights.channel(LightChannel::Cabs);
    cabLights.clear();
    static const int cabKind = lightKindId("cab");
    for (const auto& kv : banks_) {
        const Bank& b = kv.second;
        for (std::size_t i = 0; i < b.cabs.size() && i < b.core.hoistways.size(); ++i) {
            const CoreShaft& hw = b.core.hoistways[i];
            const Cab& cab = b.cabs[i];
            LightCandidate pl;
            pl.kind = cabKind;
            pl.position = hw.at(hw.width * 0.5, 0.25 + CAB_D * 0.5, cab.y + CAB_H - 0.2);
            cabLights.push_back(pl);
        }
    }
    {   // `elevator?` on the control channel
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "inCab=%d atDoor=%d moving=%d floor=%d selected=%d floors=%d banks=%zu target=%d dir=%d cabFloor=%d",
                      status_.inCab ? 1 : 0, status_.atDoor ? 1 : 0, status_.moving ? 1 : 0, status_.floor,
                      status_.selected, status_.floors, banks_.size(), status_.target, status_.dir, status_.cabFloor);
        answers_.set("elevator?", buf);
    }
    callEdge_ = false;
    floorDelta_ = 0;
}

Vec3 ElevatorSystem::doorAt(const Bank& b, std::size_t i, int storey) {
    return doorAtImpl(b.core, b.storeyY, i, storey);
}

// THE HALL LANTERNS (Glenn: "above it arrows that show which way it's going"): over every hoistway door on the
// player's storey, an up lamp and a down lamp, lit while that cab travels that way, dark at rest.
void ElevatorSystem::syncLamps(World& world, AssetManager& assets, Bank& b, int playerStorey) {
    const int n = static_cast<int>(b.storeyY.size());
    if (n == 0) return;
    const int s = std::max(0, std::min(n - 1, playerStorey));
    for (std::size_t i = 0; i < b.core.hoistways.size() && i < b.cabs.size(); ++i) {
        if (b.lamps.size() <= i) {
            std::array<Lamp, 2> pair;
            for (int k = 0; k < 2; ++k) {
                pair[static_cast<std::size_t>(k)].mesh = assets.acquirePrimitive("box", Vec3(0.12, 0.07, 0.02));
                Entity e = world.create();
                world.add<Transform>(e, Transform{});
                world.add<PrevTransform>(e, PrevTransform{Transform{}});
                Renderable rd;
                rd.mesh = pair[static_cast<std::size_t>(k)].mesh;
                rd.drawClass = DrawClass::Structure;
                rd.drawDistance = 60.0;
                world.add<Renderable>(e, rd);
                pair[static_cast<std::size_t>(k)].entity = e;
            }
            b.lamps.push_back(pair);
        }
        const CoreShaft& hw = b.core.hoistways[i];
        const Cab& cab = b.cabs[i];
        const bool moving = cab.state == CabState::Moving;
        const Real y = b.storeyY[static_cast<std::size_t>(s)] - 0.05 + hw.doorHeight + 0.18;
        for (int k = 0; k < 2; ++k) {
            Lamp& l = b.lamps[i][static_cast<std::size_t>(k)];
            if (Transform* t = world.get<Transform>(l.entity)) {
                t->position = hw.at(hw.doorX, -0.17, y + (k == 0 ? 0.06 : -0.06));
                t->orientation = yawOf(hw);
                if (PrevTransform* pt = world.get<PrevTransform>(l.entity)) pt->value = *t;
            }
            if (Renderable* r = world.get<Renderable>(l.entity)) {
                const bool lit = moving && ((k == 0 && cab.dir > 0) || (k == 1 && cab.dir < 0));
                r->material.albedo = lit ? Vec3(0.9, 0.9, 0.9) : Vec3(0.12, 0.12, 0.13);
                r->material.emission = lit ? (k == 0 ? Vec3(0.4, 2.2, 0.8) : Vec3(2.4, 0.9, 0.3)) : Vec3(0, 0, 0);
            }
        }
    }
}

int ElevatorSystem::storeyOf(const Bank& b, Real y, Real feetDrop) {
    const Real feet = y - feetDrop + 0.4;   // a step of tolerance: mid-flight rounds up
    int k = 0;
    for (std::size_t i = 1; i < b.storeyY.size(); ++i)
        if (b.storeyY[i] <= feet) k = static_cast<int>(i);
    return k;
}

Real ElevatorSystem::cabY(std::size_t record, std::size_t i) const {
    auto it = banks_.find(record);
    if (it == banks_.end() || i >= it->second.cabs.size()) return std::numeric_limits<Real>::quiet_NaN();
    return it->second.cabs[i].y;
}

ElevatorSystem::Bank& ElevatorSystem::ensureBank(World& world, PhysicsWorld* phys, AssetManager& assets,
                                                 const BuildingRecord& r, std::size_t key) {
    auto it = banks_.find(key);
    if (it != banks_.end()) return it->second;
    Bank b;
    b.core = coreFor(r.plan, r.params, entranceEdgeFor(r.plan, r.params));
    for (const StoreyPlan& sp : storeyPlans(r.plan, r.params)) b.storeyY.push_back(r.baseY + sp.y0 + 0.05);
    for (std::size_t i = 0; i < b.core.hoistways.size(); ++i) {
        const CoreShaft& hw = b.core.hoistways[i];
        Cab cab;
        cab.y = b.storeyY.empty() ? r.baseY : b.storeyY[0];
        // Parts in the hoistway frame (u across, v in): a floor, a lit
        // ceiling, the back and the two sides; the front is open.
        struct Part { Vec3 half; Vec3 local; bool lit; bool dark; };
        const Real hw2 = CAB_W * 0.5, hd2 = CAB_D * 0.5;
        const Real u0 = hw.width * 0.5, vFront = 0.25, vMid = vFront + hd2 + 0.05;
        // The floor and ceiling reach to 5 cm off the door wall, so the sill
        // gap reads as a threshold, not a slot (the capsule could never fall
        // through a 0.25 m gap, but the eye would).
        const Real vDeck = (0.05 + vFront + CAB_D + 0.1) * 0.5, hDeck = vDeck - 0.05;
        // The cab DOORS: two leaves across the front, just inside the sill
        // (the hoistway leaves slide inside the wall, these at the cab's own
        // front), closed while the cab moves.
        const Real vDoor = vFront + 0.02;
        // Coincident faces are what z-fights, and the old cab was full of them:
        // the floor's TOP face sat exactly at cab.y, and so did the BOTTOM face
        // of the back wall, both side walls and both door leaves -- a
        // flickering seam right round the cab ("there's z-fighting on the
        // floor"). Every vertical part now starts kSink BELOW the floor's top
        // face, buried in the slab, and the ceiling dips kSink below the wall
        // tops. The floor itself keeps its top at cab.y, so walking in from the
        // landing is still stepless.
        constexpr Real kSink = 0.03;
        const Real wHalf = (CAB_H + kSink) * 0.5, wMidY = (CAB_H - kSink) * 0.5;
        const Real dTop = hw.doorHeight;
        const Real dHalf = (dTop + kSink) * 0.5, dMidY = (dTop - kSink) * 0.5;
        // The cab FRONT WALL, which the old cab simply did not have: a jamb
        // either side of the opening for the leaves to pocket into, and a
        // header across the top. It sits at vPanel, INSIDE the leaves (larger v
        // = nearer a rider), so an open leaf is occluded by it exactly the way
        // a real car door pocket works. The header is 1 cm thinner in v than
        // the jambs and overlaps them in u, so no two faces of the front wall
        // ever share a plane either.
        const Real vPanel = vDoor + 0.06;
        const Real jambIn = kLeafW;               // half the clear opening
        const Real jambW = hw2 - jambIn;          // the pocket; == kLeafW at CAB_W 2.2
        const Real hdrH = std::max(Real(0.005), (CAB_H - dTop) * 0.5);
        const Part parts[10] = {
            {{hw2 + 0.05, 0.06, hDeck}, {u0, -0.06, vDeck}, false, true},                    // floor
            {{hw2 + 0.05, 0.03, hDeck}, {u0, CAB_H, vDeck}, true, false},                    // ceiling
            {{hw2 + 0.05, wHalf, 0.05}, {u0, wMidY, vFront + CAB_D + 0.05}, false, false},   // back
            {{0.05, wHalf, hd2 + 0.05}, {u0 - hw2 - 0.05, wMidY, vMid}, false, false},       // left
            {{0.05, wHalf, hd2 + 0.05}, {u0 + hw2 + 0.05, wMidY, vMid}, false, false},       // right
            {{kLeafW * 0.5, dHalf, kLeafT * 0.5}, {hw.doorX - kLeafW * 0.5, dMidY, vDoor}, false, false},  // left leaf
            {{kLeafW * 0.5, dHalf, kLeafT * 0.5}, {hw.doorX + kLeafW * 0.5, dMidY, vDoor}, false, false},  // right leaf
            {{jambW * 0.5, wHalf, 0.03}, {hw.doorX - jambIn - jambW * 0.5, wMidY, vPanel}, false, false},  // left jamb
            {{jambW * 0.5, wHalf, 0.03}, {hw.doorX + jambIn + jambW * 0.5, wMidY, vPanel}, false, false},  // right jamb
            {{jambIn + 0.05, hdrH, 0.02}, {u0, dTop + hdrH, vPanel}, false, false},                       // header
        };
        cab.doorLeft = 5;
        cab.doorRight = 6;
        const Quat rot = yawOf(hw);
        for (const Part& p : parts) {
            const Vec3 pos = hw.at(p.local.x, p.local.z, cab.y + p.local.y);   // at(u, v, y)
            MeshHandle mh = assets.acquirePrimitive("box", p.half * 2.0);
            Entity e = world.create();
            Transform t;
            t.position = pos;
            t.orientation = rot;
            world.add<Transform>(e, t);
            world.add<PrevTransform>(e, PrevTransform{t});
            Renderable rd;
            rd.mesh = mh;
            rd.material = cabWall();
            if (p.dark) { rd.material.albedo = {0.36, 0.34, 0.32}; rd.material.metallic = 0.02f; rd.material.roughness = 0.7f; }
            if (p.lit) { rd.material.albedo = {0.9, 0.9, 0.9}; rd.material.metallic = 0.0f; rd.material.emission = Vec3(1.0, 0.97, 0.92) * 2.2; }
            rd.drawClass = DrawClass::Structure;
            rd.drawDistance = 200.0;
            world.add<Renderable>(e, rd);
            cab.entities.push_back(e);
            cab.meshes.push_back(mh);
            cab.local.push_back(p.local);
            cab.bodies.push_back(phys ? phys->addBox(p.half, pos, rot, BodyMotion::Kinematic, 0.0, 0.8)
                                      : INVALID_PHYSICS_BODY);
        }
        b.cabs.push_back(std::move(cab));
    }
    LOG_INFO << "[elevator] bank for record " << key << ": " << b.cabs.size() << " cabs, "
             << b.storeyY.size() << " storeys";
    return banks_.emplace(key, std::move(b)).first->second;
}

void ElevatorSystem::releaseBank(World& world, PhysicsWorld* phys, AssetManager& assets, std::size_t key) {
    auto it = banks_.find(key);
    if (it == banks_.end()) return;
    for (Cab& cab : it->second.cabs) {
        for (PhysicsBodyId id : cab.bodies) if (phys && id != INVALID_PHYSICS_BODY) phys->removeBody(id);
        for (Entity e : cab.entities) if (world.alive(e)) world.destroy(e);
        for (MeshHandle mh : cab.meshes) assets.releaseMesh(mh);
    }
    for (auto& kv : it->second.leaves) {
        if (phys && kv.second.body != INVALID_PHYSICS_BODY) phys->removeBody(kv.second.body);
        if (world.alive(kv.second.entity)) world.destroy(kv.second.entity);
        assets.releaseMesh(kv.second.mesh);
    }
    for (auto& pair : it->second.lamps)
        for (Lamp& l : pair) {
            if (world.alive(l.entity)) world.destroy(l.entity);
            assets.releaseMesh(l.mesh);
        }
    banks_.erase(it);
}

void ElevatorSystem::placeCab(World& world, PhysicsWorld* phys, const Bank&, Cab& cab, const CoreShaft& hw,
                              Real dt) {
    const Quat rot = yawOf(hw);
    // The cab leaves follow the hoistway leaves at the floor the cab is at:
    // open by doorT there, shut the moment it moves.
    const Real open = cab.state == CabState::Moving ? 0.0 : cab.doorT;
    for (std::size_t i = 0; i < cab.entities.size(); ++i) {
        Vec3 local = cab.local[i];
        if (static_cast<int>(i) == cab.doorLeft) local.x = hw.doorX - (kLeafW * 0.5 + kLeafW * open);
        if (static_cast<int>(i) == cab.doorRight) local.x = hw.doorX + (kLeafW * 0.5 + kLeafW * open);
        const Vec3 pos = hw.at(local.x, local.z, cab.y + local.y);   // at(u, v, y)
        if (Transform* t = world.get<Transform>(cab.entities[i])) {
            if (PrevTransform* pt = world.get<PrevTransform>(cab.entities[i])) pt->value = *t;
            t->position = pos;
            t->orientation = rot;
        }
        if (phys && cab.bodies[i] != INVALID_PHYSICS_BODY) phys->moveKinematic(cab.bodies[i], pos, rot, dt);
    }
}

void ElevatorSystem::syncLeaves(World& world, PhysicsWorld* phys, AssetManager& assets, Bank& b,
                                int playerStorey, Real dt) {
    const int n = static_cast<int>(b.storeyY.size());
    std::vector<long long> wanted;
    auto want = [&](int storey, int hw) {
        if (storey < 0 || storey >= n) return;
        wanted.push_back(leafKey(storey, hw, true));
        wanted.push_back(leafKey(storey, hw, false));
    };
    for (int hw = 0; hw < static_cast<int>(b.core.hoistways.size()); ++hw) {
        for (int s = playerStorey - LEAF_WINDOW; s <= playerStorey + LEAF_WINDOW; ++s) want(s, hw);
        want(b.cabs[static_cast<std::size_t>(hw)].floor, hw);
        want(b.cabs[static_cast<std::size_t>(hw)].target, hw);
    }
    std::sort(wanted.begin(), wanted.end());
    wanted.erase(std::unique(wanted.begin(), wanted.end()), wanted.end());
    // Drop the leaves outside the window.
    for (auto it = b.leaves.begin(); it != b.leaves.end();) {
        if (std::binary_search(wanted.begin(), wanted.end(), it->first)) { ++it; continue; }
        if (phys && it->second.body != INVALID_PHYSICS_BODY) phys->removeBody(it->second.body);
        if (world.alive(it->second.entity)) world.destroy(it->second.entity);
        assets.releaseMesh(it->second.mesh);
        it = b.leaves.erase(it);
    }
    // Create the missing ones and pose them all.
    for (long long key : wanted) {
        const bool left = key & 1;
        const int hwi = static_cast<int>((key >> 1) & 0xff);
        const int storey = static_cast<int>(key >> 9);
        const CoreShaft& hw = b.core.hoistways[static_cast<std::size_t>(hwi)];
        const Cab& cab = b.cabs[static_cast<std::size_t>(hwi)];
        const bool here = cab.floor == storey && cab.state != CabState::Moving;
        const Real open = here ? cab.doorT : 0.0;
        const Real u = hw.doorX + (left ? -1.0 : 1.0) * (kLeafW * 0.5 + kLeafW * open);
        const Real yBase = b.storeyY[static_cast<std::size_t>(storey)] - 0.05;
        const Vec3 pos = hw.at(u, kWallMid, yBase + hw.doorHeight * 0.5);   // at(u, v, y)
        const Quat rot = yawOf(hw);
        auto it = b.leaves.find(key);
        if (it == b.leaves.end()) {
            Leaf lf;
            lf.storey = storey;
            lf.hoistway = hwi;
            lf.left = left;
            lf.mesh = assets.acquirePrimitive("box", Vec3(kLeafW, hw.doorHeight, kLeafT));
            Entity e = world.create();
            Transform t;
            t.position = pos;
            t.orientation = rot;
            world.add<Transform>(e, t);
            world.add<PrevTransform>(e, PrevTransform{t});
            Renderable rd;
            rd.mesh = lf.mesh;
            rd.material = steel();
            rd.material.albedo = {0.5, 0.5, 0.53};
            rd.drawClass = DrawClass::Structure;
            rd.drawDistance = 150.0;
            world.add<Renderable>(e, rd);
            lf.entity = e;
            lf.body = phys ? phys->addBox(Vec3(kLeafW * 0.5, hw.doorHeight * 0.5, kLeafT * 0.5), pos, rot,
                                          BodyMotion::Kinematic, 0.0, 0.4)
                           : INVALID_PHYSICS_BODY;
            it = b.leaves.emplace(key, lf).first;
            continue;   // created in place; nothing to move this step
        }
        if (Transform* t = world.get<Transform>(it->second.entity)) {
            if (PrevTransform* pt = world.get<PrevTransform>(it->second.entity)) pt->value = *t;
            t->position = pos;
            t->orientation = rot;
        }
        if (phys && it->second.body != INVALID_PHYSICS_BODY) phys->moveKinematic(it->second.body, pos, rot, dt);
    }
}

void ElevatorSystem::step(World& world, PhysicsWorld* phys, AssetManager& assets, const Vec3& player,
                          Real dt, bool call, int floorDelta, Real feetDrop) {
    status_ = Status{};
    sfx_.clear();
    const CityBuildings* cb = nullptr;
    world.each<CityBuildings>([&](Entity, CityBuildings& c) { if (!cb) cb = &c; });
    if (!cb || cb->records.empty()) {
        // No city: no bank may outlive it (bodies would strand across a level change).
        std::vector<std::size_t> keys;
        for (const auto& kv : banks_) keys.push_back(kv.first);
        for (std::size_t key : keys) releaseBank(world, phys, assets, key);
        return;
    }
    const Vec2 xz(player.x, player.z);

    // The building the player is in, if it has a core.
    std::vector<const BuildingRecord*> nearby;
    cb->near(xz, 2.0, nearby);
    std::size_t insideKey = static_cast<std::size_t>(-1);
    for (const BuildingRecord* r : nearby) {
        if (!r->enterable || r->plan.size() < 3) continue;
        if (player.y < r->groundY - 0.5 || player.y > r->baseY + r->height + 0.5) continue;
        if (!pointInPolygon(r->plan, xz)) continue;
        if (!wantsCore(r->params)) continue;
        insideKey = static_cast<std::size_t>(r - cb->records.data());
        break;
    }
    // Free banks the player has left behind.
    std::vector<std::size_t> gone;
    for (const auto& kv : banks_) {
        if (kv.first == insideKey) continue;
        const Vec2 c = centroid(kv.second.core.rect());
        if ((c - xz).length() > RELEASE_M) gone.push_back(kv.first);
    }
    for (std::size_t key : gone) releaseBank(world, phys, assets, key);
    if (insideKey == static_cast<std::size_t>(-1)) return;
    const BuildingRecord& rec = cb->records[insideKey];
    Bank& b = ensureBank(world, phys, assets, rec, insideKey);
    if (!b.core.valid || b.cabs.empty() || b.storeyY.size() < 2) return;
    const int n = static_cast<int>(b.storeyY.size());
    const int f = storeyOf(b, player.y, feetDrop);

    // Where the player stands relative to the bank: in a cab, or at a door.
    int inCab = -1, atDoor = -1;
    for (std::size_t i = 0; i < b.cabs.size(); ++i) {
        const CoreShaft& hw = b.core.hoistways[i];
        const Vec2 q = hw.frame.toFrame(xz);
        const Real u0 = hw.width * 0.5 - CAB_W * 0.5, u1 = hw.width * 0.5 + CAB_W * 0.5;
        const Cab& cab = b.cabs[i];
        if (q.x >= u0 && q.x <= u1 && q.y >= 0.0 && q.y <= 0.3 + CAB_D &&
            player.y - feetDrop > cab.y - 0.6 && player.y - feetDrop < cab.y + 1.5)
            inCab = static_cast<int>(i);
        if (inCab < 0 && std::fabs(q.x - hw.doorX) < 1.0 && q.y < -0.1 && q.y > -CALL_M) atDoor = static_cast<int>(i);
    }

    // Verbs.
    if (inCab >= 0) {
        Cab& cab = b.cabs[static_cast<std::size_t>(inCab)];
        if (floorDelta != 0) b.selected = std::max(0, std::min(n - 1, b.selected + floorDelta));
        if (floorDelta != 0 || call) sfx_.push_back({Sfx::Button, player});
        if (call) {
            if (b.selected != cab.floor) {
                cab.target = b.selected;
                if (cab.state == CabState::Open || cab.state == CabState::Opening) cab.state = CabState::Closing;
            } else if (cab.state == CabState::Idle || cab.state == CabState::Closing) {
                cab.state = CabState::Opening;   // let them out again
            }
        }
    } else {
        b.selected = f;
        if (call && atDoor >= 0) {
            // THE CAB IN FRONT OF YOU (Glenn: "when I stand in front of the elevator to call it it doesn't call that
            // elevator"): a hall call is that hoistway's. A cab moving through this storey on its way stops here; one
            // moving away finishes its trip and comes back (pending) -- never turned round mid-shaft (it would flip
            // its velocity and drop its rider).
            sfx_.push_back({Sfx::Button, player});
            Cab& c = b.cabs[static_cast<std::size_t>(atDoor)];
            const Real yHere = b.storeyY[static_cast<std::size_t>(f)];
            if (c.state == CabState::Moving) {
                const Real yT = b.storeyY[static_cast<std::size_t>(std::max(0, std::min(n - 1, c.target)))];
                const bool onTheWay = (yHere - c.y) * (yT - c.y) > 0 && std::fabs(yHere - c.y) < std::fabs(yT - c.y);
                if (onTheWay) { c.pending = c.target; c.target = f; }
                else c.pending = f;
            } else {
                c.target = f;
                if (c.floor == f && (c.state == CabState::Idle || c.state == CabState::Closing)) {
                    c.state = CabState::Opening;
                    sfx_.push_back({Sfx::Doors, doorAt(b, static_cast<std::size_t>(atDoor), f)});
                }
                else if (c.floor == f && c.state == CabState::Open) c.dwell = DWELL_S;
                else if (c.state == CabState::Open || c.state == CabState::Opening) c.state = CabState::Closing;
            }
        }
    }

    // The cabs.
    bool anyMoving = false;
    for (std::size_t i = 0; i < b.cabs.size(); ++i) {
        Cab& cab = b.cabs[i];
        const Real yTarget = b.storeyY[static_cast<std::size_t>(std::max(0, std::min(n - 1, cab.target)))];
        switch (cab.state) {
            case CabState::Idle:
                cab.vel = 0;
                if (cab.target == cab.floor && cab.pending >= 0) { cab.target = cab.pending; cab.pending = -1; }
                if (cab.target != cab.floor) cab.state = CabState::Moving;
                break;
            case CabState::Opening:
                cab.doorT = std::min(Real(1), cab.doorT + dt / DOOR_S);
                if (cab.doorT >= 1) { cab.state = CabState::Open; cab.dwell = DWELL_S; }
                break;
            case CabState::Open:
                if (static_cast<int>(i) == inCab) cab.dwell = std::max(cab.dwell, Real(1.0));
                cab.dwell -= dt;
                if (cab.dwell <= 0 && cab.pending >= 0 && cab.target == cab.floor) { cab.target = cab.pending; cab.pending = -1; }
                if (cab.dwell <= 0 || cab.target != cab.floor) {
                    cab.state = CabState::Closing;
                    sfx_.push_back({Sfx::Doors, doorAt(b, i, cab.floor)});
                }
                break;
            case CabState::Closing:
                cab.doorT = std::max(Real(0), cab.doorT - dt / DOOR_S);
                if (cab.doorT <= 0) cab.state = cab.target != cab.floor ? CabState::Moving : CabState::Idle;
                break;
            case CabState::Moving: {
                const Real d = yTarget - cab.y;
                const Real dir = d >= 0 ? 1.0 : -1.0;
                const Real allowed = std::sqrt(std::max(Real(0), 2.0 * ACCEL * std::fabs(d)));
                cab.vel = std::min({SPEED, allowed, cab.vel + ACCEL * dt});
                Real stepY = cab.vel * dt;
                cab.dir = d >= 0 ? 1 : -1;
                if (stepY >= std::fabs(d)) {
                    cab.y = yTarget;
                    cab.vel = 0;
                    cab.floor = cab.target;
                    cab.state = CabState::Opening;
                    cab.doorT = 0;
                    // The ARRIVAL: the chime (rising for an up car), then the doors.
                    const Vec3 at = doorAt(b, i, cab.floor);
                    sfx_.push_back({cab.dir > 0 ? Sfx::DingUp : Sfx::DingDown, at});
                    sfx_.push_back({Sfx::Doors, at});
                } else {
                    cab.y += dir * stepY;
                }
                anyMoving = anyMoving || cab.state == CabState::Moving;
                break;
            }
        }
        placeCab(world, phys, b, cab, b.core.hoistways[i], dt);
    }
    syncLeaves(world, phys, assets, b, f, dt);
    syncLamps(world, assets, b, f);

    status_.inCab = inCab >= 0;
    status_.atDoor = atDoor >= 0;
    if (inCab >= 0) {
        status_.anchor = doorAt(b, static_cast<std::size_t>(inCab), 0);
        status_.anchor.y = b.cabs[static_cast<std::size_t>(inCab)].y + 1.4;   // the door, riding with the cab
    } else if (atDoor >= 0) {
        status_.anchor = doorAt(b, static_cast<std::size_t>(atDoor), f);    // the door, 1.4 m up
    }
    status_.floors = n;
    status_.selected = b.selected;
    auto passing = [&](const Cab& cab) {   // the storey a moving cab's floor is nearest: the indicator's number
        int k = 0;
        for (std::size_t s = 1; s < b.storeyY.size(); ++s)
            if (std::fabs(b.storeyY[s] - cab.y) < std::fabs(b.storeyY[static_cast<std::size_t>(k)] - cab.y))
                k = static_cast<int>(s);
        return k;
    };
    if (inCab >= 0) {
        const Cab& cab = b.cabs[static_cast<std::size_t>(inCab)];
        status_.moving = cab.state == CabState::Moving;
        status_.floor = status_.moving ? passing(cab) : cab.floor;
        status_.cabFloor = status_.floor;
        status_.target = cab.target;
        status_.dir = status_.moving ? cab.dir : 0;
        status_.speed = cab.vel;
    } else {
        status_.floor = f;
        status_.moving = anyMoving;
        if (atDoor >= 0) {
            const Cab& cab = b.cabs[static_cast<std::size_t>(atDoor)];
            const bool travelling = cab.state == CabState::Moving;
            status_.cabFloor = travelling ? passing(cab) : cab.floor;
            status_.target = cab.target;
            status_.dir = travelling ? cab.dir : 0;
        }
    }
}

void ElevatorSystem::render(FrameContext& ctx) {
#ifdef RT_ENABLE_IMGUI
    if (!status_.inCab && !status_.atDoor) return;
    ImGui::SetNextWindowPos(ImVec2(24.0f, static_cast<float>(ctx.windowHeight) - 96.0f), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.55f);
    ImGui::Begin("Elevator", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoInputs |
                     ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoSavedSettings);
    if (status_.inCab) {
        ImGui::Text("ELEVATOR   floor %d of %d", status_.floor, status_.floors - 1);
        if (status_.moving) ImGui::Text("going %s to floor %d", status_.dir < 0 ? "down" : "up", status_.target);
        else {
            ImGui::Text("floor %d", status_.selected);
            if (ctx.actions.gamepadInUse())
                ImGui::Text("D-pad Up / Down: pick (hold to run, LT: 10)   Left / Right: ground / top");
            else
                ImGui::Text("Up / Down: pick (hold to run, Shift: 10)   Left / Right: ground / top");
        }
    } else {
        ImGui::Text("ELEVATOR   floor %d", status_.floor);
        if (status_.dir != 0) {   // the cab you called, on its way: where it is and whether it is yours yet
            const bool coming = status_.dir > 0 ? status_.floor > status_.cabFloor : status_.floor < status_.cabFloor;
            ImGui::Text("cab at %d, %s %s", status_.cabFloor, coming ? "coming" : "going", status_.dir < 0 ? "down" : "up");
        } else if (status_.cabFloor != status_.floor) {
            ImGui::Text("cab at %d", status_.cabFloor);
        }
    }
    ImGui::End();
#else
    (void)ctx;
#endif
}

void ElevatorSystem::onStop(FrameContext& ctx) {
    if (humVoice_.valid()) { ctx.audio.stop(humVoice_); humVoice_ = AudioVoiceHandle{}; }
    PhysicsWorld* phys = physics_ ? &physics_->physicsWorld() : nullptr;
    std::vector<std::size_t> keys;
    for (const auto& kv : banks_) keys.push_back(kv.first);
    for (std::size_t key : keys) releaseBank(ctx.world, phys, ctx.assets, key);
    status_ = Status{};
}

}  // namespace engine
