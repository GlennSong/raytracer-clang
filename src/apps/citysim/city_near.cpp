#include "city_near.h"

#include "../../engine/asset_manager.h"
#include "../../engine/components.h"
#include "../../engine/physics/physics_world.h"
#include "../../engine/systems/physics_system.h"
#include "../../engine/world.h"
#include "../../engine/audio/audio_engine.h"
#include "../../engine/audio/sfx.h"   // horn: the honk of a lane car near the player (ADR-0451)
#include "../../log.h"
#include "city_physics.h"
#include "city_render.h"

#include "../../engine/script_assets.h"
#include "../../engine/scripting/procgen_bindings.h"
#include "../../engine/scripting/script_modules.h"
#include "../../engine/scripting/script_vm.h"
#include "../../engine/scripting/vehicle_spec.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace citysim {

using engine::Entity;
using engine::Real;
using engine::Vec2;
using engine::Vec3;

namespace {
const char* const kOwner = "CityNearSystem";
}  // namespace

std::unique_ptr<engine::ScriptVM> openVehiclesLibrary(std::string* why) {
#ifdef RT_ENABLE_SCRIPTING
    std::unique_ptr<engine::ScriptVM> vm = std::make_unique<engine::ScriptVM>();
    engine::openProcgenLibrary(*vm);
    engine::openModuleLoader(*vm, engine::makeModuleSource(""));
    const std::string lib = engine::loadScriptCode("vehicles.lua", "");
    std::string err;
    if (lib.empty() || !vm->doString(lib, &err)) {
        if (why) *why = lib.empty() ? "no vehicles.lua" : "vehicles.lua: " + err;
        return nullptr;
    }
    return vm;
#else
    if (why) *why = "a build without scripting has no vehicles.lua";
    return nullptr;
#endif
}

bool slotVehicleSpec(const CityRenderSystem& city, int slot, engine::VehicleSpec& spec, std::string* recipeOut,
                     std::string* why, engine::ScriptVM* vehicles) {
#ifdef RT_ENABLE_SCRIPTING
    std::string recipe;
    Vec3 paint;
    if (!city.carDrivable(slot, recipe, paint)) {
        if (why) *why = "fleet slot " + std::to_string(slot) + " has no drivable recipe";
        return false;
    }
    std::unique_ptr<engine::ScriptVM> own;
    if (!vehicles) {
        own = openVehiclesLibrary(why);
        if (!own) return false;
        vehicles = own.get();
    }
    std::string err;
    char chunk[256];
    std::snprintf(chunk, sizeof chunk, "return vehicle.%s(seed, { color = { %.4f, %.4f, %.4f } })", recipe.c_str(), paint.x,
                  paint.y, paint.z);
    if (!engine::loadVehicleSpec(*vehicles, chunk, 1u, spec, &err)) {
        if (why) *why = "fleet slot " + std::to_string(slot) + "'s drivable " + recipe + ": " + err;
        return false;
    }
    if (recipeOut) *recipeOut = recipe;
    return true;
#else
    (void)city;
    (void)slot;
    (void)spec;
    (void)recipeOut;
    (void)vehicles;
    if (why) *why = "a build without scripting has no drivable recipes";
    return false;
#endif
}

// ---- The system -------------------------------------------------------------------------------------------------------

void CityNearSystem::onStart(engine::FrameContext& ctx) {
    world_ = &ctx.world;
    // THE PLAYER'S CAR AGAINST A LANE CAR (ADR-0716): a Jolt car's chassis (the player's, or one the player left) meets
    // a driven car's kinematic box. Closing fast enough, the driving makes the struck car a wreck where it stands.
    onCollision_ = ctx.events.listen<engine::Collision>([this](const engine::Collision& col) {
        if (col.persisted || !world_ || !boxes_) return;
        driving::Driving* d = city_.simMutable().drivingV2Mutable();
        if (!d) return;
        engine::PhysicsWorld& pw = physics_.physicsWorld();
        bool aIsVehicle = false, bIsVehicle = false;
        world_->each<engine::Vehicle>([&](Entity, engine::Vehicle& v) {
            if (v.vehicleId == engine::PhysicsWorld::INVALID_VEHICLE) return;
            const engine::PhysicsBodyId id = pw.vehicleBody(v.vehicleId);
            aIsVehicle = aIsVehicle || id == col.bodyA;
            bIsVehicle = bIsVehicle || id == col.bodyB;
        });
        if (aIsVehicle == bIsVehicle) return;   // (neither, or two Jolt cars: physics' own business)
        const engine::PhysicsBodyId other = aIsVehicle ? col.bodyB : col.bodyA;
        driving::CarId struck;
        world_->each<CityCarOnLane>([&](Entity e, CityCarOnLane& lane) {
            if (!struck.valid() && lane.driven && boxes_->entityCarBox(*world_, e) == other) struck = lane.car;
        });
        if (!struck.valid()) return;
        if (d->strike(struck, col.speed)) {
            ++counts_.struck;
            LOG_INFO << "[near] the player's car struck car " << struck.index << " at " << col.speed << " m/s: a wreck";
        } else {
            ++counts_.bumps;
        }
    });
    if (!ctx.commands) return;
    ctx.commands->add("near", "near key",
                      "`near key`: VehicleSystem's own key to get in or out, pressed on the next frame.",
                      [this](const engine::ControlCommand& c) -> std::string {
                          if (c.args.empty() || c.args[0] != "key") return "err usage: near key";
                          pressEnter_ = true;
                          return std::string("ok the key to get in or out, pressed on the next frame (VehicleSystem's "
                                             "own: the nearest car within its reach, no looking at it needed)");
                      },
                      kOwner);
    // WHAT IS IN DRIVERS' WAYS (ADR-0451): every driven car whose driver sees something in its way, nearest first by
    // how far ahead it is: where the car is, its speed, and what it sees
    ctx.commands->add("things?", "things?",
                      "Every driven car that sees something in its way (ADR-0451): its number, where it "
                      "is, its speed, how far ahead the thing is and how long it has stood; the horns, swerves and other "
                      "ways so far.",
                      [this](const engine::ControlCommand&) -> std::string {
                          if (!world_) return "err no world yet";
                          const driving::Driving* d = city_.sim().drivingV2();
                          if (!d || !d->roads()) return "err no driving";
                          std::string out = "ok";
                          char buf[256];
                          for (const driving::Car& c : d->cars()) {
                              if (!c.driven) continue;
                              const driving::ThingAhead* t = d->thingAhead(c.id);
                              if (!t || !t->found) continue;
                              const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), c);
                              std::snprintf(buf, sizeof buf, " | car %u at %.1f %.1f, %.2f m/s, a thing %.1f m ahead%s",
                                            c.id.index, pose.front.x, pose.front.z,
                                            c.speed, t->distance, t->moves < driving::kThingStillBelow ? ", standing" : ", moving");
                              out += buf;
                          }
                          const driving::Driving::ThingCounts& tc = d->thingCounts();
                          std::snprintf(buf, sizeof buf, " | horns %llu, swerves %llu, other ways %llu",
                                        static_cast<unsigned long long>(tc.horns), static_cast<unsigned long long>(tc.swerves),
                                        static_cast<unsigned long long>(tc.anotherWays));
                          out += buf;
                          return out;
                      },
                      kOwner);
    // AT THE CROSSWALKS (ADR-0452): people waiting at a kerb end or crossing, with the crosswalk (the road model's), its
    // control and its walk signal; drivers giving way at a crosswalk; cars on a green arrow; the counts
    ctx.commands->add("crosswalks?", "crosswalks?",
                      "People at the road model's crosswalks (ADR-0452): each one waiting at a kerb end or crossing, where, "
                      "which crosswalk, its control and walk signal; each driver giving way at one; each car on a connector "
                      "whose head shows a green arrow; and the counts so far.",
                      [this](const engine::ControlCommand&) -> std::string {
                          if (!world_) return "err no world yet";
                          const citysim::CitySim& sim = city_.sim();
                          const driving::Driving* d = sim.drivingV2();
                          const engine::RoadModel* m = d ? d->model() : nullptr;
                          if (!d || !m || !d->roads()) return "err no driving";
                          std::string out = "ok";
                          char buf[256];
                          for (std::size_t i = 0; i < sim.agents().size(); ++i) {
                              const citysim::Agent& a = sim.agents()[i];
                              if (!a.moving || a.crosswalkAt < 0) continue;
                              const engine::ModelCrosswalk* c = m->crosswalk(static_cast<uint32_t>(a.crosswalkAt));
                              if (!c) continue;
                              const driving::WalkSignal ws = driving::walkAtCrosswalk(d->rightOfWay(), static_cast<uint32_t>(a.crosswalkAt),
                                                                                      d->clockSeconds());
                              std::snprintf(buf, sizeof buf, " | walker %zu %s crosswalk %d at %.1f %.1f (%s, %s, junction %s)", i,
                                            a.onCrosswalk ? "on" : "waiting at", a.crosswalkAt, a.pos.x, a.pos.y,
                                            engine::crosswalkControlWord(c->control), driving::walkWord(ws),
                                            m->junctions[c->junction.index].id.c_str());
                              out += buf;
                              // WHY A WALKER WAITS (the person's own look for a gap, CitySim::gapToCross): the car that
                              // holds them, or "sees a gap" when none does (then the hold is elsewhere: lights, the queue)
                              if (!a.onCrosswalk) {
                                  std::string why;
                                  const bool gap = sim.gapToCross(a, static_cast<uint32_t>(a.crosswalkAt), a.crossWaited, false, &why);
                                  std::snprintf(buf, sizeof buf, " [waited %.0f s, %s%s]", a.crossWaited,
                                                gap ? "sees a gap" : "held: ", gap ? "" : why.c_str());
                                  out += buf;
                              }
                          }
                          for (const driving::Car& c : d->cars()) {
                              if (!c.driven) continue;
                              const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), c);
                              const uint32_t cw = d->crosswalkGivingWayAt(c.id);
                              if (cw != engine::kNoIndex) {
                                  std::snprintf(buf, sizeof buf, " | car %u gives way at crosswalk %u, at %.1f %.1f, %.2f m/s",
                                                c.id.index, cw, pose.front.x, pose.front.z, c.speed);
                                  out += buf;
                              }
                              if (d->roads()->paths[c.path.index].kind == engine::PathKind::Connector &&
                                  driving::lampShownAt(*d->roads(), d->rightOfWay(), c.path, d->clockSeconds()) == driving::Lamp::GreenArrow) {
                                  std::snprintf(buf, sizeof buf, " | car %u turns on a green arrow, at %.1f %.1f, %.2f m/s", c.id.index,
                                                pose.front.x, pose.front.z, c.speed);
                                  out += buf;
                              }
                          }
                          const citysim::CitySim::WalkStats& ws = sim.walkStats();
                          const driving::Driving::ThingCounts& tc = d->thingCounts();
                          std::snprintf(buf, sizeof buf, " | crossings %llu on walk, %llu at signs, %llu marked, %llu unmarked, %llu against "
                                        "the lights; drivers gave way %llu, %llu, %llu",
                                        static_cast<unsigned long long>(ws.crossings[0]), static_cast<unsigned long long>(ws.crossings[1]),
                                        static_cast<unsigned long long>(ws.crossings[2]), static_cast<unsigned long long>(ws.crossings[3]),
                                        static_cast<unsigned long long>(ws.crossings[4]),
                                        static_cast<unsigned long long>(tc.crosswalkGiveWays[0]),
                                        static_cast<unsigned long long>(tc.crosswalkGiveWays[1]),
                                        static_cast<unsigned long long>(tc.crosswalkGiveWays[2]));
                          out += buf;
                          return out;
                      },
                      kOwner);
    ctx.commands->add("near?", "near?",
                      "The city's cars and the player (ADR-0716): household cars the player took and gave back, driven "
                      "cars the player's car struck (wrecks) and bumped, horns played.",
                      [this](const engine::ControlCommand&) -> std::string {
                          char buf[200];
                          std::snprintf(buf, sizeof buf, "ok taken %u, given back %u, struck %u, bumped %u, horns played %u",
                                        counts_.taken, counts_.givenBack, counts_.struck, counts_.bumps, counts_.hornsPlayed);
                          return buf;
                      },
                      kOwner);
}

void CityNearSystem::onStop(engine::FrameContext& ctx) {
    if (ctx.commands) ctx.commands->removeOwnedBy(kOwner);
}

void CityNearSystem::update(engine::FrameContext& ctx) {
    if (!pressEnter_) return;
    pressEnter_ = false;
    ctx.actions.injectPress("enter_vehicle");
}

void CityNearSystem::fixedUpdate(engine::FrameContext& ctx) {
    world_ = &ctx.world;
    const driving::Driving* d = city_.sim().drivingV2();
    if (!d) return;
    giveBack(ctx.world);
    soundHorns(ctx, *d);
}

void CityNearSystem::giveBack(engine::World& world) {
    engine::PhysicsWorld& pw = physics_.physicsWorld();
    // GIVEN BACK (#293): a household car the player had (taken with the key), left: once it has stopped its
    // Jolt car goes, then the household has it again where it stands (CitySim::playerLeftCar, the one way back: in a kerb
    // space beside it, or where it stands, on the road or not). A car that drove round for ever the player took stays
    // the player's Jolt car (it has no household to go back to; handing it back to the hand-over is not built).
    world.each<CityCarBody, CityCarLink, engine::Vehicle>([&](Entity e, CityCarBody&, CityCarLink& link, engine::Vehicle&) {
        if (link.away && link.household >= 0 && std::find(taken_.begin(), taken_.end(), e) == taken_.end())
        {
            taken_.push_back(e);
            ++counts_.taken;
        }
    });
    for (std::size_t i = 0; i < taken_.size();) {
        const Entity e = taken_[i];
        const engine::Vehicle* v = world.alive(e) ? world.get<engine::Vehicle>(e) : nullptr;
        const CityCarBody* body = world.alive(e) ? world.get<CityCarBody>(e) : nullptr;
        if (!body) {
            taken_.erase(taken_.begin() + static_cast<std::ptrdiff_t>(i));
            continue;
        }
        if (v) {
            if (!v->driver.valid() && v->vehicleId != engine::PhysicsWorld::INVALID_VEHICLE &&
                pw.vehicleVelocity(v->vehicleId).length() < kGiveBackBelow && !world.has<engine::VehicleRetire>(e))
                world.add<engine::VehicleRetire>(e, engine::VehicleRetire{true});
            ++i;
            continue;
        }
        if (city_.simMutable().playerLeftCar(world, e)) ++counts_.givenBack;
        taken_.erase(taken_.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

// (a honk: the horn's loop-clean period repeated, faded in and out so it neither clicks on nor off)
constexpr int kHonkPeriods = 3;
constexpr Real kHonkAttack = 0.03, kHonkRelease = 0.09;   // s
constexpr Real kHonkHeard = 80.0;                          // m: how far it carries

void CityNearSystem::soundHorns(engine::FrameContext& ctx, const driving::Driving& d) {
    for (const driving::CarId id : d.hornsLastTick()) {
        ctx.world.each<CityCarOnLane, engine::Transform>([&](Entity, CityCarOnLane& n, engine::Transform& t) {
            if (n.car != id) return;
            ++counts_.hornsPlayed;
            LOG_INFO << "[near] horn: car " << id.index << " at " << t.position.x << " " << t.position.z;
            if (!ctx.audio.ready()) return;
            if (!hornClip_.valid()) {
                const std::vector<float> period = engine::sfx::horn(ctx.audio.sampleRate(), id.index + 1);
                std::vector<float> pcm;
                for (int k = 0; k < kHonkPeriods; ++k) pcm.insert(pcm.end(), period.begin(), period.end());
                const float rate = static_cast<float>(ctx.audio.sampleRate());
                const std::size_t in = static_cast<std::size_t>(kHonkAttack * rate), out = static_cast<std::size_t>(kHonkRelease * rate);
                for (std::size_t s = 0; s < pcm.size(); ++s) {
                    const float a = s < in ? static_cast<float>(s) / static_cast<float>(in) : 1.0f;
                    const float r = s + out > pcm.size() ? static_cast<float>(pcm.size() - s) / static_cast<float>(out) : 1.0f;
                    pcm[s] *= std::min(a, r);
                }
                hornClip_ = ctx.audio.createClip(pcm.data(), pcm.size(), 1, ctx.audio.sampleRate());
            }
            if (hornClip_.valid()) ctx.audio.playAt(hornClip_, t.position, kHonkHeard, engine::AudioPlayParams{});
        });
    }
}

}  // namespace citysim
