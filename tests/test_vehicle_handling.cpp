// VEHICLE HANDLING (Glenn, 2026-09-14: "the car fishtails and rolls easily").
// Three headless manoeuvres on the PLAYER'S sedan — the numbers the Lua spec
// (vehicles.lua from_class "sedan") hands PhysicsWorld::addVehicle, copied
// here because physics_tests has no Lua — measured, then gated:
//
//   step steer   at 90 km/h, keyboard full lock for 0.6 s then release: the
//                car must settle back to straight (no spin), body roll small.
//   tank slapper at 70 km/h, alternating full lock every 0.7 s: the sideslip
//                must stay bounded (no growing oscillation, no spin).
//   kerb trip    sliding sideways at 8 m/s into a 0.15 m kerb: stays upright.
#include "test_framework.h"

#include "../src/engine/physics/physics_world.h"
#include "../src/engine/vehicle_steering.h"
#include "../src/engine/procgen/city/polygon.h"   // Vec2
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace engine;

namespace {

// vehicles.lua, class sedan: 4.60 x 1.82 x 1.45 m, wheel 0.62 m, track 1.56,
// wheelbase 4.35 wd, overhangs 1.45 / 1.61 wd, mass = volume * 120,
// com = -(0.23 + 0.22 * 1.45/1.45), torque = mass * 0.46, coupe steer 32 deg,
// AWD with the rears on the handbrake; the host lifts each wheel by the
// spring's settle and uses the street travel.
struct Rig {
    Real min = PhysicsWorld::kStreetSuspensionMin, max = PhysicsWorld::kStreetSuspensionMax;
    Real freq = PhysicsWorld::kStreetSuspensionFrequency, damp = PhysicsWorld::kStreetSuspensionDamping;
    Real drop = PhysicsWorld::kStreetSuspensionRestDrop;
    Real cone = 65.0, arb = 0.0;
};

PhysicsWorld::VehicleConfig playerSedan(const Rig& rig = Rig{}) {
    PhysicsWorld::VehicleConfig c;
    c.maxPitchRollDegrees = rig.cone;
    c.antiRollStiffness = rig.arb;
    const Real L = 4.60, W = 1.82, H = 1.45, wd = 0.62;
    c.chassisHalfExtent = Vec3(W * 0.5, H * 0.5, L * 0.5);
    c.mass = std::floor(L * W * H * 120.0);
    c.comOffsetY = -0.45;
    c.engineTorque = std::floor(c.mass * 0.46);
    c.maxSteerDegrees = 32.0;
    c.brakeTorque = std::floor(c.mass * 1.15);
    c.handBrakeTorque = std::floor(c.mass * 2.9);
    const Real r = wd * 0.5, halfTrack = 0.78;
    const Real axleY = -H * 0.5 + r + rig.drop;
    const Real frontZ = L * 0.5 - 1.45 * wd, rearZ = -(L * 0.5 - 1.61 * wd);
    auto wheel = [&](Real x, Real z, bool steered, bool hand) {
        PhysicsWorld::VehicleWheel w;
        w.position = Vec3(x, axleY, z);
        w.radius = r;
        w.width = std::max(0.18, 1.56 * 0.13);
        w.suspensionMin = rig.min;
        w.suspensionMax = rig.max;
        w.suspensionFrequency = rig.freq;
        w.suspensionDamping = rig.damp;
        w.steered = steered;
        w.driven = true;
        w.handBrake = hand;
        return w;
    };
    c.wheels = { wheel(halfTrack, frontZ, true, false), wheel(-halfTrack, frontZ, true, false),
                 wheel(halfTrack, rearZ, false, true), wheel(-halfTrack, rearZ, false, true) };
    return c;
}

struct Probe {
    Real maxSlipDeg = 0;    // body sideslip: velocity vs forward, in the plane
    Real maxRollDeg = 0;    // lean of the right axis out of the plane
    Real minUp = 1.0;
    Real endSlipDeg = 0;
    Real endYawRate = 0;    // deg/s over the last 0.5 s
    Real endSpeed = 0;
};

Vec2 forward2(const Quat& q) {
    const Vec3 f = q.rotate(Vec3(0, 0, 1));
    const Real l = std::sqrt(f.x * f.x + f.z * f.z);
    return l > 1e-6 ? Vec2(f.x / l, f.z / l) : Vec2(0, 1);
}

Real headingDeg(const Quat& q) {
    const Vec2 f = forward2(q);
    return std::atan2(f.x, f.y) * 180.0 / PI;
}

// One sample of the probe from the car's state.
void sample(Probe& p, PhysicsWorld& w, PhysicsWorld::VehicleId car) {
    const Quat q = w.vehicleOrientation(car);
    const Vec3 v = w.vehicleVelocity(car);
    const Vec2 f = forward2(q);
    const Real speed = std::sqrt(v.x * v.x + v.z * v.z);
    if (speed > 2.0) {
        const Real along = v.x * f.x + v.z * f.y;
        const Real across = v.x * f.y - v.z * f.x;
        const Real slip = std::fabs(std::atan2(across, along)) * 180.0 / PI;
        p.maxSlipDeg = std::max(p.maxSlipDeg, slip);
        p.endSlipDeg = slip;
    }
    const Vec3 right = q.rotate(Vec3(1, 0, 0));
    const Real roll = std::fabs(std::asin(std::clamp(right.y, Real(-1), Real(1)))) * 180.0 / PI;
    p.maxRollDeg = std::max(p.maxRollDeg, roll);
    p.minUp = std::min(p.minUp, q.rotate(Vec3(0, 1, 0)).y);
    p.endSpeed = speed;
}

PhysicsWorld::VehicleId launch(PhysicsWorld& world, const PhysicsWorld::VehicleConfig& cfg,
                               Real speed) {
    world.addBox(Vec3(3000, 1, 3000), Vec3(0, -1, 0), Quat::identity(), BodyMotion::Static,
                 0.0, 0.85);   // the city's road friction (level_loader mesh colliders)
    world.optimizeBroadPhase();
    const PhysicsWorld::VehicleId car =
        world.addVehicle(cfg, Vec3(0, 0.9, 0), Quat::identity());
    for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);   // settle on the springs
    // Under its own power (a set velocity leaves the wheels, clutch and
    // gearbox behind — the engine then drags the driven wheels for seconds).
    for (int i = 0; i < 60 * 40; ++i) {
        const Real s = world.vehicleVelocity(car).length();
        if (s >= speed) break;
        world.setVehicleInput(car, 1.0, 0, 0);
        world.update(1.0 / 60.0);
    }
    return car;
}

// Drive `seconds` with steer from `steerAt(t)` (raw keyboard value), the
// throttle held at `throttle`; optionally shaped through SteerShaper.
Probe drive(PhysicsWorld& world, PhysicsWorld::VehicleId car, Real seconds, Real throttle,
            Real (*steerAt)(Real), bool shaped, const char* tag) {
    Probe p;
    SteerShaper shaper;
    Real headingPrev = headingDeg(world.vehicleOrientation(car));
    const int steps = static_cast<int>(seconds * 60.0);
    for (int i = 0; i < steps; ++i) {
        const Real t = i / 60.0;
        Real steer = steerAt(t);
        if (shaped) {
            const Vec3 v = world.vehicleVelocity(car);
            const Quat q = world.vehicleOrientation(car);
            const Vec2 f = forward2(q);
            const Real fwdSpeed = v.x * f.x + v.z * f.y;
            steer = shaper.step(steer, fwdSpeed, 1.0 / 60.0);
        }
        world.setVehicleInput(car, throttle, steer, 0);
        world.update(1.0 / 60.0);
        sample(p, world, car);
        if (i >= steps - 30) {
            const Real h = headingDeg(world.vehicleOrientation(car));
            Real d = h - headingPrev;
            while (d > 180) d -= 360;
            while (d < -180) d += 360;
            p.endYawRate = std::fabs(d) * 60.0;
        }
        headingPrev = headingDeg(world.vehicleOrientation(car));
    }
    std::printf("[handling] %-22s %s: maxSlip=%.1f deg endSlip=%.1f maxRoll=%.1f minUp=%.2f "
                "endYaw=%.0f deg/s endSpeed=%.1f\n",
                tag, shaped ? "shaped" : "raw   ", p.maxSlipDeg, p.endSlipDeg, p.maxRollDeg,
                p.minUp, p.endYawRate, p.endSpeed);
    return p;
}

Real stepSteer(Real t) { return t < 0.6 ? 1.0 : 0.0; }

Real slalomSteer(Real t) {
    const int k = static_cast<int>(t / 0.7);
    return t < 5.6 ? (k % 2 == 0 ? 1.0 : -1.0) : 0.0;
}

}  // namespace


// THE FISHTAIL: a dab of steering at 140 km/h and a lifted throttle. Without
// the yaw assist the sideslip grew from 3 to 22 degrees in two seconds with
// the wheel straight (the trace above, yaw_assist 0); with it the car
// straightens.
TEST_CASE(handling_lift_off_at_140kmh_does_not_spin) {
    for (int assist = 0; assist < 2; ++assist) {
        PhysicsWorld world;
        world.initialize();
        PhysicsWorld::VehicleConfig cfg = playerSedan();
        cfg.yawAssist = assist ? 3.0 : 0.0;
        const PhysicsWorld::VehicleId car = launch(world, cfg, 40.0);
        SteerShaper shaper;
        Probe p;
        const Real h0 = headingDeg(world.vehicleOrientation(car));
        for (int i = 0; i < 60 * 4; ++i) {
            const Vec3 v = world.vehicleVelocity(car);
            const Vec2 f = forward2(world.vehicleOrientation(car));
            const Real steer = shaper.step(i < 36 ? 1.0 : 0.0, v.x * f.x + v.z * f.y, 1.0 / 60.0);
            world.setVehicleInput(car, 0.0, steer, 0);
            world.update(1.0 / 60.0);
            sample(p, world, car);
        }
        Real turned = headingDeg(world.vehicleOrientation(car)) - h0;
        while (turned > 180) turned -= 360;
        while (turned < -180) turned += 360;
        std::printf("[handling] lift-off 140 km/h assist=%d: maxSlip=%.1f endSlip=%.1f turned=%.0f deg\n",
                    assist, p.maxSlipDeg, p.endSlipDeg, turned);
        if (assist) {
            CHECK(p.maxSlipDeg < 10.0);
            CHECK(p.endSlipDeg < 2.0);
            CHECK(std::fabs(turned) < 45.0);
        } else {
            CHECK(p.maxSlipDeg > 15.0);   // the bug, kept measurable
        }
        world.shutdown();
    }
}

// The assist damps only EXCESS yaw: a steady steered turn must turn as far
// with it as without.
TEST_CASE(handling_yaw_assist_lets_the_car_turn_as_steered) {
    Real turned[2] = {0, 0};
    for (int assist = 0; assist < 2; ++assist) {
        PhysicsWorld world;
        world.initialize();
        PhysicsWorld::VehicleConfig cfg = playerSedan();
        cfg.yawAssist = assist ? 3.0 : 0.0;
        const PhysicsWorld::VehicleId car = launch(world, cfg, 12.0);
        const Real h0 = headingDeg(world.vehicleOrientation(car));
        Real total = 0, prev = h0;
        for (int i = 0; i < 60 * 3; ++i) {
            world.setVehicleInput(car, 0.4, 0.5, 0);
            world.update(1.0 / 60.0);
            const Real h = headingDeg(world.vehicleOrientation(car));
            Real d = h - prev;
            while (d > 180) d -= 360;
            while (d < -180) d += 360;
            total += d;
            prev = h;
        }
        turned[assist] = total;
        std::printf("[handling] steady turn assist=%d: turned %.0f deg in 3 s\n", assist, total);
        world.shutdown();
    }
    CHECK(std::fabs(turned[1]) > 0.85 * std::fabs(turned[0]));
    CHECK(std::fabs(turned[1]) > 60.0);
}

TEST_CASE(handling_step_steer_at_90kmh_settles_straight) {
    for (int shaped = 0; shaped < 2; ++shaped) {
        PhysicsWorld world;
        world.initialize();
        const PhysicsWorld::VehicleId car = launch(world, playerSedan(), 25.0);
        const Probe p = drive(world, car, 5.0, 0.6, stepSteer, shaped == 1, "step steer 90 km/h");
        if (shaped) {
            CHECK(p.minUp > 0.95);
            CHECK(p.maxSlipDeg < 25.0);       // the rear never steps out into a spin
            CHECK(p.endSlipDeg < 3.0);        // and it comes back straight
            CHECK(p.endYawRate < 10.0);
            CHECK(p.maxRollDeg < 6.0);
        }
        world.shutdown();
    }
}

TEST_CASE(handling_tank_slapper_at_70kmh_stays_bounded) {
    for (int shaped = 0; shaped < 2; ++shaped) {
        PhysicsWorld world;
        world.initialize();
        const PhysicsWorld::VehicleId car = launch(world, playerSedan(), 19.5);
        const Probe p = drive(world, car, 8.0, 0.6, slalomSteer, shaped == 1, "tank slapper 70 km/h");
        if (shaped) {
            CHECK(p.minUp > 0.95);
            CHECK(p.maxSlipDeg < 30.0);
            CHECK(p.endSlipDeg < 4.0);
            CHECK(p.maxRollDeg < 6.0);
        }
        world.shutdown();
    }
}

TEST_CASE(handling_slanted_kerb_at_65kmh_stays_upright) {
    // The old street rig (0.05..0.15 at 1.5 Hz) rolled the car over here
    // (minUp -0.99, a 1.8 m hop); the softer rig crosses it with ~2 deg of
    // roll. The cone is the safety net for whatever the city still throws.
    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(3000, 1, 3000), Vec3(0, -1, 0), Quat::identity(), BodyMotion::Static, 0.0, 0.85);
    const Quat kerbRot = Quat::fromAxisAngle(Vec3(0, 1, 0), 25.0 * PI / 180.0);
    world.addBox(Vec3(80, 0.075, 40), kerbRot.rotate(Vec3(0, 0, 40)) + Vec3(0, 0.075, 60), kerbRot,
                 BodyMotion::Static, 0.0, 0.85);
    world.optimizeBroadPhase();
    const PhysicsWorld::VehicleId car = world.addVehicle(playerSedan(), Vec3(0, 0.9, 0), Quat::identity());
    for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
    world.setLinearVelocity(world.vehicleBody(car), Vec3(0, 0, 18.0));
    Probe p;
    Real maxY = -1e9, minY = 1e9;
    for (int i = 0; i < 60 * 6; ++i) {
        world.setVehicleInput(car, 0.3, 0, 0);
        world.update(1.0 / 60.0);
        sample(p, world, car);
        maxY = std::max(maxY, world.vehiclePosition(car).y);
        minY = std::min(minY, world.vehiclePosition(car).y);
    }
    std::printf("[handling] slanted kerb 65 km/h: maxRoll=%.1f minUp=%.2f hop=%.2f\n", p.maxRollDeg, p.minUp, maxY - minY);
    CHECK(p.minUp > 0.95);
    CHECK(p.maxRollDeg < 10.0);
    CHECK(maxY - minY < 0.45);
    world.shutdown();
}

TEST_CASE(handling_sideways_kerb_trip_stays_upright) {
    PhysicsWorld world;
    world.initialize();
    world.addBox(Vec3(3000, 1, 3000), Vec3(0, -1, 0), Quat::identity(), BodyMotion::Static,
                 0.0, 0.85);
    // A kerb face across the slide, then the pavement behind it.
    world.addBox(Vec3(40, 0.075, 40), Vec3(46, 0.075, 0), Quat::identity(), BodyMotion::Static,
                 0.0, 0.85);
    world.optimizeBroadPhase();
    const PhysicsWorld::VehicleId car =
        world.addVehicle(playerSedan(), Vec3(0, 0.9, 0), Quat::identity());
    for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
    world.setLinearVelocity(world.vehicleBody(car), Vec3(8.0, 0, 0));   // pure sideways slide
    Probe p;
    for (int i = 0; i < 60 * 4; ++i) {
        world.setVehicleInput(car, 0, 0, 0);
        world.update(1.0 / 60.0);
        sample(p, world, car);
    }
    const Vec3 pos = world.vehiclePosition(car);
    std::printf("[handling] kerb trip: x=%.1f maxRoll=%.1f minUp=%.2f\n", pos.x, p.maxRollDeg, p.minUp);
    CHECK(p.minUp > 0.85);
    world.shutdown();
}
