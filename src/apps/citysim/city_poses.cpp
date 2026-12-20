#include "city_poses.h"

#include "city_sim.h"
#include "city_brain.h"   // CityBrain::takeTouchedCars (ADR-0569)
#include "../../sim_phase.h"

#include <algorithm>
#include <cmath>

namespace citysim {

using engine::Entity;
using engine::Quat;
using engine::Vec2;
using engine::World;

// ---- The ground ------------------------------------------------------------------------------------------------------

Real CityGround::groundAt(Real x, Real z) const {
    // ON a road: the deck the mesher drew (RoadDeck). The terrain under a road
    // is carved 0.22 m below the profile on purpose; sampling it put every
    // car's wheels inside the asphalt (device: "below the road").
    for (const engine::RoadDeckField& f : decks) {
        double y;
        if (f.heightAt(x, z, sidewalk + 1.0, &y)) return static_cast<Real>(y);
    }
    return (terrain ? terrain(x, z) : 0.0) + roadLift;
}

Real CityGround::deckSurfaceNear(Real x, Real z, Real refY) const {
    // 3 m: past the lerp's worst error on a curved ramp (1.5 m measured) and well under a grade
    // separation (kLayerClearance 5.8 m)
    constexpr double kWindow = 3.0;
    for (const engine::RoadDeckField& f : decks) {
        double y;
        if (f.heightNear(x, z, 0.5, refY, kWindow, &y)) return static_cast<Real>(y);
    }
    return refY;
}

// ---- The models ------------------------------------------------------------------------------------------------------

int CityCarModels::variantOf(int slot, VehicleType type) const {
    const int n = count();
    int v = slot;
    if (v >= n) v %= n;
    // (a body of a class with a model of its own: a line's bus, as the driving runs it; a fire engine or a cab, should a
    // car of that class be dealt -- nothing stations either since the stationed vehicles went, ADR-0461)
    if (type == VehicleType::Bus && bus >= 0 && bus < n) v = bus;
    if (type == VehicleType::FireEngine && fire >= 0 && fire < n) v = fire;
    if (type == VehicleType::Taxi && taxi >= 0 && taxi < n) v = taxi;
    return v;
}

// ---- The fit ---------------------------------------------------------------------------------------------------------

Vec3 CityPoses::smoothUp(Vec3& su, Vec3 up, Real dt) {
    const Real k = 1.0 - std::exp(-dt / 0.7);
    if (su.lengthSquared() < 1e-6)
        su = up;
    else
        su = normalize(su + (up - su) * k);
    return su;
}

// FOUR WHEELS ON THE ROAD (#35 follow-up, Glenn: "we'd have to make sure the 4 wheels are on the ground"): the drawn
// surface under each tyre's contact patch, a plane fitted through them for pitch and roll, then the height that puts
// the LOWEST tyre on the surface -- none sinks; on a crest or a twist one floats by the plane's residual, as a real
// car's would. The memory keeps the tilt low-pass and the last pose: A CAR THAT HAS NOT MOVED (at a light, in a queue,
// at the kerb) sits exactly where it sat, not four surface samples and a fit again every step.
bool CityPoses::bodyOnWheels(int slot, bool lineWheels, Real x, Real z, Vec2 heading, FitMemory* memory, Real dt,
                             const std::function<Real(Real, Real, Real)>& surface, Mat4& out) const {
    const std::size_t fewestWheels = lineWheels ? 2 : 3;
    const std::vector<std::vector<CarWheel>>& all = models.wheels;
    const std::vector<CarWheel>* wheels =
        slot >= 0 && slot < static_cast<int>(all.size()) && all[static_cast<std::size_t>(slot)].size() >= fewestWheels
            ? &all[static_cast<std::size_t>(slot)] : nullptr;
    const Real fl = heading.length();
    FitMemory::Pose* pc = memory ? &memory->pose : nullptr;
    if (pc && pc->valid && pc->x == x && pc->z == z && pc->hx == heading.x && pc->hz == heading.y && pc->slot == slot) {
        out = pc->m;
        return true;
    }
    if (!wheels || !(fl > 1e-6)) return false;
    const Vec2 f = heading * (1.0 / fl);
    const Vec2 r(f.y, -f.x);                  // +X, the car's right
    // least squares y = c + gx * lx + gz * lz over the contacts (lx right, lz forward)
    struct C { Real lx, lz, h; Vec3 local; };
    C cs[8];
    int n = 0;
    for (const CarWheel& w : *wheels) {
        if (n == 8) break;
        const Vec3 local(w.pos.x, w.pos.y - w.radius, w.pos.z);
        const Real wx = x + r.x * local.x + f.x * local.z, wz = z + r.y * local.x + f.y * local.z;
        cs[n++] = {local.x, local.z, surface(wx, wz, local.z), local};
    }
    Real sx = 0, sz = 0, sh = 0;
    for (int i = 0; i < n; ++i) { sx += cs[i].lx; sz += cs[i].lz; sh += cs[i].h; }
    sx /= n; sz /= n; sh /= n;
    Real xx = 0, zz = 0, xz = 0, xh = 0, zh = 0;
    for (int i = 0; i < n; ++i) {
        const Real dx = cs[i].lx - sx, dz = cs[i].lz - sz, dh = cs[i].h - sh;
        xx += dx * dx; zz += dz * dz; xz += dx * dz; xh += dx * dh; zh += dz * dh;
    }
    const Real det = xx * zz - xz * xz;
    Real gx = 0, gz = 0;   // roll and pitch slopes
    if (std::fabs(det) > 1e-9) { gx = (xh * zz - zh * xz) / det; gz = (zh * xx - xh * xz) / det; }
    else if (lineWheels && zz > 1e-9) gz = zh / zz;   // wheels in one line (a two-wheeler): pitch only
    Vec3 fw = normalize(Vec3(f.x, gz, f.y));
    Vec3 rt = normalize(Vec3(r.x, gx, r.y));
    Vec3 up = normalize(cross(fw, rt));
    if (up.y < 0) up = up * -1;
    if (memory) up = smoothUp(memory->smoothUp, up, dt);
    fw = normalize(Vec3(f.x, 0, f.y) - up * dot(Vec3(f.x, 0, f.y), up));
    rt = normalize(cross(up, fw));
    // the height at which the lowest tyre just touches
    Real cy = -1e30;
    for (int i = 0; i < n; ++i) {
        const Real dy = rt.y * cs[i].local.x + up.y * cs[i].local.y + fw.y * cs[i].local.z;
        cy = std::max(cy, cs[i].h - dy);
    }
    Mat4 m;   // columns: X = right, Y = up, Z = forward
    m.m[0][0] = rt.x; m.m[1][0] = rt.y; m.m[2][0] = rt.z;
    m.m[0][1] = up.x; m.m[1][1] = up.y; m.m[2][1] = up.z;
    m.m[0][2] = fw.x; m.m[1][2] = fw.y; m.m[2][2] = fw.z;
    m.m[0][3] = x; m.m[1][3] = cy; m.m[2][3] = z;
    if (pc) *pc = FitMemory::Pose{x, z, heading.x, heading.y, slot, true, m};
    out = m;
    return true;
}

Mat4 CityPoses::parkedCarPose(int variant, Vec2 pos, Vec2 heading, Real parkedY,
                              const std::vector<Vec3>& halfExtents) const {
    const Real y = (parkedY > -1e29 ? parkedY : ground.groundAt(pos.x, pos.y)) +
                   (variant >= 0 && variant < static_cast<int>(halfExtents.size()) ? halfExtents[static_cast<std::size_t>(variant)].y : 0.65);
    const Real yaw = std::atan2(heading.x, heading.y);
    return Mat4::trs(Vec3(pos.x, y, pos.y), Quat::fromAxisAngle(Vec3(0, 1, 0), yaw), Vec3(1, 1, 1));
}

std::vector<Vec3> CityPoses::halfExtents(const CitySim& sim) const {
    std::vector<Vec3> out;
    out.reserve(static_cast<std::size_t>(models.groups));
    for (int v = 0; v < models.groups; ++v) {
        // The ADOPTED fleet, not the built-in table: these half-extents size the
        // kinematic collider proxies and the parked-car placement, so they have
        // to be the dimensions the drawn car was actually built at.
        const VehicleBody& b = sim.fleetBody(v);
        out.push_back(Vec3(b.width * 0.5, b.height * 0.5, b.length * 0.5));
    }
    return out;
}

// ---- The car entities ------------------------------------------------------------------------------------------------

Mat4 CityPoses::carEntityPose(const CitySim& sim, const CityCarOnLane* lane, const engine::Transform& t,
                              const engine::Transform& prev, int variant, const std::vector<Vec3>& he, FitMemory* memory,
                              Real dt, Real* roadRef, bool onDeck) const {
    const Real period = sim.tickPeriod();
    const Real tickT = period > 0.0 ? std::clamp(sim.secondsSinceTick() / period, Real(0), Real(1)) : Real(1);
    Vec2 pos = carPosition(t), heading = carHeading(t);
    const Vec2 from = carPosition(prev), d = pos - from;
    if (d.lengthSquared() < 8.0 * 8.0) {   // (a placement snaps, never slides)
        const Real yawFrom = std::atan2(carHeading(prev).x, carHeading(prev).y);
        Real dy = std::atan2(heading.x, heading.y) - yawFrom;
        while (dy > engine::PI) dy -= 2 * engine::PI;
        while (dy < -engine::PI) dy += 2 * engine::PI;
        pos = from + d * tickT;
        heading = Vec2(std::sin(yawFrom + dy * tickT), std::cos(yawFrom + dy * tickT));
    }
    const Real ref = lane ? lane->roadYFrom + (lane->roadY - lane->roadYFrom) * tickT : Real(0);
    if (roadRef) *roadRef = ref;
    Mat4 m;
    if (!lane && onDeck)   // (on a garage's deck or ramp: its own height, blended across the tick as its place is)
        m = parkedCarPose(variant, pos, heading, prev.position.y + (t.position.y - prev.position.y) * tickT, he);
    else if (!lane || !bodyOnWheels(variant, true, pos.x, pos.y, heading, memory, dt,
                                    [&](Real px, Real pz, Real) { return ground.deckSurfaceNear(px, pz, ref); }, m))
        m = parkedCarPose(variant, pos, heading, -1e30, he);
    return m;
}

namespace {
// (a car's component in its pool, or none: the pool may not exist yet)
template <class T>
T* inPool(engine::SparseSet<T>* pool, Entity e) { return pool ? pool->get(e.index) : nullptr; }
template <class T>
bool hasIn(const engine::SparseSet<T>* pool, Entity e) { return pool && pool->containsIndex(e.index); }
}  // namespace

namespace {
// (a pool's members as they were: the same entities in the same order, or not)
template <class T>
bool sameMembers(const engine::SparseSet<T>* pool, std::vector<uint32_t>& was) {
    static const std::vector<uint32_t> none;
    const std::vector<uint32_t>& now = pool ? pool->entityIndices() : none;
    if (now == was) return true;
    was = now;
    return false;
}
}  // namespace

void CityPoses::stepCarPoses(World& world, const CitySim& sim, Real dt) {
    lastDt_ = dt;
    ++steps_;
    const std::vector<Vec3> he = halfExtents(sim);
    const CarPools pools(world);
    // WHICH CARS ARE LOOKED AT (ADR-0569): a car standing where it was posed keeps its pose, and nothing about it can
    // change but by one of these, so only these are looked at:
    // - a car on a lane (the driving moves it) or a Jolt car (physics does);
    // - a car whose pose was put on or taken off at its last look, until a look keeps it as it stands (it settles: a car
    //   put down mid-tick is posed from between its places, then from its place once the tick has begun);
    // - a car the brain changed (CityBrain::takeTouchedCars: put somewhere, a driver in or out, away or back);
    // - any car made, gone, or given or losing its keeping or its roaming (the pools' members): then every car.
    std::vector<Entity> touched;
    bool listed = true;
    if (CityBrain* brain = sim.brain()) listed = brain->takeTouchedCars(touched);
    const bool sameCars = sameMembers(pools.body, bodyMembers_);
    const bool sameKept = sameMembers(pools.kept, keptMembers_);
    const bool sameRoams = sameMembers(pools.roams, roamsMembers_);
    const bool every = !listed || !sameCars || !sameKept || !sameRoams || steps_ == 1;
    poseCars_.clear();
    if (every) {
        world.each<CityCarBody>([&](Entity e, CityCarBody&) { poseCars_.push_back(e); });
    } else {
        // (each car once, by its index: the same cars in the same order whichever way each was named)
        const auto name = [&](Entity e) {
            if (!world.alive(e) || !hasIn(pools.body, e)) return;
            if (e.index >= namedAt_.size()) namedAt_.resize(e.index + 1, 0);
            if (namedAt_[e.index] == steps_) return;
            namedAt_[e.index] = steps_;
            poseCars_.push_back(e);
        };
        world.each<CityCarOnLane, CityCarBody>([&](Entity e, CityCarOnLane&, CityCarBody&) { name(e); });
        world.each<engine::Vehicle, CityCarBody>([&](Entity e, engine::Vehicle&, CityCarBody&) { name(e); });
        world.each<CityCarOnClock, CityCarBody>([&](Entity e, CityCarOnClock&, CityCarBody&) { name(e); });   // (the clock moves it)
        for (const Entity e : awake_) name(e);
        for (const Entity e : touched) name(e);
        std::sort(poseCars_.begin(), poseCars_.end(), [](Entity a, Entity b) { return a.index < b.index; });
    }
    // EACH CAR'S FIT MEMORY, made before the phase: in the decide a car's memory is its own slot, but growing the map is
    // no decide's to do (one made for a car then given no pose goes below, with the others not posed this step). Two
    // entities with one number (never seen) would share one: the second is posed after the phase, on this thread.
    const std::size_t n = poseCars_.size();
    poseMemories_.assign(n, nullptr);
    poseCalls_.assign(n, CarPoseCall{});
    constexpr uint64_t kClaimed = uint64_t(1) << 62;   // (a memory handed to a car this step, before its decide)
    std::vector<std::size_t> shared;
    uint32_t most = 0;
    for (const Entity e : poseCars_) most = std::max(most, pools.body->get(e.index)->id);
    if (n > 0) memoryOf(most);   // (the list grown once, before any memory is handed out)
    for (std::size_t i = 0; i < n; ++i) {
        const CityCarBody* body = pools.body->get(poseCars_[i].index);
        FitMemory& m = carMemory_[body->id];
        if (m.step == steps_ + kClaimed) { shared.push_back(i); continue; }
        m.step = steps_ + kClaimed;
        m.live = true;
        poseMemories_[i] = &m;
    }
    engine::sim_phase::decide(static_cast<int>(n), [&](int i) {
        const std::size_t k = static_cast<std::size_t>(i);
        if (poseMemories_[k]) poseCalls_[k] = decideCarPose(pools, poseCars_[k], sim, he, dt, poseMemories_[k]);
    });
    for (const std::size_t i : shared)
        poseCalls_[i] = decideCarPose(pools, poseCars_[i], sim, he, dt, &carMemory_[pools.body->get(poseCars_[i].index)->id]);
    // ...carried out, in the list's order; a car whose pose changed is looked at again next step
    awake_.clear();
    for (std::size_t i = 0; i < n; ++i) {
        if (applyCarPose(world, poseCars_[i], poseCalls_[i])) awake_.push_back(poseCars_[i]);
        looked_.push_back(poseCars_[i]);
    }
    lookedAll_ = lookedAll_ || every;
    ++(every ? lookCounts_.every : lookCounts_.named);
    lookCounts_.cars += n;
    // (the memories of cars not posed: a car taken off loses its memory. When every car was looked at, any memory not
    // handed out this step is a car gone)
    if (every) {
        for (FitMemory& m : carMemory_)
            if (m.live && m.step != steps_) m = FitMemory{};
    } else {
        for (std::size_t i = 0; i < n; ++i)
            if (poseCalls_[i].what == CarPoseCall::Do::TakeOff) carMemory_[pools.body->get(poseCars_[i].index)->id] = FitMemory{};
    }
    // THE CHECK (a test's, setCheckSleepers): every car not looked at, decided on a copy of its memory -- it must keep
    // its pose as it stands (a car that would have been posed again, or had its pose taken off, was missed)
    if (checkSleepers_ && !every) {
        world.each<CityCarBody>([&](Entity e, CityCarBody& body) {
            if (e.index < namedAt_.size() && namedAt_[e.index] == steps_) return;
            FitMemory copy = body.id < carMemory_.size() ? carMemory_[body.id] : FitMemory{};
            const CarPoseCall call = decideCarPose(pools, e, sim, he, dt, &copy);
            const bool changes = call.what == CarPoseCall::Do::Put || (call.what == CarPoseCall::Do::TakeOff && hasIn(pools.pose, e));
            if (changes) ++sleepersMissed_;
        });
    }
}

bool CityPoses::takeLookedCars(std::vector<Entity>& out) {
    out.swap(looked_);
    looked_.clear();
    const bool all = lookedAll_;
    lookedAll_ = false;
    return !all;
}

void CityPoses::poseCarNow(World& world, Entity car, const CitySim& sim) {
    if (!world.alive(car)) return;
    const CityCarBody* body = world.get<CityCarBody>(car);
    if (applyCarPose(world, car, decideCarPose(CarPools(world), car, sim, halfExtents(sim), lastDt_, body ? &memoryOf(body->id) : nullptr))) {
        awake_.push_back(car);   // (looked at again at the next step, and its new pose baked)
        looked_.push_back(car);
    }
}

CityPoses::CarPools::CarPools(World& world)
    : body(world.componentPool<CityCarBody>()), link(world.componentPool<CityCarLink>()),
      transform(world.componentPool<engine::Transform>()), prev(world.componentPool<engine::PrevTransform>()),
      vehicle(world.componentPool<engine::Vehicle>()), kept(world.componentPool<CityCarKept>()),
      roams(world.componentPool<CityCarRoams>()), lane(world.componentPool<CityCarOnLane>()),
      pose(world.componentPool<CityCarPose>()), clock(world.componentPool<CityCarOnClock>()),
      deck(world.componentPool<CityCarOnDeck>()) {}


bool CityPoses::applyCarPose(World& world, Entity e, const CarPoseCall& call) {
    if (call.what == CarPoseCall::Do::TakeOff) {
        const bool had = world.has<CityCarPose>(e);
        world.remove<CityCarPose>(e);
        return had;
    }
    if (call.what == CarPoseCall::Do::Put) {
        const CityCarPose* was = world.get<CityCarPose>(e);
        CityCarPose pose = call.pose;
        pose.version = was ? was->version + 1 : 1;
        world.add<CityCarPose>(e, pose);
        return true;
    }
    return false;
}

namespace {
bool samePlace(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
}  // namespace

CityPoses::CarPoseCall CityPoses::decideCarPose(const CarPools& pools, Entity e, const CitySim& sim, const std::vector<Vec3>& he,
                                                Real dt, FitMemory* mem) const {
    CarPoseCall call;
    // (the cars come from the world's own list of them: alive, so asked by index)
    const CityCarBody* body = inPool(pools.body, e);
    const CityCarLink* link = inPool(pools.link, e);
    const engine::Transform* t = inPool(pools.transform, e);
    const engine::PrevTransform* prev = inPool(pools.prev, e);
    const bool vehicle = hasIn(pools.vehicle, e);
    // (nowhere is not drawn -- but a bus on the clock is, where the clock has it: ADR-0574)
    const bool nowhere = carNowhere(inPool(pools.kept, e), hasIn(pools.roams, e), hasIn(pools.lane, e), vehicle) && !hasIn(pools.clock, e);
    if (!mem || !body || !link || !t || !prev || link->away || vehicle || nowhere) {
        call.what = CarPoseCall::Do::TakeOff;   // (its memory, not posed this step, goes with the others not posed)
        return call;
    }
    FitMemory& memory = *mem;
    memory.step = steps_;
    memory.live = true;
    const CityCarOnLane* lane = inPool(pools.lane, e);
    const int variant = models.variantOf(body->slot, body->type);
    // A CAR STANDING OFF THE ROAD keeps its pose while it stands where it was posed (ADR-0519: the island's 6,700 parked
    // household cars, each asked of the road deck every step, were 12 ms of a 22 ms step). It is not asked of the ground
    // again: the ground (CityGround's decks and terrain) is set when the city is built and never after, and a new city
    // drops every fit memory (reset), so the answer could only be the same. (Asked once a second, the island's 16,000
    // cars were 270 ground look-ups every step, ADR-0569.)
    FitMemory::Parked& parked = memory.parked;
    const engine::Transform& now = *t;
    const bool standing = !lane && samePlace(now.position, prev->value.position) && now.orientation.x == prev->value.orientation.x &&
                          now.orientation.y == prev->value.orientation.y && now.orientation.z == prev->value.orientation.z &&
                          now.orientation.w == prev->value.orientation.w;
    if (standing && parked.valid && parked.variant == variant && samePlace(parked.at, now.position) && parked.qx == now.orientation.x &&
        parked.qy == now.orientation.y && parked.qz == now.orientation.z && parked.qw == now.orientation.w &&
        hasIn(pools.pose, e))
        return call;   // (Keep)
    call.what = CarPoseCall::Do::Put;
    call.pose.body = carEntityPose(sim, lane, now, prev->value, variant, he, &memory, dt, &call.pose.road, hasIn(pools.deck, e));
    parked.valid = standing;
    parked.at = now.position;
    parked.qx = now.orientation.x;
    parked.qy = now.orientation.y;
    parked.qz = now.orientation.z;
    parked.qw = now.orientation.w;
    parked.variant = variant;
    parked.step = steps_;
    return call;
}

// ---- The walkers -----------------------------------------------------------------------------------------------------

Real CityPoses::rideDeck(Ride r) {
    return r == Ride::Skateboard ? Real(0.12) : r == Ride::Scooter ? Real(0.09) : Real(0);
}

Mat4 CityPoses::walkerPose(const CitySim& sim, const Agent& a, Real height) const {
    Real x = a.pos.x, z = a.pos.y;          // Vec2 maps to world XZ (.y = world z)
    Vec2 heading = a.heading;
    // BETWEEN SIM TICKS (localHz below the fixed rate): one tick behind, from where they were as this tick began to
    // where they are now (a placement snaps, never slides)
    const Real period = sim.tickPeriod();
    if (period > 0.0 && !a.released) {
        const Vec2 d = a.pos - a.tickFromPos;
        if (d.x * d.x + d.y * d.y < 8.0 * 8.0) {
            const Real t = std::clamp(sim.secondsSinceTick() / period, Real(0), Real(1));
            x = a.tickFromPos.x + d.x * t;
            z = a.tickFromPos.y + d.y * t;
            Real dy = std::atan2(a.heading.x, a.heading.y) - std::atan2(a.tickFromHeading.x, a.tickFromHeading.y);
            while (dy > engine::PI) dy -= 2 * engine::PI;
            while (dy < -engine::PI) dy += 2 * engine::PI;
            const Real yw = std::atan2(a.tickFromHeading.x, a.tickFromHeading.y) + dy * t;
            heading = Vec2(std::sin(yw), std::cos(yw));
        }
    }
    const Real halfH = height * 0.5;
    // Absolute deck (corridor): the deck Y IS the surface
    const Real y = (a.deckY > -1e29) ? ground.deckSurfaceNear(x, z, a.deckY) + halfH
                                     : ground.groundAt(x, z) + a.elevation + halfH;
    const Quat rot = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(heading.x, heading.y));
    return Mat4::trs(Vec3(x, y, z), rot, Vec3(1, 1, 1));
}

namespace {
// (a walker standing still is asked of the ground again after this many fixed steps: a second at 60 Hz, ADR-0532)
constexpr uint64_t kStillReposeSteps = 60;
bool samePoint(Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }
}  // namespace

Mat4 CityPoses::walkerStandingPose(const CitySim& sim, int ai, Real height, Real* feet) const {
    const Agent& a = sim.agents()[static_cast<std::size_t>(ai)];
    const std::size_t i = static_cast<std::size_t>(ai);
    const Ride ride = sim.rideOf(ai);
    const Real s = sim.bodyScale(ai);
    // STANDING STILL (ADR-0532): where they were as the tick began is where they are, facing the same way, so the blend
    // across the tick puts them at the same place whatever the time in it; and nothing else their pose is made from
    // has changed since it was made. Then it is the pose they had.
    const bool blended = sim.tickPeriod() > 0.0 && !a.released;
    const bool still = samePoint(a.pos, a.tickFromPos) && samePoint(a.heading, a.tickFromHeading);
    if (still && i < standingWalkers_.size()) {
        const StillWalker& w = standingWalkers_[i];
        if (w.valid && samePoint(w.pos, a.pos) && samePoint(w.heading, a.heading) && w.deckY == a.deckY &&
            w.elevation == a.elevation && w.height == height && w.scale == s && w.ride == static_cast<uint8_t>(ride) &&
            w.blended == blended && (steps_ + i) % kStillReposeSteps != 0) {
            if (feet) *feet = w.feet;
            return w.pose;
        }
    }
    Mat4 pose = walkerPose(sim, a, height);
    const Real feetY = pose.m[1][3] - height * 0.5;
    if (feet) *feet = feetY;
    pose.m[1][3] += rideDeck(ride);
    if (s != 1.0) {
        pose.m[1][3] -= height * 0.5 * (1.0 - s);   // (walkerPose stands the body half its height up)
        pose = pose * Mat4::scale(s, s, s);
    }
    if (still) {
        if (standingWalkers_.size() <= i) standingWalkers_.resize(sim.agents().size());
        StillWalker& w = standingWalkers_[i];
        w.pos = a.pos;
        w.heading = a.heading;
        w.deckY = a.deckY;
        w.elevation = a.elevation;
        w.height = height;
        w.scale = s;
        w.ride = static_cast<uint8_t>(ride);
        w.blended = blended;
        w.step = steps_;
        w.pose = pose;
        w.feet = feetY;
        w.valid = true;
    } else if (i < standingWalkers_.size()) {
        standingWalkers_[i].valid = false;
    }
    return pose;
}

void CityPoses::walkerBoxPoses(const CitySim& sim, Real height, std::vector<std::pair<int, Mat4>>& out) const {
    out.clear();
    const std::vector<Agent>& agents = sim.agents();
    for (const int ai : sim.streetAgents()) {
        const Agent& a = agents[static_cast<std::size_t>(ai)];
        if (!sim.pedVisible(ai)) continue;
        CitySim::RestPose rp;
        if (sim.restPose(ai, rp)) continue;   // (sitting or lying: drawn in their own groups, and given no box)
        out.push_back({ai, walkerStandingPose(sim, ai, height, nullptr)});
    }
}

}  // namespace citysim
