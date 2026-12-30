#include "city_render.h"
#include "../../engine/weather_cycle.h"   // WeatherNow: the weather the trips set out in (ADR-0610)
#include "../../engine/sky/weather_sim.h"   // the weather's field (ADR-0611)
#include "far_traveller.h"   // the far crowd, placed on the CPU
#include "tick_slide.h"   // the slide along the sim's tick (drawnAgentPos)
#include "../../sim_phase.h"   // the sim's thread cap (ADR-0560), the bake's phases (ADR-0561)
#include "../../engine/prefab_batch.h"   // a building's prefab copies: their seats take people too (ADR-0522)
#include "../../engine/lights/light_kinds.h"   // lightKindId: traffic's lamps as lights (ADR-0362)

#include "../../engine/procgen/person.h"   // buildStandingPerson (the far crowd)
#include "../../engine/interaction.h"           // Interactables: the outdoor seats (M5)
#include "../../engine/procgen/furniture_library.h"
#include "../../engine/procgen/city/shop_signs.h"
#include "../../engine/text/font.h"
#include "../../engine/systems/day_night_system.h"   // SimHourQuery: `daynight?` asks the sim's hour

#include "city_brain.h"                               // the households' cars (ADR-0444)
#include "city_car.h"                                 // ...which are entities
#include "city_driving.h"                             // busDoorsOpenness: how far a bus's doors are open (ADR-0487)
#include "brain_people.h"                             // the brain's people from the city's households (ADR-0490)
#include "../../engine/procgen/city/polyline.h"       // distToSegment

#include "../../engine/vehicle_lamps.h"               // the lamp decision core (ADR-0065)
#include "screen_project.h"                           // worldToScreen (place labels)
#include "../../engine/asset_manager.h"
#include <limits>
#include <cctype>
#include "../../engine/components.h"
#include "../../engine/mesh_builder.h"
#include "../../engine/procgen/city/roads/road_entity.h"
#include "../../engine/procgen/city/roads/lanes/road_model_cache.h"   // the level's built road model, from its cache
#include "../../engine/procgen/city/road_mesh.h"     // strokeRibbon (closed lot/block outlines)
#include "../../engine/procgen/city/street_kit.h"   // trafficSignalProto, SignalParams
#include "../../engine/procgen/noise.h"             // Noise (carved-terrain sampler)
#include "../../engine/procgen/terrain.h"            // terrainHeight, TerrainParams
#include "../../log.h"                               // LOG_WARN (place-type validation)
#include "../../renderer/event.h"                    // KeyCode (debug-widget toggle)
#ifdef RT_ENABLE_IMGUI
#include <imgui.h>                                   // Living City debug section
#endif
#include "../../hash.h"
#include "../../engine/interior_occupants.h"         // people inside a streamed interior (campus M4)
#include "../../engine/procgen/furniture_kit.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../../engine/scripting/wetness_lua.h"   // how people soak and dry (ADR-0616)
#endif
#include "../../engine/furniture_draw.h"
#include "../../engine/board_meshes.h"   // the boards the riders ride   // spawnFurnitureGroups: the beach's towels and umbrellas
#include "../../engine/procgen/city/building_records.h"
#include "../../engine/procgen/city/building_uses.h"   // a home's use picks its dwellings' rule
#ifdef RT_ENABLE_SCRIPTING
#include "scripting/agent_goals.h"      // scripted goal tables (ADR-0064)
#include "scripting/activities_lua.h"   // the activity catalog (activities.lua)
#include "scripting/roles_lua.h"         // the role catalog (roles.lua)
#include "scripting/place_kinds_lua.h"   // the place kinds and dwellings (places.lua)
#include "scripting/people_lua.h"        // ages, life stages, households (people.lua)
#include "scripting/vehicle_body.h"     // scripted fleet bodies (ADR-0065)
#include "../../engine/scripting/script_vm.h"
#include "../../engine/scripting/procgen_bindings.h"
#include "../../engine/scripting/script_modules.h"
#include "../../engine/script_assets.h"
#include "../../log.h"
#endif

#include <algorithm>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <array>
#include <sstream>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <numeric>   // std::gcd
#include <string>

namespace citysim {

using engine::Vec2;
using engine::Vec3;
using engine::Mat4;
using engine::Quat;
using engine::World;
using engine::Entity;
using engine::AssetManager;
using engine::InstanceGroup;
using engine::RoadGraph;
using engine::RoadNode;
using engine::RoadEdge;
using engine::RoadEntity;
using engine::MeshHandle;
using engine::MeshBuilder;

namespace {

Vec3 translationOf(const Mat4& t) { return Vec3(t.m[0][3], t.m[1][3], t.m[2][3]); }

// Debug vision-cone dimensions — MUST match the walkers' think-cadence kPedVision*
// constants (city_sim.cpp). The wedge draws what the walker can actually see.
// The player's number as a thing on the road (ADR-0451); a physics car the driving does not drive takes the next ones.
// (People on foot are numbered by their agent uid, far below.)
constexpr uint32_t kPlayerThing = 0xFFF00000u;
constexpr Real kPedConeRange = 4.5, kPedConeHalfAngle = 1.2;
// How far beside a signal head's green lamp its arrow lens is lit (metres, along the arm), clear of the head's side.
constexpr Real kArrowLensOffset = 0.34;
// Where no render view has staged the sun (headless), the cars' headlights follow the sim's own clock: off at and
// after dawn, on after dusk (in-world hours; clockIsDark).
constexpr Real kHeadlightDawn = 6.5;
constexpr Real kHeadlightDusk = 19.0;
// Debug tints, dimmer than the state rings so neither view shouts over them.
const Vec3 kNavTint(0.18, 0.32, 0.55);    // faint blue: the road/lane graph
const Vec3 kConeTint(0.55, 0.36, 0.10);   // dim amber: the sensing wedge

// THE STANDING CARS BY AREA (ADR-0587): a model's group holds its cars across the island, and its one sphere rejects
// none of them, so every member was tested a frame (45,000 at the tower view). The prefix is laid out area by area
// (sortByArea, when it is baked anew), and each area's run of it gets its own sphere (InstanceGroup::runs); the cars
// after it, on a lane or at a wheel, are one more run. kAreaM: an area's side -- big enough that a model has a few
// runs, not a run a car (the far form draws to 1,500 m: about 20 areas in a view).
constexpr Real kAreaM = 500.0;
int64_t areaOf(const Mat4& m) {
    const int64_t ax = static_cast<int64_t>(std::floor(m.m[0][3] / kAreaM)), az = static_cast<int64_t>(std::floor(m.m[2][3] / kAreaM));
    return (ax << 32) ^ (az & 0xffffffff);
}
// ...one model's standing cars put in area order, the three lists together; within an area they keep their order
void sortByArea(std::vector<Mat4>& xf, std::vector<uint64_t>& ids, std::vector<int>& keys) {
    std::vector<uint32_t> order(xf.size());
    for (uint32_t i = 0; i < order.size(); ++i) order[i] = i;
    // (area by area, and within an area by instance id: one order whatever the history -- a bake anew and a prefix patched
    //  one car at a time lay the same cars out the same way, so what is drawn hashes the same, ADR-0629's follow-up)
    std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
        const int64_t aa = areaOf(xf[a]), ab = areaOf(xf[b]);
        if (aa != ab) return aa < ab;
        return a < ids.size() && b < ids.size() ? ids[a] < ids[b] : a < b;
    });
    std::vector<Mat4> x2;
    std::vector<uint64_t> i2;
    std::vector<int> k2;
    x2.reserve(xf.size()); i2.reserve(ids.size()); k2.reserve(keys.size());
    for (uint32_t o : order) {
        x2.push_back(xf[o]);
        if (o < ids.size()) i2.push_back(ids[o]);
        if (o < keys.size()) k2.push_back(keys[o]);
    }
    xf.swap(x2); ids.swap(i2); keys.swap(k2);
}
void refreshBounds(InstanceGroup* g) {
    if (!g) return;
    g->runs.clear();   // (one sphere: not laid out by area)
    if (g->transforms.empty()) { g->boundsRadius = 0; return; }
    Vec3 c(0, 0, 0);
    for (const Mat4& t : g->transforms) c = c + translationOf(t);
    c = c / static_cast<Real>(g->transforms.size());
    Real r = 0;
    for (const Mat4& t : g->transforms)
        r = std::max(r, (translationOf(t) - c).length());
    g->boundsCenter = c;
    g->boundsRadius = r + 5.0;
}

// ...the sphere round members [b, e), padded as refreshBounds pads
InstanceGroup::Run runOf(const InstanceGroup& g, uint32_t b, uint32_t e) {
    InstanceGroup::Run r;
    r.begin = b;
    r.end = e;
    Vec3 c(0, 0, 0);
    for (uint32_t i = b; i < e; ++i) c = c + translationOf(g.transforms[i]);
    c = c / static_cast<Real>(std::max<uint32_t>(1, e - b));
    Real rad = 0;
    for (uint32_t i = b; i < e; ++i) rad = std::max(rad, (translationOf(g.transforms[i]) - c).length());
    r.centre = c;
    r.radius = rad + 5.0;
    return r;
}
// ...a group's runs: its prefix's areas (worked out again only when the prefix was baked anew, `prefixAnew`; else kept),
// then the rest as one
void areaRuns(InstanceGroup* g, std::size_t kept, bool prefixAnew) {
    const uint32_t n = static_cast<uint32_t>(g->transforms.size()), k = static_cast<uint32_t>(std::min<std::size_t>(kept, n));
    if (prefixAnew) {
        g->runs.clear();
        for (uint32_t b = 0; b < k;) {
            const int64_t a = areaOf(g->transforms[b]);
            uint32_t e = b + 1;
            while (e < k && areaOf(g->transforms[e]) == a) ++e;
            g->runs.push_back(runOf(*g, b, e));
            b = e;
        }
    } else {
        while (!g->runs.empty() && g->runs.back().end > k) g->runs.pop_back();   // (the rest's run, last bake's)
    }
    if (n > k) g->runs.push_back(runOf(*g, k, n));
}

// ...a static group laid out by area once, where it is filled (the parking spaces' outlines: one ground-paint group of
// 18,464 across the island, every member tested a frame)
void layOutByArea(InstanceGroup& g) {
    std::stable_sort(g.transforms.begin(), g.transforms.end(), [](const Mat4& a, const Mat4& b) { return areaOf(a) < areaOf(b); });
    areaRuns(&g, g.transforms.size(), true);
}

// THE PARKING SPACES' OUTLINES, LAID ON THE ROAD (ADR-0793): `outline` at each of `at`'s places, cut along the asphalt's
// own triangles (the ones the cars drive on) and drawn as road paint. False, and nothing made, where the level's road has
// no asphalt to lie on.
bool layOutlinesOnRoad(World& world, engine::AssetManager& assets, const engine::RenderMesh& outline, const InstanceGroup& at) {
    if (at.transforms.empty()) return false;
    engine::RenderMesh flat;
    std::unordered_set<int64_t> near;   // the 8 m squares the outlines reach into: only the road there is looked at
    auto square = [](Real x, Real z) {
        return (static_cast<int64_t>(std::floor(x / 8)) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(static_cast<int32_t>(std::floor(z / 8))));
    };
    for (const Mat4& m : at.transforms) {
        const uint32_t base = static_cast<uint32_t>(flat.vertices.size());
        for (engine::Vertex v : outline.vertices) {
            v.position = m.transformPoint(v.position);
            near.insert(square(v.position.x, v.position.z));
            flat.vertices.push_back(v);
        }
        for (const uint32_t i : outline.indices) flat.indices.push_back(base + i);
    }
    std::vector<std::array<Vec3, 3>> road;
    world.each<engine::MeshCollider>([&](Entity, engine::MeshCollider& mc) {
        if (mc.surface != engine::ColliderSurface::Asphalt) return;
        for (std::size_t t = 0; t + 2 < mc.indices.size(); t += 3) {
            const Vec3 &a = mc.vertices[mc.indices[t]], &b = mc.vertices[mc.indices[t + 1]], &c = mc.vertices[mc.indices[t + 2]];
            const int x0 = static_cast<int>(std::floor(std::min({a.x, b.x, c.x}) / 8)), x1 = static_cast<int>(std::floor(std::max({a.x, b.x, c.x}) / 8));
            const int z0 = static_cast<int>(std::floor(std::min({a.z, b.z, c.z}) / 8)), z1 = static_cast<int>(std::floor(std::max({a.z, b.z, c.z}) / 8));
            bool wanted = false;
            for (int x = x0; x <= x1 && !wanted; ++x)
                for (int z = z0; z <= z1 && !wanted; ++z) wanted = near.count(square(x * Real(8) + 1, z * Real(8) + 1)) != 0;
            if (wanted) road.push_back({a, b, c});
        }
    });
    if (road.empty()) return false;
    const engine::RenderMesh laid = MeshBuilder::drapeOnMesh(flat, road, 0.006, 1.0, 0.0005);   // (over the lanes' own paint, at 3 mm: an edge line lies under some)
    if (laid.indices.empty()) return false;
    // (in squares of 64 m, so the ground paint's short drawing distance still leaves the far ones out)
    for (const MeshBuilder::CellChunk& c : MeshBuilder::chunkByCell(laid, 64.0)) {
        const Entity e = world.create();
        engine::Transform t;
        world.add<engine::Transform>(e, t);
        world.add<engine::PrevTransform>(e, engine::PrevTransform{t});
        engine::Renderable r;
        r.mesh = assets.acquireMesh(c.mesh, "city:parkbay:" + std::to_string(c.cx) + ":" + std::to_string(c.cz));
        r.material.albedo = Vec3(1, 1, 1);
        r.material.roughness = 0.92f;
        r.material.setSurface(engine::RenderMaterial::Surface::RoadPaint);
        r.drawClass = engine::DrawClass::GroundPaint;
        world.add<engine::Renderable>(e, r);
    }
    return true;
}

// A MODEL'S PREFIX PATCHED (#364): its edits, by index, on one of its groups -- last bake's instances still in it, the
// prefix first. Last step's poses are patched beside them when they are this step's (the prefix's every bake but the one
// after a bake anew; beginStepKeeping copies them whole then): a standing car does not move, so both are its pose.
// `idAdd`: the glass's and the cabin's ids are the body's plus 1 and 2. Then the prefix's runs, by area, anew.
// `carried` (the body group's): each car erased from the prefix, its last pose and id -- it leaves the kerb and is baked in
// the moving tail this step, so the renderer still finds where it was (else it would be drawn where it lands, a snap)
void patchPrefix(InstanceGroup* g, std::size_t& keep, const std::vector<CityRenderSystem::PrefixEdit>& edits, uint64_t idAdd,
                 std::vector<std::pair<Mat4, uint64_t>>* carried = nullptr) {
    if (!g) return;
    const bool prevToo = g->keptSame >= keep && g->prevTransforms.size() >= keep && g->prevIds.size() >= keep;
    for (const CityRenderSystem::PrefixEdit& e : edits) {
        const auto at = static_cast<std::ptrdiff_t>(e.at);
        if (e.kind == CityRenderSystem::PrefixEdit::Erase) {
            g->transforms.erase(g->transforms.begin() + at);
            g->ids.erase(g->ids.begin() + at);
            if (prevToo) {
                if (carried) carried->push_back({g->prevTransforms[e.at], g->prevIds[e.at]});
                g->prevTransforms.erase(g->prevTransforms.begin() + at);
                g->prevIds.erase(g->prevIds.begin() + at);
            }
            --keep;
        } else if (e.kind == CityRenderSystem::PrefixEdit::Insert) {
            g->transforms.insert(g->transforms.begin() + at, e.xf);
            g->ids.insert(g->ids.begin() + at, e.id + idAdd);
            if (prevToo) {
                // (a car joining the prefix was on a lane or at a wheel last step: its last pose is in the old tail, by id
                //  -- drawn from there to where it stands, not snapped. The tail of `transforms` is last bake's poses (it is
                //  baked anew after this); the tail of `prevTransforms` is the bake before, a step too old. The tail
                //  starts past the one just inserted at `at`, which is before `keep`)
                Mat4 was = e.xf;
                for (std::size_t j = keep + 1; j < g->ids.size() && j < g->transforms.size(); ++j)
                    if (g->ids[j] == e.id + idAdd) { was = g->transforms[j]; break; }
                g->prevTransforms.insert(g->prevTransforms.begin() + at, was);
                g->prevIds.insert(g->prevIds.begin() + at, e.id + idAdd);
            }
            ++keep;
        } else {
            g->transforms[e.at] = e.xf;
            if (prevToo) g->prevTransforms[e.at] = e.xf;
        }
    }
    // (beginStepKeeping keeps last step's prefix only while it is this step's: patched beside it, it is)
    if (prevToo) g->keptSame = std::max(g->keptSame, keep);
    areaRuns(g, keep, true);   // (and the stale rest as one run, replaced once the rest is baked)
}


}  // namespace

bool CityRenderSystem::clockIsDark(Real clockHours) {
    return clockHours < kHeadlightDawn || clockHours > kHeadlightDusk;
}

engine::MeshHandle CityRenderSystem::driverLookMesh(engine::World& world, const CityCarBody& body) const {
    const int v = parkedVariant(body.slot, body.type);
    const bool bars = v >= 0 && v < static_cast<int>(carSeatGeom_.size()) && !carSeatGeom_[static_cast<std::size_t>(v)].wheel;
    const std::vector<Entity>& pool = bars ? riderLooks_ : driverLooks_;
    if (pool.empty()) return engine::MeshHandle{};
    // (the name its instance is drawn under while the city draws it: bakeMoving's)
    const uint64_t drawn = kCarEntityInstance | (static_cast<uint64_t>(body.id) << 8);
    const InstanceGroup* g = world.get<InstanceGroup>(pool[lookOf(drawn, pool.size())]);
    return g ? g->mesh : engine::MeshHandle{};
}

bool CityRenderSystem::carOccupied(int ai) const {
    if (ai < 0 || ai >= static_cast<int>(sim_.agents().size())) return false;
    const Agent& a = sim_.agents()[static_cast<std::size_t>(ai)];
    // A PERSON IN A HOUSEHOLD'S CAR IS IN IT WHENEVER THEY ARE AT ITS WHEEL (ADR-0442, ADR-0444), moving or not: the
    // brain's pulling-out and parking states are a person sitting in a car in its space, and the brain takes them out
    // of it when they leave. (For everyone else a car at rest stands empty: its person is indoors.)
    if (a.inCar >= 0) return true;
    return a.moving;
}

Vec2 CityRenderSystem::drawnAgentPos(int i, Vec2* heading) const {
    const Agent& a = sim_.agents()[static_cast<std::size_t>(i)];
    if (heading) *heading = a.heading;
    const Real period = sim_.tickPeriod();
    if (period <= 0.0 || a.released) return a.pos;
    if (tickSlideSnaps(a.tickFromPos, a.pos)) return a.pos;   // a placement snaps, never slides
    // THE SLIDE (tick_slide.h: the one rule; crowd.comp's posed walkers are a copy of it, ADR-0528)
    const Real t = tickSlideFraction(sim_.secondsSinceTick(), period);
    if (heading) {
        const Real yw = tickSlideYaw(std::atan2(a.tickFromHeading.x, a.tickFromHeading.y), std::atan2(a.heading.x, a.heading.y), t);
        *heading = Vec2(std::sin(yw), std::cos(yw));
    }
    return tickSlidePos(a.tickFromPos, a.pos, t);
}

Real CityRenderSystem::groundAt(Real x, Real z) const { return sim_.poses().ground.groundAt(x, z); }

// The height a thing drawn at `p` stands on: the ground (the street map's links, which carried a deck's height, went
// with it: #306).
Real CityRenderSystem::surfaceY(Vec2 p) const { return groundAt(p.x, p.y); }

Real CityRenderSystem::deckSurfaceNear(Real x, Real z, Real refY) const {
    return sim_.poses().ground.deckSurfaceNear(x, z, refY);
}

bool CityRenderSystem::agentWorldPose(int agentId, Vec3& outPos,
                                      Vec2& outHeading) const {
    if (agentId < 0 || agentId >= static_cast<int>(sim_.agents().size()))
        return false;
    const Agent& a = sim_.agents()[agentId];
    if (a.released) return false;

    Real x = a.pos.x, z = a.pos.y;
    Vec2 heading = a.heading;
    // Prefer the REAL body pose when the walkers are externally owned (same source
    // the debug widgets ring): the planner ghost legitimately runs ahead/behind.
    // A walker with no reported body has no pose to follow — report failure so the caller cycles on.
    if (pedsExternallyOwned_) {
        const std::vector<ExternalAgentPose>& poses = externalPedPoses_;
        bool reported = false;
        for (const ExternalAgentPose& p : poses)
            if (p.agentId == agentId) {
                x = p.pos.x;
                z = p.pos.y;
                heading = p.heading;
                reported = true;
                break;
            }
        if (!reported) return false;
    }
    outPos = Vec3(x, groundAt(x, z) + a.elevation, z);
    outHeading = heading;
    return true;
}

bool CityRenderSystem::agentGhostPose(int agentId, Vec3& outPos, Vec2& outHeading) const {
    if (agentId < 0 || agentId >= static_cast<int>(sim_.agents().size())) return false;
    const Agent& a = sim_.agents()[static_cast<std::size_t>(agentId)];
    if (a.released) return false;
    outPos = Vec3(a.pos.x, groundAt(a.pos.x, a.pos.y) + a.elevation, a.pos.y);
    outHeading = a.heading;
    return true;
}

bool CityRenderSystem::build(World& world, AssetManager* assets,
                             std::function<double(double, double)> ground) {
    struct StartupTotal {
        const bool& built;   // (a level with no streets is tried again every frame: only a city that was built is logged)
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        ~StartupTotal() {
            if (built) LOG_INFO << "[citysim] startup: CityRenderSystem::build total " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
        }
    } startupTotal{built_};
    // Level-authored settings (ADR-0063): a CitySimConfig entity — the level's
    // top-level "citysim" block — overrides the constructor params, so each level
    // picks its own population, seed, clock rate, reliability, and whether the
    // agent-state HUD starts on. The agent lab runs 1 car + 1 walker, HUD on.
    world.each<engine::CitySimConfig>([&](Entity, engine::CitySimConfig& c) {
        params_.cars = c.cars;
        params_.pedestrians = c.pedestrians;
        params_.pedsPerKm = c.pedsPerKm;
        params_.maxAmbient = c.maxAmbient;
        params_.nearTarget = c.nearTarget;
        params_.farTarget = c.farTarget;
        // RT_MAX_AMBIENT=<n>: the population cap per class for this run (scale tests on a real level without
        // editing it -- the bake never sees it)
        if (const char* m = std::getenv("RT_MAX_AMBIENT")) params_.maxAmbient = std::max(6, std::atoi(m));
        // RT_DENSITY_SCALE=<k>: the level's walkers per km times k (with RT_MAX_AMBIENT: the scale runs past what the
        // streets were sized for). (The cars' density went with ADR-0730: cars are the people's trips.)
        if (const char* k = std::getenv("RT_DENSITY_SCALE")) params_.pedsPerKm *= std::max(0.01, std::atof(k));
        params_.seed = c.seed;
        params_.hoursPerSecond = c.hoursPerSecond;
        params_.startHour = c.startHour;
        params_.sceneryRadius = c.sceneryRadius;
        params_.localHz = c.localHz;
        params_.adaptiveRate = c.adaptiveRate;
        params_.tieredAgents = c.tieredAgents;
        params_.dormantAgents = c.dormantAgents;
        params_.pedPromoteRadius = c.pedPromoteRadius;
        params_.pedDemoteRadius = c.pedDemoteRadius;
        params_.drivingRules = c.drivingRules;
        params_.levelPath = c.levelPath;
        params_.schedule = c.schedule;
        params_.markers = c.markers;
        params_.residents = c.residents;
        params_.households = c.households;
        params_.brainPeople = c.brainPeople;
        params_.brainHouseholds = c.brainHouseholds;
        params_.drivableSpacesOnly = c.drivableSpacesOnly;
        params_.followOnLoad = c.followOnLoad;
        params_.ambientBus = c.ambientBus;
        params_.agentScript = c.agentScript;
        params_.vehicleScript = c.vehicleScript;
        params_.fleet = c.fleet;
        debugWidgets_ = c.debugWidgets;
        showPlan_ = showPlan_ || c.showPlan;
        authoredPlaces_ = c.places;   // level-authored destinations (ADR-0066)
        jogLoops_ = c.jogLoops;       // the tracks to run
        activityAreas_ = c.activityAreas;   // the pitches, the lawns
        sitSpots_ = c.sitSpots;             // a fountain's rim, the bus stops' benches
        stopTimetables_ = c.stopTimetables; // the bus stops' panels
        propObstacles_ = c.propObstacles;   // ...and their walls and posts
    });

    // The road entities' look: the lift and the sidewalk width the sim draws its people and cars with.
    heightAt_ = std::move(ground);   // caller-supplied sampler (test worlds)
    roadLift_ = 0.0;
    world.each<RoadEntity>([&](Entity, RoadEntity& net) {
        roadLift_ = std::max(roadLift_, static_cast<Real>(net.look.lift));
        sidewalk_ = std::max(sidewalk_, static_cast<Real>(net.look.sidewalk));
    });
    decks_.clear();
    world.each<engine::RoadDeck>(
        [&](Entity, engine::RoadDeck& d) { decks_.push_back(d.field); });
    // THE GROUND THIS BRIDGE STANDS THINGS ON (#25). Everything this bridge
    // places sits on the finished road: parked cars, painted bay outlines,
    // crosswalk decals, at-grade traffic. The level's CDLOD terrain config
    // already folds every road's cut/fill footprint into `params.flatten`, so
    // sampling THAT is sampling the road surface (the natural pre-carve
    // sampler put them on the raw hillside — cars sunk into a cut, hovering
    // over a fill). Test worlds with no terrain keep the caller's sampler.
    world.each<engine::TerrainLodConfig>([&](Entity, engine::TerrainLodConfig& c) {
        auto params = std::make_shared<engine::TerrainParams>(c.params);
        auto noise = std::make_shared<engine::Noise>(c.seed);
        heightAt_ = [params, noise](double x, double z) {
            return engine::terrainHeight(*params, *noise, x, z);
        };
    });
    // THE LEVEL'S ROAD MODEL (ADR-0480; #306, the street map's deletion): the sim's people live, rest and walk on its
    // walks, so a level with no built lane city has no city sim. Handed to the sim now (the places' doors and the walk
    // points are joined to its walks), and again below once the driving is made.
    std::shared_ptr<engine::RoadModel> roadModel;
    {
        std::string line = "no lane graph: the level published no road model";
        world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) {
            if (roadModel || m.cities.empty()) return;
            line = m.laneLevelReport;
            roadModel = m.builtCity();
        });
        if (!roadModel || !roadModel->built || roadModel->laneLevel.walks.empty()) return false;
        sim_.setRoads(roadModel, line);
    }
    // Places (ADR-0066): turn the level-authored destinations into a routable
    // PlaceMap now that the road model exists (each entrance snaps to the walks).
    // An unrecognized type tag is warned-and-skipped so one typo can't drop the
    // level. Rebuilt fresh each build() so a reload doesn't accumulate places.
    places_ = PlaceMap{};
    placeOfAuthored_.assign(authoredPlaces_.size(), kNoPlace);
#ifdef RT_ENABLE_SCRIPTING
    {   // THE PLACE KINDS (places.lua): what each place is, its tags, and how a home splits into dwellings
        const std::string code = engine::loadScriptCode("places.lua", "");
        if (!code.empty()) {
            engine::ScriptVM vm;
            std::string err;
            PlaceKindCatalog kinds;
            if (vm.doString(code, &err) && engine::loadPlaceKindCatalog(vm, kinds, &err)) {
                LOG_INFO << "[citysim] place kinds: " << kinds.kinds.size() << ", dwelling rules: " << kinds.dwellings.size() << " (places.lua)";
                sim_.setPlaceKinds(std::move(kinds));
            } else {
                LOG_WARN << "[citysim] places.lua: " << err << " (using the built-in place kinds)";
            }
        }
    }
    {   // THE PEOPLE (people.lua): ages, life stages and the households the dwellings are filled with
        const std::string code = engine::loadScriptCode("people.lua", "");
        if (!code.empty()) {
            engine::ScriptVM vm;
            std::string err;
            PeopleCatalog people;
            if (vm.doString(code, &err) && engine::loadPeopleCatalog(vm, people, &err)) {
                LOG_INFO << "[citysim] people: " << people.bands.size() << " age bands, " << people.households.size()
                         << " household types (people.lua)";
                sim_.setPeople(std::move(people));
            } else {
                LOG_WARN << "[citysim] people.lua: " << err << " (using the built-in people)";
            }
        }
    }
#endif
    const PlaceKindCatalog& kinds = sim_.placeKinds();
    const uint32_t kBeds = kinds.tag("beds");
    int homeDwellings = 0, hallBeds = 0;
    int bySize[6] = {0};   // dwellings by bedrooms: studio, 1 ... 4, 5+
    std::vector<int> beds;
    for (const engine::AuthoredPlace& ap : authoredPlaces_) {
        PlaceType type;
        if (!parsePlaceType(ap.type, type)) {
            LOG_WARN << "citysim: unknown place type '" << ap.type << "' — skipped";
            continue;
        }
        const Vec2 doorHint(ap.ex, ap.ez);
        Real openH = ap.openHour, closeH = ap.closeHour;
        // A GENERATED shop (no authored hours) becomes a cafe, restaurant,
        // supermarket or store: reasons for people to be out (retailKindFor).
        // An authored shop keeps exactly what the level said.
        bool synthetic = false;
        if (type == PlaceType::Shop && openH <= 0.0 && closeH >= 24.0) {
            const RetailKind k = retailKindFor(Vec2(ap.x, ap.z));
            type = k.type;
            openH = k.openHour;
            closeH = k.closeHour;
            synthetic = true;
        }
        const PlaceId pid = places_.add(type, Vec2(ap.x, ap.z), roadModel.get(), openH, closeH, ap.capacity,
                                        ap.name, ap.hasEntrance ? &doorHint : nullptr);
        placeOfAuthored_[static_cast<std::size_t>(&ap - authoredPlaces_.data())] = pid;
        if (synthetic) places_.setAuthoredHours(pid, false);
        const int kind = kinds.kindFor(ap.recipe, type);
        if (kind >= 0) {
            const PlaceKind& pk = kinds.kinds[static_cast<std::size_t>(kind)];
            places_.setKind(pid, kind, pk.tags);
            // A HALL's beds: one per so much of its floor (its kind's bed_m2)
            if (pk.m2PerBed > 0 && ap.capacity == 0 && ap.floorArea > 0) {
                places_.setCapacity(pid, static_cast<int>(ap.floorArea / pk.m2PerBed));
                hallBeds += places_[pid].capacity;
            }
            // A HOME's dwellings, one household each: its floor cut by the rule for its use (house, apartments)
            if (type == PlaceType::Home && !(pk.tags & kBeds)) {
                const DwellingRule* rule = kinds.dwellingRule(engine::floorUseFor(ap.recipe, "home"));
                if (rule) {
                    beds.clear();
                    dwellingsOf(kinds, *rule, ap.floorArea, ap.units, beds);
                    places_.setDwellings(pid, beds);
                    homeDwellings += static_cast<int>(beds.size());
                    for (int b : beds) ++bySize[std::clamp(b, 0, 5)];
                }
            }
        }
        if (ap.floorArea > 0) places_.setFloorArea(pid, ap.floorArea);
        places_.setFrontage(pid, ap.frontage);   // where its door fronts, as the lot pass recorded it (ADR-0480)
    }
    if (homeDwellings > 0)
        LOG_INFO << "[citysim] homes: " << places_.countOfType(PlaceType::Home) << " places, " << homeDwellings
                 << " dwellings (studio " << bySize[0] << ", 1-bed " << bySize[1] << ", 2-bed " << bySize[2] << ", 3-bed "
                 << bySize[3] << ", 4-bed " << bySize[4] << ", 5+ " << bySize[5] << ")"
                 << (hallBeds > 0 ? ", hall beds " + std::to_string(hallBeds) : std::string());

    // DENSITY population (roads-v2.1 4c): -1 walkers are computed from the graph itself -- walkers per km of sidewalk
    // (both sides of every street) -- so population scales with the city instead of a flat number tuned for one level.
    // CARS WITH NOBODY IN THEM: the level's count where nobody lives, none where people do (ADR-0730)
    int carCount = homeDwellings > 0 ? 0 : std::max(0, params_.cars), pedCount = params_.pedestrians;
    if (pedCount < 0) {
        // (the road model's streets, each lane of each; and its sidewalk and walkway walks)
        Real laneKm = 0, walkKm = 0;
        for (const engine::ModelStreet& s : roadModel->streets)
            laneKm += (s.to - s.from) * std::max(1, s.section.lanesForward + s.section.lanesBackward) * 1e-3;
        for (const engine::Walk& w : roadModel->laneLevel.walks)
            if (w.street != engine::kNoIndex || w.modelWalkway != engine::kNoIndex) walkKm += w.length * 1e-3;
        const int ceiling = std::max(6, params_.maxAmbient);
        if (pedCount < 0)
            pedCount = std::clamp(
                static_cast<int>(walkKm * params_.pedsPerKm), 6, ceiling);
        LOG_INFO << "[citysim] density population: " << pedCount << " walkers (" << walkKm << " sidewalk-km; "
                 << laneKm << " lane-km of road)";
        // NO MORE PEOPLE THAN HOMES (Glenn, 2026-11-01: "Do a cap for now"). The streets ask for so many; the
        // dwellings and the halls' beds hold so many (planHouseholds, the same draw assignPlaces makes). A density
        // population is cut to what is housed, cars and walkers alike, keeping walkers enough for the children and
        // the students; the shortfall is the generator's to build. An authored count is the level's word: kept, and
        // whoever it holds past the housing is counted unhoused.
        if (homeDwellings > 0) {
            const int asked = carCount + pedCount;
            const HouseholdPlan fit = planHouseholds(sim_.people(), places_, kBeds, asked, pedCount, params_.seed);
            const int housed = static_cast<int>(fit.people.size());
            if (housed < asked) {
                const int cars = std::min(carCount, std::max(0, housed - fit.walkersOnly));
                const int capped = std::min(cars, static_cast<int>(std::lround(static_cast<double>(carCount) * housed / asked)));
                LOG_INFO << "[citysim] housing holds " << housed << " of the " << asked << " the streets ask for: "
                         << capped << " cars, " << housed - capped << " walkers (" << asked - housed
                         << " short: more dwellings wanted)";
                carCount = capped;
                pedCount = housed - capped;
            }
        }
    }
    // THE FLEET CATALOGUE, loaded before the sim builds. Drivers take their body
    // at build time, so the sim has to know the real sizes first — the recipes
    // publish them (vehicle_classes.lua), and adopting them here is what keeps
    // one set of numbers behind the drawn car, its follow gaps, its parking bay
    // and its physics chassis. The meshes are built further down from these same
    // recipes; only the load is hoisted.
    // How many car variants this city has — the Lua fleet's length, and ZERO
    // when the level ships no vehicle recipes.
    //
    // Vehicles are optional CONTENT. A level with no catalogue draws no cars,
    // which is a legitimate thing for a level to be; it does NOT get a built-in
    // substitute. There used to be one — a hand-written box car in C++ — and
    // because it stood in silently, "the fleet is scripted" and "the fleet is
    // boxes" looked identical from the outside for as long as it took two
    // people to notice the city was full of blocks. Absence is a data decision;
    // say `"vehicles": "vehicles.lua"` to have cars, or `"cars": 0` not to.
    int fleetVariants = 0;
    driving::VehicleClasses drivingClasses;   // the new driving model's (#248): one per fleet class, the first slot's
    std::vector<int> drivingClassOfSlot;      // ...and each fleet slot's class among them (-1: none read)
#ifdef RT_ENABLE_SCRIPTING
    engine::ScriptVM fleetVM_;
    bool fleetScripted = false;
    if (!params_.vehicleScript.empty()) {
        // Same layering as VehicleSystem's spawn path: mesh.* procgen builders
        // plus the module loader — vehicles.lua begins with
        // `require "vehicle_classes"`, so a bare VM fails its very first line
        // and every city silently drew the retired box fleet ("why are we
        // using the old cars?").
        engine::openProcgenLibrary(fleetVM_);
        engine::openModuleLoader(fleetVM_, engine::makeModuleSource(""));
        std::string err;
        const bool scriptOk = fleetVM_.doString(params_.vehicleScript, &err);
        if (!scriptOk) {
            LOG_WARN << "citysim vehicles script: " << err
                     << " — this level draws NO cars";
        } else if (!params_.fleet.empty()) {
            // the level's named fleet (citysim.fleet): pointed at AFTER the script has run
            std::string ferr;
            if (engine::selectFleet(fleetVM_, params_.fleet, &ferr))
                LOG_INFO << "[citysim] fleet: vehicle." << params_.fleet;
            else
                LOG_WARN << "citysim fleet '" << params_.fleet << "': " << ferr << " — keeping the default fleet";
        }
        carConfigs_.clear();
        carSeatGeom_.clear();
        if (!scriptOk) {
        } else if (int slots = engine::fleetSlotCount(fleetVM_); slots > 0) {
            // THE ASSET decides how many cars the fleet has. This used to be a
            // C++ constant, so a thirteenth slot was never built and a shorter
            // fleet gave every missing slot a box car.
            // Now the asset simply says how many there are.
            fleetVariants = slots;
            std::vector<VehicleBody> catalogue;
            busVariants_.clear();
            for (int v = 0; v < slots; ++v) {
                VehicleBody body = vehicleFleetBody(v);
                Vec3 size(0, 0, 0);
                std::string className;
                std::string slotErr;
                if (!engine::loadFleetCatalogueEntry(fleetVM_, v, size, className,
                                                     &slotErr))
                    LOG_WARN << "citysim vehicles fleet[" << v << "]: " << slotErr
                             << " (using built-in dimensions)";
                // A slot with no `size` keeps the built-in one (legacy recipe).
                else if (size.x > 0 && size.y > 0 && size.z > 0) {
                    body.width = size.x;
                    body.height = size.y;
                    body.length = size.z;
                }
                // Which slot is the BUS, by the script's own class name --
                // so the transit fleet draws as a bus without a hard-coded
                // index that a reordered fleet would silently break.
                // ...and the slot IS a bus to the sim too: the type came from the built-in table by slot number
                // (slot 24 wraps to a sedan), so ambientSlotFor, which skips Bus slots, dealt ordinary cars the bus
                // body -- 1 in 25 cars a 12 m "sedan" wearing NOT IN SERVICE (Glenn: the signs stacked over the kerb)
                // ...and the FIRE ENGINE, stationed in the fire stations' bays (never dealt to traffic), by its name
                // too -- first, so the built-in table's type for its slot number (it stands where the bus did) is
                // never read
                // ...and the TAXI, dealt to the cabs alone (a yellow cab with nobody's fare is not ambient traffic)
                if (className == "fire_engine") { fireVariant_ = v; body.type = VehicleType::FireEngine; }
                else if (className == "taxi") { taxiVariant_ = v; body.type = VehicleType::Taxi; }
                else if (className.rfind("bus", 0) == 0) { busVariants_.push_back(v); body.type = VehicleType::Bus; }
                else if (body.type == VehicleType::Bus) busVariants_.push_back(v);
                else if (body.type == VehicleType::FireEngine) body.type = VehicleType::BoxTruck;
                busVariant_ = busVariants_.empty() ? -1 : busVariants_.front();
                // its handling: what it drives with once physical (item 23)
                engine::VehicleSpec handling;
                std::string hErr;
                if (!engine::loadFleetHandling(fleetVM_, v, handling, &hErr))
                    LOG_WARN << "citysim vehicles fleet[" << v << "]: " << hErr << " (it cannot be made physical)";
                carConfigs_.push_back(handling.config);
                carSeatGeom_.push_back(handling.seat);
                {   // what a car of this slot is built as once the player takes it (ADR-0355)
                    std::string recipe;
                    engine::Vec3 paint(0.5, 0.5, 0.5);
                    if (!engine::loadFleetDrivable(fleetVM_, v, recipe, paint)) recipe.clear();
                    carDrivable_.push_back(recipe);
                    carPaint_.push_back(paint);
                }
                body.company = engine::fleetSlotOwner(fleetVM_, v) == "company";   // (ADR-0741)
                body.service = engine::fleetSlotOwner(fleetVM_, v) == "service";   // (ADR-0750)
                {   // how it drives, for the new driving model (#248)
                    driving::VehicleClass dc;
                    std::string dErr;
                    int cls = -1;
                    if (!engine::loadFleetDrivingClass(fleetVM_, v, dc, &dErr))
                        LOG_WARN << "citysim vehicles fleet[" << v << "] driving class: " << dErr;
                    else if ((cls = drivingClasses.indexOf(dc.name)) < 0)
                        cls = static_cast<int>(drivingClasses.add(std::move(dc)));
                    drivingClassOfSlot.push_back(cls);
                }
                catalogue.push_back(body);
            }
            LOG_INFO << "[citysim] fleet: " << slots << " slots, bus variant "
                     << busVariant_ << (busVariant_ < 0 ? " (NO BUS MESH)" : "") << " (" << busVariants_.size()
                     << " bus bodies)";
            sim_.setFleet(std::move(catalogue));
            fleetScripted = true;
        }
    }
#endif

    // (THE WALKWAYS -- the parks' paths, the quad's walks, a paseo -- are walks of the road model's lane level, ADR-0475
    // and ADR-0476: the walk points are set out on them and a route walks them like any sidewalk.)
    sim_.setJunctionPad(sidewalk_);
    sim_.ambientBus = params_.ambientBus;   // the households' cars' bodies (ambientSlotFor)
    // THE LEVEL'S CARS are the driving's own: entities that drive round for ever, made when it begins (startDriving;
    // ADR-0453), on a level that names a rule set. The sim makes no drivers of its own (the old driving went with
    // ADR-0461): a level with no rule set has no traffic.
    const bool drives = !params_.drivingRules.empty();
    // CARS WITH NOBODY IN THEM (ADR-0730): where nobody lives, the level's count -- the traffic lab's cars are how the
    // driving rules are tested. Where people live, the residents' own trips are the traffic, and beside them a small
    // share that drives round for ever (people.lua brain.roaming.per_home, ADR-0739; Glenn, 2026-12-19): the traffic
    // that is nobody's who lives here. Not people: kept out of the housing count above.
    const int roamers = homeDwellings > 0
                            ? static_cast<int>(std::lround(sim_.people().brain.roamingPerHome * static_cast<double>(homeDwellings)))
                            : carCount;
    const int drivingCars = drives ? roamers : 0;
    if (drives && homeDwellings > 0)
        LOG_INFO << "[citysim] " << roamers << " cars with nobody in them, driving round (" << sim_.people().brain.roamingPerHome
                 << " per home of " << homeDwellings << ")" << (params_.cars > 0 ? "; the level's own count is not used where people live" : "");
    if (!drives && carCount > 0)
        LOG_INFO << "[citysim] " << carCount << " cars asked for, but the level names no rule set (citysim.drivingRules): no traffic";
    { const auto tT0 = std::chrono::steady_clock::now();
    {   // THE TRAINS on the level's tracks: the city runs them (its people ride them; the train system draws them)
        std::vector<engine::RailTrack> tracks;
        world.each<engine::RailTracks>([&](Entity, engine::RailTracks& rt) { tracks.insert(tracks.end(), rt.tracks.begin(), rt.tracks.end()); });
        sim_.setRail(tracks);
    }
    sim_.build(pedCount, params_.seed);
    // THE DRIVING (#234): the driving library runs on a level that names a rule set (given its road below)
    if (drives) {
        sim_.useDriving(true);
        if (drivingClasses.empty()) {   // (no scripted fleet: one class a built-in slot)
            drivingClasses = builtInDrivingClasses();
            drivingClassOfSlot.clear();
            for (std::size_t s = 0; s < drivingClasses.size(); ++s) drivingClassOfSlot.push_back(static_cast<int>(s));
        }
        for (const std::string& p : driving::validate(drivingClasses)) LOG_WARN << "[citysim] driving v2 vehicle class: " << p;
        sim_.setDrivingVehicleClasses(std::move(drivingClasses));
        LOG_INFO << "[citysim] driving v2: the new driving library is on";
    }
    LOG_INFO << "[citysim] startup: sim.build " << std::chrono::duration<double>(std::chrono::steady_clock::now() - tT0).count() << " s"; }
    // THE LEVEL'S ROAD MODEL, handed to the sim on every level with a lane-built city (ADR-0480): its lane level holds the
    // walks its people walk by and, where the level names a rule set, the lanes the driving drives (ADR-0436), and what
    // the road is there is asked of the model. As the loader published it (engine::LevelRoadModel, ADR-0435): nothing is
    // made here; the model was read from its cache or built by the one function that makes it (road_model_cache.h
    // obtainLevelRoadModel), its turns checked against the level's own fleet, which that function reads from the same
    // vehicle script this host read above.
    {
        std::shared_ptr<engine::RoadModel> model;
        std::string line = "no lane graph: the level published no road model";
        bool lanesCity = false;
        world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) {
            if (lanesCity || m.cities.empty()) return;
            lanesCity = true;
            line = m.laneLevelReport;
            model = m.builtCity();
        });
        if (model) LOG_INFO << "[citysim] the level's road model, lane level: " << line;
        else if (lanesCity) LOG_WARN << "[citysim] the level's road model is not built: " << line;
        if (const driving::Driving* d2 = sim_.driving()) {
            if (model) {
                // a class carrying a tag the road was not checked for can use no turn open to that tag: say so
                const std::vector<std::string>& roadTags = model->laneLevel.vehicleTagNames;
                for (const driving::VehicleClass& c : d2->vehicleClasses().all())
                    for (const std::string& tag : c.tags)
                        if (std::find(roadTags.begin(), roadTags.end(), tag) == roadTags.end())
                            LOG_WARN << "[citysim] driving v2: vehicle class " << c.name << " carries the tag \"" << tag
                                     << "\", which the level's roads were not checked for";
            } else {
                LOG_WARN << "[citysim] driving v2: " << line;
            }
        }
        sim_.setRoads(model, line);
    }
    // (The fire stations' engines, parked in their bays as rows of the old sim's vehicle list, went with the old driving:
    // ADR-0461. A fire engine comes back as a parked car entity. The garages' stalls, the old driving's bays, went with
    // it too: ADR-0462.)
    // THE SEATS out in the city (the furniture library, M5): every sit spot of the outdoor furniture the loader
    // laid -- park benches, plaza benches, café chairs -- for the strollers to use. Interiors are not out yet (they
    // stream in), and nobody walks into one to sit anyway.
    {
        const engine::FurnitureLibrary& flib = engine::FurnitureLibrary::global();
        std::vector<CitySim::SeatSpot> seats;
        // WHO IS ON WHICH SPOT (ADR-0576): the world's spot book, the player's and the city's people's alike
        const std::shared_ptr<engine::SpotBook> book = engine::spotBookOf(world);
        sim_.setSpotBook(book);
        world.each<engine::Interactables>([&](Entity setEntity, engine::Interactables& set) {
            for (std::size_t pieceNo = 0; pieceNo < set.pieces.size(); ++pieceNo) {
                const engine::InteractPiece& ip = set.pieces[pieceNo];
                const engine::FurnitureAsset* fa = flib.find(static_cast<engine::Piece>(ip.piece));
                if (!fa) continue;
                // (a piece's spots are a group of the book: a bench's seats side by side, by the library's order)
                const engine::SpotGroup pieceGroup{setEntity, static_cast<uint32_t>(pieceNo)};
                bool outdoor = false;
                uint32_t tags = 0;   // (the library's tags the catalog knows: a lounger's "beach")
                for (const std::string& tg : fa->tags) {
                    outdoor = outdoor || tg == "outdoor";
                    tags |= spotTagFromName(tg);
                }
                if (!outdoor) continue;
                book->setSpotCount(pieceGroup, static_cast<uint32_t>(fa->spots.size()));
                for (const engine::FurnVerb& v : fa->verbs) {
                    // A PLACE TO LIE (a sun lounger, a towel; Glenn, 2026-11-02): one spot for the verb, the middle of
                    // the spots it takes, the body's feet pointing away from the eye at its head
                    if (v.verb == engine::Verb::Lie) {
                        Vec3 mid(0, 0, 0);
                        int k = 0;
                        for (std::size_t q = 0; q < fa->spots.size(); ++q)
                            if (v.spots & (1u << q)) { mid = mid + fa->spots[q].at; ++k; }
                        if (k == 0) continue;
                        mid = mid * (1.0 / k);
                        const Vec3 at = engine::piecePoint(ip.xform, mid), eye = engine::piecePoint(ip.xform, v.eye);
                        const Vec2 along(at.x - eye.x, at.z - eye.z);
                        if (along.lengthSquared() < 1e-6) continue;
                        CitySim::SeatSpot s;
                        s.kind = SpotKind::Lie;
                        for (std::size_t q = 0; q < fa->spots.size(); ++q)   // (its first spot: the player lying takes them all)
                            if (v.spots & (1u << q)) { s.key = engine::SpotKey{pieceGroup, static_cast<uint32_t>(q)}; break; }
                        s.pos = Vec2(at.x, at.z);
                        s.face = normalize(along);
                        s.hip = at.y;
                        s.tags = tags;
                        seats.push_back(s);
                        continue;
                    }
                    if (v.verb != engine::Verb::Sit) continue;
                    for (std::size_t k = 0; k < fa->spots.size(); ++k) {
                        if (!(v.spots & (1u << k))) continue;
                        const Vec3 at = engine::piecePoint(ip.xform, fa->spots[k].at);
                        const Vec3 f = engine::pieceDir(ip.xform, Vec3(0, 0, 1));
                        CitySim::SeatSpot s;
                        s.key = engine::SpotKey{pieceGroup, static_cast<uint32_t>(k)};
                        s.pos = Vec2(at.x, at.z);
                        s.face = normalize(Vec2(f.x, f.z));
                        s.hip = at.y;
                        s.tags = tags;
                        seats.push_back(s);
                    }
                }
            }
        });
        // (each prefab copy's seats as its group's row, in the model's marker order: seat_1, seat_2 ...)
        {
            std::map<engine::SpotGroup, std::vector<engine::SpotBook::Place>> rows;
            for (const engine::CitySimConfig::SitSpotSpec& q : sitSpots_) {
                if (q.use < 0) continue;
                std::vector<engine::SpotBook::Place>& places = rows[engine::SpotGroup{q.holder, q.copy}];
                if (places.size() <= static_cast<std::size_t>(q.use)) places.resize(static_cast<std::size_t>(q.use) + 1, {-1, 0});
                int16_t along = 0;
                for (const engine::SpotBook::Place& p : places) along = static_cast<int16_t>(along + (p.row >= 0 ? 1 : 0));
                places[static_cast<std::size_t>(q.use)] = {0, along};
            }
            for (std::pair<const engine::SpotGroup, std::vector<engine::SpotBook::Place>>& g : rows) book->setLayout(g.first, std::move(g.second));
        }
        // THE RIMS AND BENCHES with no furniture (a fountain's, a bus shelter's): a lot's hip measured from the terrain
        // under it, a kerb prop's where its model put it (ADR-0576: the pavement stands above the terrain)
        for (const engine::CitySimConfig::SitSpotSpec& q : sitSpots_) {
            CitySim::SeatSpot s;
            // (its tags by name: a bus stop's bench is "transit", ADR-0575)
            std::string word;
            for (const char ch : q.tags + " ") {
                if (ch != ' ') { word += ch; continue; }
                if (!word.empty()) s.tags |= spotTagFromName(word);
                word.clear();
            }
            // (a prefab copy's seat: its key in the book, as the load named it -- the copy is the group, the use the spot)
            if (q.use >= 0) s.key = engine::SpotKey{engine::SpotGroup{q.holder, q.copy}, static_cast<uint32_t>(q.use)};
            s.pos = Vec2(q.x, q.z);
            s.face = normalize(Vec2(q.faceX, q.faceZ));
            s.hip = q.overTerrain ? (heightAt_ ? heightAt_(q.x, q.z) : 0.0) + q.hip : q.hip;
            seats.push_back(s);
        }
        // THE TRACKS (activity spots, behaviour plan step 3): each loop the sim's, with eight places round it to start a
        // run from -- a jogger walks onto the track there, runs laps, and walks off
        {
            std::vector<std::vector<Vec2>> loops;
            for (const auto& lp : jogLoops_) {
                std::vector<Vec2> pts;
                for (const auto& q : lp) pts.push_back(Vec2(q[0], q[1]));
                loops.push_back(std::move(pts));
            }
            sim_.setLoops(std::move(loops));
            for (int li = 0; li < sim_.loopCount(); ++li)
                for (int k = 0; k < 8; ++k) {
                    CitySim::ActivitySpot s;
                    s.kind = SpotKind::Jog;
                    s.loop = li;
                    s.loopS = sim_.loopLength(li) * k / 8.0;
                    Vec2 tg(1, 0);
                    s.pos = sim_.loopPoint(li, s.loopS, &tg);
                    s.face = tg;
                    s.hip = 0;
                    seats.push_back(s);
                }
        }
        const std::size_t offered = seats.size();
        sim_.setSeats(std::move(seats));
        {   // THE AREAS a group plays on (a pitch) or settles on (a lawn)
            std::vector<CitySim::ActivityArea> areas;
            for (const auto& a : activityAreas_) {
                CitySim::ActivityArea ar;
                ar.kind = a.kind;
                ar.center = Vec2(a.cx, a.cz);
                ar.axis = Vec2(a.ax, a.az);
                ar.halfL = a.halfL;
                ar.halfW = a.halfW;
                areas.push_back(ar);
            }
            sim_.setAreas(std::move(areas));
            if (!sim_.areas().empty()) LOG_INFO << "[citysim] activity areas: " << sim_.areas().size() << " (pitches, lawns)";
        }
        if (offered > 0) LOG_INFO << "[citysim] seats: " << sim_.seats().size() << " of " << offered << " outdoor seats reachable from the paths";
    }
    sim_.setDaySchedule(params_.schedule);
    sim_.pedPromoteRadius = params_.pedPromoteRadius;
    sim_.pedDemoteRadius = params_.pedDemoteRadius;
    // THE NEW MODEL BEGINS (v2 with a rule set; #255, ADR-0453): the level's cars are made, entities that drive round
    // for ever, put down on the lane graph and driven by the rules. A rule set that is refused leaves the level loading
    // with the new model off and no traffic.
    if (sim_.driving() && !params_.drivingRules.empty()) {
        std::string report;
        if (sim_.startDriving(world, params_.drivingRules, drivingCars, drivingClassOfSlot, &report)) {
            LOG_INFO << "[citysim] driving v2: " << report << ", by the rule set " << params_.drivingRules;
            // THE BUS LINES THE ROAD FILE STATES (ADR-0481), checked for the fleet's bus class as the driving now drives:
            // its rules in (turns closed to a class), lane changes as it allows them. A line no bus could drive is found
            // at load.
            const driving::Driving* d2 = sim_.driving();
            const engine::RoadModel* model = d2 ? d2->model() : nullptr;
            if (d2 && model && !model->busLines.empty()) {
                const int bus = d2->vehicleClasses().indexOf("bus");
                if (bus < 0) {
                    LOG_WARN << "[citysim] bus lines: " << model->busLines.size() << " stated, and the fleet has no \"bus\" class to check them for";
                } else {
                    const std::vector<std::string> problems = d2->busLineProblems(static_cast<uint32_t>(bus));
                    std::size_t stops = 0;
                    for (const engine::ModelBusLine& bl : model->busLines) stops += bl.calls.size();
                    LOG_INFO << "[citysim] bus lines: " << model->busLines.size() << " (" << stops << " stops), " << problems.size()
                             << " faults";
                    for (const std::string& p : problems) LOG_WARN << "[citysim] " << p;
                }
            }
        } else {
            LOG_WARN << "[citysim] driving v2 is OFF on this level, so it has no traffic: " << report;
            sim_.useDriving(false);
        }
    } else if (sim_.driving()) {
        LOG_INFO << "[citysim] driving v2: no rule set named (citysim.drivingRules), so it drives no cars";
    }
#ifdef RT_ENABLE_SCRIPTING
    // THE ACTIVITY CATALOG (activities framework): what there is to go and do, who may and what it refills -- from
    // assets/scripts/activities.lua; no C++ copy (#192): without it nobody goes anywhere chosen
    {
        const std::string code = engine::loadScriptCode("activities.lua", "");
        engine::ScriptVM vm;
        std::string err;
        citysim::ActivityCatalog cat;
        if (!code.empty() && vm.doString(code, &err) && engine::loadActivityCatalog(vm, cat, &err)) {
            LOG_INFO << "[citysim] activities: " << cat.defs.size() << " activities (activities.lua)";
            sim_.setActivityCatalog(std::move(cat));
        } else {
            LOG_ERROR << "[citysim] activities.lua: " << (code.empty() ? std::string("not found") : err) << " (no chosen stops)";
        }
    }
    {   // THE ROLES (roles.lua): every resident's day, built from its role's parts
        const std::string code = engine::loadScriptCode("roles.lua", "");
        if (!code.empty()) {
            engine::ScriptVM vm;
            std::string err;
            citysim::RoleCatalog roles;
            if (vm.doString(code, &err) && engine::loadRoleCatalog(vm, roles, &err)) {
                LOG_INFO << "[citysim] roles: " << roles.roles.size() << " (roles.lua)";
                sim_.setRoleCatalog(std::move(roles));
            } else {
                LOG_WARN << "[citysim] roles.lua: " << err
                         << " (using the built-in roles)";
            }
        }
    }
#endif
    // Make the agents LIVE in the city (ADR-0066 Phase 3): pin each one's home +
    // job to real places and seed the relationship table, so the commute below
    // routes them to actual buildings. No-op when the level authored no places
    // (then the built random home/work schedule stands). After setWander so the
    // (persistent) mode is settled; before the warm-up so day one runs on places.
    // The population cache (CitySim::setPopulationCacheDir): off under RT_NOCACHE, like the level bundle.
    if (!std::getenv("RT_NOCACHE")) sim_.setPopulationCacheDir("cache/population");
    { const auto tT0 = std::chrono::steady_clock::now();
    sim_.assignPlaces(places_);
    if (!sim_.households().households.empty()) LOG_INFO << "[citysim] commutes: " << sim_.commuteLine();
    if (!sim_.households().households.empty())
        LOG_INFO << "[citysim] population: " << sim_.populationLine()
                 << (sim_.unhousedCount() > 0 ? ", " + std::to_string(sim_.unhousedCount()) + " unhoused (more than the housing holds)" : std::string());
    {   // THE ACTIVITY SPOTS, by kind and where (tagged once the places are known)
        int byKind[static_cast<int>(SpotKind::Count)] = {0}, campus = 0, sports = 0, campusJog = 0;
        for (const CitySim::ActivitySpot& sp : sim_.spots()) {
            ++byKind[static_cast<int>(sp.kind)];
            campusJog += sp.kind == SpotKind::Jog && (sp.tags & spot_tag::kCampus) ? 1 : 0;
            campus += (sp.tags & spot_tag::kCampus) ? 1 : 0;
            sports += (sp.tags & spot_tag::kSports) ? 1 : 0;
        }
        std::string line;
        for (int k = 0; k < static_cast<int>(SpotKind::Count); ++k)
            if (byKind[k]) line += std::string(line.empty() ? "" : ", ") + std::to_string(byKind[k]) + " " + spotKindName(static_cast<SpotKind>(k));
        LOG_INFO << "[citysim] activity spots: " << (line.empty() ? std::string("none") : line) << " | " << campus << " on a campus, "
                 << sports << " by a sports field (" << campusJog << " campus jog)";
    }
    LOG_INFO << "[citysim] startup: assignPlaces " << std::chrono::duration<double>(std::chrono::steady_clock::now() - tT0).count() << " s"; }
    if (sim_.populationCache().used)
        LOG_INFO << "[citysim] population: " << (sim_.populationCache().hit ? "read from" : "decided, cached in")
                 << " cache/population/" << std::hex << sim_.populationCache().key << std::dec << ".pop";
    {
        const CitySim::VenueStaffing at10 = sim_.venueStaffing(10.0), at22 = sim_.venueStaffing(22.0);
        LOG_INFO << "[citysim] staffed places: " << at10.gated << " shops, cafes, restaurants, bars and clubs open only while"
                 << " someone is on shift (" << at10.neverStaffed << " never staffed); staffed at 10:00 " << at10.staffedNow
                 << ", at 22:00 " << at22.staffedNow;
    }

    // ONE CLOCK. A staged day/night cycle owns the world's hour and rate:
    // the sim opens at the sky's hour and its schedules run at the sky's
    // pace, so a 30-minute day is 30 minutes for the commuters too. The two
    // clocks used to be unrelated — an 8-minute sim day under a 50-second
    // sky, rush hour at any hour of the light. The level's authored
    // citysim.hoursPerSecond/startHour still rule where no cycle is staged:
    // static-sun levels, HDR environments, headless hosts and the tests.
    if (worldClockHour_ >= 0.0) {
        LOG_INFO << "[citysim] clock follows the day/night cycle: opens at "
                 << worldClockHour_ << " h, " << worldClockRate_
                 << " h/s (level authored " << params_.startHour << " h, "
                 << params_.hoursPerSecond << " h/s)";
        params_.startHour = worldClockHour_;
        params_.hoursPerSecond = worldClockRate_;
    }

    // IS THERE ENOUGH DAY TO LIVE IN? Agents move at true metres per second
    // while the clock runs at hoursPerSecond, so a journey costs
    // (distance / speed) * hoursPerSecond * 3600 times more of the day than it
    // would in reality. At the historical default of 0.05 that is a 180x
    // compression: on an 8 km city a 3 km commute eats 12.5 in-world hours, the
    // agent arrives as its shift ends, and the 50 m walk from a parking bay to
    // a door costs nearly two hours. The schedule silently becomes unlivable
    // and the only symptom is a city permanently stuck in rush hour — so say it
    // at load instead.
    {
        // (on foot: the sim's people walk since ADR-0463; the cars are the driving's)
        const Real walkHours =
            sim_.commuteSecondsWalk() * params_.hoursPerSecond;
        auto report = [&](const char* who, Real hours, Real secs) {
            if (hours <= 0) return;
            LOG_INFO << "[citysim] median " << who << " commute " << hours
                     << " in-world hours (" << secs << " s at "
                     << params_.hoursPerSecond << " h/s)";
            // A round trip plus a shift has to fit inside a 24 h day.
            if (hours > 2.0)
                LOG_ERROR << "[citysim] " << who << "S CANNOT COMPLETE A DAY: "
                          << hours << " in-world hours each way. Either lower "
                             "citysim.hoursPerSecond (try "
                          << params_.hoursPerSecond * (1.0 / hours)
                          << "), or shorten this group's journeys — for walkers "
                             "that means homes nearer their work, or transit.";
        };
        report("WALKER", walkHours, sim_.commuteSecondsWalk());
    }

    // THE CITY OPENS AT ITS AUTHORED HOUR (and rate): the brain starts each person at home, at the start of their
    // role's day, and their day reads this clock (ADR-0499; the old sim placed everyone where its schedule said)
    sim_.setHoursPerSecond(params_.hoursPerSecond);
    sim_.setClock(params_.startHour);

    MeshHandle pedMesh{}, lensMesh{};
    if (assets) {
        pedMesh = assets->acquireMesh(engine::buildStandingPerson(0.0, 0), "city:ped");   // (the crowd far off: six blocks)
        Real e = params_.signalLensSize;
        // a thin plate, turned with the head (signalLensPose), a centimetre proud of the head's own lamp -- it was a
        // 0.34 m CUBE, unturned, poking crooked through the lamp it lit (Glenn: "the stoplights are doubled up ...
        // staggered over each other and z-fighting")
        lensMesh = assets->acquireMesh(MeshBuilder::box(Vec3(e, e, 0.02)), "city:signal");
    }

    // One instance group per fleet slot; each is a body TYPE + SIZE (from the sim's
    // shared fleet table) painted its slot colour, so the traffic is a mixed fleet
    // of sedans, hatchbacks, SUVs, pickups, a van, and a box truck — every NPC car
    // built the same way as (and to scale with) the player's. The car entities draw
    // into them by their fleet slot (syncCarEntities).
    carGroups_.clear();
    kept_ = KeptCars{};
    sim_.poses().models.groups = 0;   // (the sim's count of drawn models: carGroups_'s, kept as they are made)
    sim_.poses().reset();             // (the fit memories are the last city's cars')
    carMidGroups_.clear();
    carFarGroups_.clear();
    carLights_.clear();
    carChassis_.clear();
    carWheels_.clear();
    carGlassGroups_.clear();
    carGlassOpaqueGroups_.clear();
    carInteriorGroups_.clear();
    carSeeInto_.clear();
    carGlassOpacity_.clear();
    carGlassMesh_.clear();
    carCabinMesh_.clear();
    carWheelMesh_.clear();
    carOpenSeat_.clear();
    nearSwap_.clear();
    carDriverSeat_.clear();
    carRearHip_.clear();
    carPassengerSeats_.clear();
    carPassengerFacing_.clear();
    carSeatPlans_.clear();
    carDoors_.clear();
    carDoorLeaves_.clear();
    carHasRear_.clear();
    carHasDriver_.clear();
    {
#ifdef RT_ENABLE_SCRIPTING
        // Data-driven fleet bodies (ADR-0065). The recipes were already read
        // above — before sim_.build, because the sim adopts their dimensions —
        // so this only turns each one into an instanced mesh. Lua ran once, at
        // load, and a baked mesh is plain data — determinism is intact.
        const bool vehScript = assets && fleetScripted;
#endif
        int fleetTriangles = 0, midTriangles = 0, midCount = 0, farTriangles = 0, farCount = 0;
        for (int v = 0; v < fleetVariants; ++v) {
            MeshHandle mh{}, chassisMh{};
            std::vector<LampMarker> lights;
            std::vector<CarWheel> wheels;
            engine::RenderMesh glassMesh, interiorMesh, wheelMesh, midMesh, farMesh;
            Real midFrom = 0, farFrom = 0;
            bool seeInto = false;
            bool openSeat = false;
            float glassOpacity = 0.30f;
            Vec3 driverSeat(0, 0, 0), rearHip(0, 0, 0);
            bool hasRear = false;
            bool hasDriver = false;
            std::vector<Vec3> passengerSeats, passengerFacing, doors, passengerRows;
            std::vector<engine::CarBodyRecipe::DoorLeaf> doorLeaves;
            if (assets) {
                engine::RenderMesh mesh;
                bool scripted = false;
#ifdef RT_ENABLE_SCRIPTING
                // Geometry, finally: this is the call that runs the slot's
                // build() and costs a mesh.car shell. It happens only with an
                // AssetManager to upload into — the catalogue above was read
                // without it, so a headless sim gets real car sizes for free.
                engine::CarBodyRecipe recipe;
                std::string slotErr;
                if (vehScript &&
                    engine::loadFleetCarBody(fleetVM_, v, recipe, &slotErr)) {
                    mesh = std::move(recipe.mesh);
                    scripted = true;
                        // The WHEEL-LESS form of the same car, for a promoted
                        // (commandeered) one — VehicleSystem gives that car real
                        // physics wheels, so the baked pair must come off. Empty
                        // when the recipe publishes no separate wheelset.
                        if (!recipe.chassis.vertices.empty())
                            chassisMh = assets->acquireMesh(
                                recipe.chassis,
                                "city:carbody" + std::to_string(v));
                        for (const engine::WheelPlacement& w : recipe.wheels)
                            wheels.push_back({w.pos, w.radius, w.width,
                                              w.steered, w.driven, w.handBrake});
                        // RETAIN the Lua fleet's light markers (ADR-0065 follow-up):
                        // headlight_l/r + taillight_l/r become the emissive lamps
                        // baked in syncCarLamps. Previously parsed-and-dropped.
                        for (const engine::Attachment& att : recipe.lights)
                            lights.push_back({att.name, att.pos});
                        glassMesh = std::move(recipe.glass);
                        interiorMesh = std::move(recipe.interior);
                        wheelMesh = std::move(recipe.wheel);
                        midMesh = std::move(recipe.mid);
                        midFrom = static_cast<Real>(recipe.midFrom);
                        farMesh = std::move(recipe.far);
                        farFrom = static_cast<Real>(recipe.farFrom);
                        seeInto = recipe.seeInto;
                        glassOpacity = static_cast<float>(recipe.glassOpacity);
                        openSeat = recipe.openSeat;
                        driverSeat = recipe.driverSeat;
                        hasDriver = recipe.hasDriverSeat;
                        rearHip = recipe.rearHip;
                        passengerSeats = recipe.seats;
                        passengerFacing = recipe.seatFacing;
                        passengerRows = recipe.seatRows;
                        doors = recipe.doors;
                        doorLeaves = std::move(recipe.doorLeaves);
                        hasRear = recipe.hasRearHip;
                } else if (vehScript) {
                    LOG_ERROR << "[citysim] fleet slot " << v << ": " << slotErr
                              << " — this slot draws NO car";
                }
#endif
                if (scripted) {
                    const int tris = static_cast<int>(mesh.indices.size() / 3);
                    fleetTriangles += tris;
                    // A car that is all wheels and no shell must SHOUT. This
                    // exact skew shipped once: a binary older than the asset
                    // ignored the recipe's `body` mesh, read only its `parts`
                    // (the wheels) and drew headless cars — wheels and lamps
                    // rolling down the street. A real shell is thousands of
                    // triangles; wheels alone are ~48.
                    if (tris < 100)
                        LOG_ERROR << "[citysim] fleet slot " << v << ": only "
                                  << tris << " triangles — this is not a car "
                                     "body (stale binary vs vehicles.lua, or a "
                                     "recipe with no `body` mesh)";
                    mh = assets->acquireMesh(mesh, "city:car" + std::to_string(v));
                }
            }
            carLights_.push_back(std::move(lights));
            carChassis_.push_back(chassisMh);
            carWheels_.push_back(std::move(wheels));
            // The glass, clear (a see-into vehicle always; any other car while it is near the player) and
            // opaque (traffic at large), and the cabin a near car shows through it.
            {
                Entity ge{}, go{}, gi{};
                MeshHandle glassH{}, cabinH{};
                if (assets && !glassMesh.vertices.empty()) {
                    const MeshHandle gh = assets->acquireMesh(glassMesh, "city:carglass" + std::to_string(v));
                    glassH = gh;
                    ge = world.create();
                    InstanceGroup gg;
                    gg.mesh = gh;
                    engine::RenderMaterial gm;
                    gm.albedo = Vec3(1, 1, 1);
                    gm.metallic = 0.0f;
                    gm.roughness = 0.06f;
                    gm.opacity = glassOpacity;
                    gg.material = gm;
                    gg.renderLayer = engine::LayerSim;
                    gg.drawClass = engine::DrawClass::SimBody;
                    world.add<InstanceGroup>(ge, gg);
                    if (!seeInto) {
                        // OPAQUE GLASS that reads as glass: dark, near-mirror smooth, so the sky and the street
                        // show in it (Fresnel does the rest at grazing angles) -- no transparent pass per car.
                        go = world.create();
                        InstanceGroup og;
                        og.mesh = gh;
                        engine::RenderMaterial om;
                        om.albedo = Vec3(1.0, 1.05, 1.12);   // x the glass mesh's own dark tint, a little toward the sky
                        om.metallic = 0.15f;
                        om.roughness = 0.03f;
                        og.material = om;
                        og.renderLayer = engine::LayerSim;
                        og.drawClass = engine::DrawClass::SimBody;
                        world.add<InstanceGroup>(go, og);
                    }
                }
                // (a see-into body's cabin too -- a bus's saloon, an open car's seats: drawn always, in this matte
                // material, not in the chassis's paint)
                if (assets && !interiorMesh.vertices.empty()) {
                    gi = world.create();
                    InstanceGroup ig;
                    ig.mesh = assets->acquireMesh(interiorMesh, "city:carcabin" + std::to_string(v));
                    cabinH = ig.mesh;
                    engine::RenderMaterial im;
                    im.albedo = Vec3(1, 1, 1);
                    im.metallic = 0.0f;
                    im.roughness = 0.9f;
                    ig.material = im;
                    ig.renderLayer = engine::LayerSim;
                    ig.drawClass = engine::DrawClass::SimBody;
                    world.add<InstanceGroup>(gi, ig);
                }
                carGlassGroups_.push_back(ge);
                carGlassOpaqueGroups_.push_back(go);
                carInteriorGroups_.push_back(gi);
                carGlassMesh_.push_back(glassH);   // for a commandeered car (city_vehicles.cpp): its own glass + cabin
                carCabinMesh_.push_back(cabinH);
                carWheelMesh_.push_back(assets && !wheelMesh.vertices.empty()
                                            ? assets->acquireMesh(wheelMesh, "city:carwheel" + std::to_string(v))
                                            : MeshHandle{});
                carSeeInto_.push_back(seeInto ? 1 : 0);
                carGlassOpacity_.push_back(glassOpacity);
                carOpenSeat_.push_back(openSeat ? 1 : 0);
                carDriverSeat_.push_back(driverSeat);
                carRearHip_.push_back(rearHip);
                {   // (its seats as a group of the spot book: their rows, and riders filling them from the middle out, as
                    // people do -- the front rows, over the wheel arch and by the door, last; ADR-0577)
                    SeatPlan plan;
                    for (std::size_t s = 0; s < passengerSeats.size(); ++s) {
                        engine::SpotPlace place;
                        if (s < passengerRows.size()) {
                            place.row = static_cast<int16_t>(passengerRows[s].x);
                            place.along = static_cast<int16_t>(passengerRows[s].y);
                        } else {
                            place.row = static_cast<int16_t>(s);   // (no rows from the model: each seat alone)
                        }
                        plan.places.push_back(place);
                        plan.order.push_back(static_cast<uint32_t>(s));
                    }
                    std::stable_sort(plan.order.begin(), plan.order.end(), [&](uint32_t a, uint32_t b) {
                        return std::fabs(passengerSeats[a].z) < std::fabs(passengerSeats[b].z);
                    });
                    carSeatPlans_.push_back(std::move(plan));
                }
                carPassengerSeats_.push_back(std::move(passengerSeats));
                carPassengerFacing_.push_back(std::move(passengerFacing));
                carDoors_.push_back(std::move(doors));
                // a bus's door leaves: drawn apart from its body, which has its doorways cut out (vehicles.lua)
                std::vector<DoorLeafGroups> leaves;
                for (std::size_t li = 0; assets && li < doorLeaves.size(); ++li) {
                    const engine::CarBodyRecipe::DoorLeaf& leaf = doorLeaves[li];
                    DoorLeafGroups lg;
                    lg.slide = leaf.slide;
                    lg.paint = world.create();
                    InstanceGroup pg;
                    pg.mesh = assets->acquireMesh(leaf.body, "city:busdoor" + std::to_string(v) + "_" + std::to_string(li));
                    pg.material = carMaterial();
                    pg.renderLayer = engine::LayerSim;
                    pg.drawClass = engine::DrawClass::SimBody;
                    world.add<InstanceGroup>(lg.paint, pg);
                    if (!leaf.glass.vertices.empty()) {
                        lg.glass = world.create();
                        InstanceGroup gg;
                        gg.mesh = assets->acquireMesh(leaf.glass, "city:busdoorglass" + std::to_string(v) + "_" + std::to_string(li));
                        engine::RenderMaterial gm;   // (as the body's clear glass: a bus is seen into)
                        gm.albedo = Vec3(1, 1, 1);
                        gm.metallic = 0.0f;
                        gm.roughness = 0.06f;
                        gm.opacity = glassOpacity;
                        gg.material = gm;
                        gg.renderLayer = engine::LayerSim;
                        gg.drawClass = engine::DrawClass::SimBody;
                        world.add<InstanceGroup>(lg.glass, gg);
                    }
                    leaves.push_back(lg);
                }
                carDoorLeaves_.push_back(std::move(leaves));
                carHasRear_.push_back(hasRear ? 1 : 0);
                carHasDriver_.push_back(hasDriver ? 1 : 0);
            }

            Entity e = world.create();
            InstanceGroup g;
            g.mesh = mh;
            g.material = carMaterial();
            g.material.flags |= engine::RenderMaterial::FLAG_LAMP_STATE;   // its lenses light by the mask (ADR-0342)
            g.renderLayer = engine::LayerSim;   // debug layer toggle
            g.drawClass = engine::DrawClass::SimBody;
            // THE DISTANT FORMS (vehicles.lua `mid`, `far`): past midFrom the cheaper whole car draws instead, past
            // farFrom the far stand-in (ADR-0570), each band carried by InstanceGroup's per-instance distances; the near
            // body, its glass, its cabin and a bus's door leaves stop where the first distant form starts. The last form
            // has no distance of its own: it draws to the level's simBody distance (DrawPolicy).
            const bool hasMid = assets && !midMesh.vertices.empty() && midFrom > 0;
            const bool hasFar = assets && !farMesh.vertices.empty() && farFrom > 0 && (!hasMid || farFrom > midFrom);
            // A SHADOW PAIR (ADR-0584, ADR-0808): in the widest shadow map, 22 cm a texel, the far stand-in casts for the car
            // at any distance, and nothing nearer casts there.
            const uint32_t nearHalf = hasFar ? engine::RenderMaterial::FLAG_SHADOW_NEAR_HALF : 0u;
            Entity me{}, fe{};
            if (hasMid || hasFar) {
                const Real nearTo = hasMid ? midFrom : farFrom;
                g.drawDistance = nearTo;
                g.material.flags |= nearHalf;
                for (Entity ne : {carGlassGroups_.back(), carGlassOpaqueGroups_.back(), carInteriorGroups_.back()})
                    if (InstanceGroup* ng = ne.valid() ? world.get<InstanceGroup>(ne) : nullptr) {
                        ng->drawDistance = nearTo;
                        ng->material.flags |= nearHalf;
                    }
                if (!carDoorLeaves_.empty() && carDoorLeaves_.size() == carGroups_.size() + 1)
                    for (const DoorLeafGroups& lg : carDoorLeaves_.back())
                        for (Entity ne : {lg.paint, lg.glass})
                            if (InstanceGroup* ng = ne.valid() ? world.get<InstanceGroup>(ne) : nullptr) {
                                ng->drawDistance = nearTo;
                                ng->material.flags |= nearHalf;
                            }
            }
            if (hasMid) {
                midTriangles += static_cast<int>(midMesh.indices.size() / 3);
                ++midCount;
                me = world.create();
                InstanceGroup mg = g;
                mg.mesh = assets->acquireMesh(midMesh, "city:carmid" + std::to_string(v));
                mg.drawDistance = hasFar ? farFrom : 0;
                mg.minDistance = midFrom;
                world.add<InstanceGroup>(me, mg);
            }
            if (hasFar) {
                farTriangles += static_cast<int>(farMesh.indices.size() / 3);
                ++farCount;
                fe = world.create();
                InstanceGroup fg = g;
                fg.mesh = assets->acquireMesh(farMesh, "city:carfar" + std::to_string(v));
                fg.drawDistance = 0;
                fg.minDistance = farFrom;
                fg.material.flags = (fg.material.flags & ~nearHalf) | engine::RenderMaterial::FLAG_SHADOW_FAR_HALF | engine::RenderMaterial::FLAG_LOD_BAND;
                // (the band keeps it out of the nearer maps close by; it is whole before the distance it is drawn from)
                constexpr float kBandStart = 4.0f, kBandEnd = 2.0f;   // metres short of that
                fg.material.lodIn0 = static_cast<float>(farFrom) - kBandStart;
                fg.material.lodIn1 = static_cast<float>(farFrom) - kBandEnd;
                world.add<InstanceGroup>(fe, fg);
            }
            world.add<InstanceGroup>(e, g);
            carGroups_.push_back(e);
            sim_.poses().models.groups = static_cast<int>(carGroups_.size());
            carMidGroups_.push_back(me);
            carFarGroups_.push_back(fe);
        }

        // THE PEOPLE IN VEHICLES (ADR-0711): kit people -- the walkers' own bodies and clothes -- posed by the kit's
        // "drive" (at a car's or a bus's wheel), "ride" (astride a motorbike) and "sit" (a bus's seats) clips, origin
        // on the hip point, the point every vehicle seat names. A few looks of each, a vehicle's picked by its id.
        // (They were the SAE manikin and the old block body, two people nobody walking the street looked like; Glenn,
        // 2026-12-14: "How come they aren't the new agents? We should get rid of the old ones.")
        busStanderGroup_ = Entity{};
        driverLooks_.clear();
        riderLooks_.clear();
        busRiderLooks_.clear();
        bool anySeats = false, anyWheel = false, anyBars = false;
        for (std::size_t v = 0; v < carHasDriver_.size(); ++v) {
            if (!carHasDriver_[v]) continue;
            const bool bars = v < carSeatGeom_.size() && !carSeatGeom_[v].wheel;
            anyBars = anyBars || bars;
            anyWheel = anyWheel || !bars;
        }
        for (const std::vector<Vec3>& ps : carPassengerSeats_) anySeats = anySeats || !ps.empty();   // (a bus's riders)
        if (assets) {
            const auto looks = [&](const char* clip, const std::vector<int>& bodies, int dealt, Real drawDistance,
                                   std::vector<Entity>& out) {
                for (std::size_t i = 0; i < bodies.size(); ++i) {
                    const int outfit = static_cast<int>((dealt + i * 7) % static_cast<std::size_t>(personOutfitCount()));
                    InstanceGroup g;
                    g.mesh = assets->acquireMesh(buildVehicleSeatedPersonMesh(outfit, bodies[i], clip),
                                                 std::string("city:") + clip + "_look" + std::to_string(i));
                    // (a person's matte cloth and skin, as every walker: in the cars' half-metal paint they read as grey
                    // upholstery in the shade of a cabin, ADR-0709)
                    g.material = pedMaterial();
                    g.renderLayer = engine::LayerSim;
                    g.drawClass = engine::DrawClass::SimBody;
                    g.drawDistance = drawDistance;
                    out.push_back(world.create());
                    world.add<InstanceGroup>(out.back(), g);
                }
            };
            // (nobody under age drives; a bus's riders are anyone)
            if (anyWheel) looks("drive", {kKitAdult, kKitAdult, kKitElder, kKitAdult, kKitAdult, kKitElder}, 3, 0, driverLooks_);
            if (anyBars) looks("ride", {kKitAdult, kKitAdult, kKitAdult, kKitAdult}, 5, 0, riderLooks_);
            if (anySeats)
                looks("sit", {kKitAdult, kKitElder, kKitAdult, kKitChild, kKitAdult, kKitAdult, kKitElder, kKitAdult}, 1, 160.0,
                      busRiderLooks_);
        }
        if (assets && anySeats) {
            // ...and those who found no seat free, standing in the aisle (ADR-0577)
            busStanderGroup_ = world.create();
            InstanceGroup sg;
            sg.mesh = pedMesh;
            sg.material = pedMaterial();
            sg.renderLayer = engine::LayerSim;
            sg.drawClass = engine::DrawClass::SimBody;
            sg.drawDistance = 160.0;
            world.add<InstanceGroup>(busStanderGroup_, sg);
        }
        // THE BUSES' SEATS FOR THEIR RIDERS TO BOOK (ADR-0577): a bus's model's seats, by the model it is drawn as
        {
            engine::World* w = &world;
            sim_.setBusSeats([this, w](Entity bus) -> const SeatPlan* {
                const CityCarBody* body = w->get<CityCarBody>(bus);
                if (!body) return nullptr;
                const int v = parkedVariant(body->slot, body->type);
                return v >= 0 && v < static_cast<int>(carSeatPlans_.size()) ? &carSeatPlans_[static_cast<std::size_t>(v)] : nullptr;
            });
        }
        // FLEET VERDICT — loud, unmissable, once per build. "Why is the city
        // using the OLD cars?" was asked twice while terminal probes showed the
        // script loading fine; this line settles it from the user's own console.
        int scriptedCount = 0;
        for (const auto& lights : carLights_)
            if (!lights.empty()) ++scriptedCount;   // markers only from Lua
        if (params_.vehicleScript.empty())
            LOG_WARN << "[citysim] fleet: NO CARS — this level ships no vehicle "
                        "catalogue (set citysim.vehicles, or cars: 0 to mean it)";
        else if (scriptedCount == 0)
            LOG_ERROR << "[citysim] fleet: NO CARS — a vehicles script is "
                         "configured but produced 0 bodies";
        else
            LOG_INFO << "[citysim] fleet: " << scriptedCount << "/"
                     << fleetVariants
                     << " scripted car bodies (vehicles.lua), "
                     << fleetTriangles / std::max(1, scriptedCount)
                     << " tris/car avg; " << midCount << " mid-range bodies, "
                     << midTriangles / std::max(1, midCount) << " tris avg; " << farCount << " far stand-ins, "
                     << farTriangles / std::max(1, farCount) << " tris avg";
        {   // (which models can be seen into: a model with no cabin keeps opaque glass, its driver unseen)
            std::string none;
            for (std::size_t v = 0; v < carInteriorGroups_.size(); ++v)
                if (!carInteriorGroups_[v].valid() && v < carHasDriver_.size() && carHasDriver_[v] &&
                    !(v < carSeatGeom_.size() && !carSeatGeom_[v].wheel))
                    none += " " + std::to_string(v) + (v < carDrivable_.size() ? "(" + carDrivable_[v] + ")" : "");
            if (!none.empty()) LOG_WARN << "[citysim] fleet: no cabin to see into (driver never seen) in slots" << none;
        }
    }
    pedGroup_ = world.create();
    { InstanceGroup g; g.mesh = pedMesh; g.material = pedMaterial();
      g.renderLayer = engine::LayerSim; g.drawClass = engine::DrawClass::SimBody;
      world.add<InstanceGroup>(pedGroup_, g); }
    // the mid-range band's stand-ins: the box person (RT_NO_FAR_BAND=1: none). (Its two-box cars, one per body slot,
    // stood in for the old driving's far cars: gone with it, ADR-0461.)
    farPedGroup_ = Entity{};
    if (assets && !std::getenv("RT_NO_FAR_BAND")) {
        farPedGroup_ = world.create();
        { InstanceGroup g; g.mesh = pedMesh; g.material = pedMaterial();
          g.renderLayer = engine::LayerSim; g.drawClass = engine::DrawClass::SimBody;
          world.add<InstanceGroup>(farPedGroup_, g); }
    }
    if (assets) {
        pedSeatedGroup_ = world.create();
        InstanceGroup g; g.mesh = assets->acquireMesh(buildSeatedPersonMesh(0), "city:ped_seated"); g.material = pedMaterial();
        g.renderLayer = engine::LayerSim; g.drawClass = engine::DrawClass::SimBody;
        world.add<InstanceGroup>(pedSeatedGroup_, g);
        indoorSitGroup_ = world.create();
        world.add<InstanceGroup>(indoorSitGroup_, g);
        pedGroundGroup_ = world.create();
        InstanceGroup gs = g;
        gs.mesh = assets->acquireMesh(buildGroundSittingPersonMesh(0), "city:ped_ground_sit");
        world.add<InstanceGroup>(pedGroundGroup_, gs);
        for (int v = 0; v < engine::kLiePoses; ++v) {
            pedLieGroups_[static_cast<std::size_t>(v)] = world.create();
            InstanceGroup gl = g;
            gl.mesh = assets->acquireMesh(buildLyingPersonMesh(0, v), "city:ped_lie" + std::to_string(v));
            world.add<InstanceGroup>(pedLieGroups_[static_cast<std::size_t>(v)], gl);
        }
        for (int k = 0; k < 2; ++k) {   // THE BOARDS under riders in the crowd and the far band
            crowdBoardGroups_[k] = world.create();
            InstanceGroup bg = g;
            bg.mesh = assets->acquireMesh(k == 0 ? engine::buildSkateboard() : engine::buildScooter(),
                                          k == 0 ? "city:skateboard" : "city:scooter");
            bg.material.albedo = Vec3(1, 1, 1);
            world.add<InstanceGroup>(crowdBoardGroups_[k], bg);
        }
        engine::FurnitureDrawCache beachDraw;
        for (uint32_t c = 0; c < 8; ++c)
            for (auto [pc, groups] : {std::pair<engine::Piece, std::vector<Entity>*>{engine::Piece::BeachTowel, &towelGroups_[c]},
                                      {engine::Piece::BeachUmbrella, &umbrellaGroups_[c]}}) {
                engine::PlacedPiece pp;
                pp.piece = static_cast<uint8_t>(pc);
                pp.variant = c;
                engine::spawnFurnitureGroups(world, *assets, nullptr, beachDraw, {pp}, Vec3(0.80, 0.78, 0.75), 250.0, *groups);
                for (Entity e : *groups) world.get<InstanceGroup>(e)->transforms.clear();
            }
        indoorBodyGroup_ = world.create();
        InstanceGroup b = g;
        // a kit person standing, as the seated ones are (the six blocks are the far crowd's, never someone in the room)
        b.mesh = assets->acquireMesh(buildKitPersonMesh(0, kKitAdult, "stand", 0), "city:indoor_stand");
        world.add<InstanceGroup>(indoorBodyGroup_, b);
    }
    for (int s = 0; s < kLensColourCount; ++s) {
        signalGroups_[s] = world.create();
        InstanceGroup g;
        g.mesh = lensMesh;
        g.material = signalMaterial(static_cast<LensColour>(s));
        g.renderLayer = engine::LayerSim;   // debug layer toggle
        g.drawClass = engine::DrawClass::Effect;
        world.add<InstanceGroup>(signalGroups_[s], g);
    }

    // THE SIGNAL POLES ARE THE CITY'S (device: "place the stop lights when we build the city ... the simulation
    // should use it"): the loader's StreetFurniture plan, over the SAME street map, stands one pole and head per arm
    // of every junction whose stated control the poles stand for (the road model's: junctionLit, ADR-0421), each head
    // attached to its arm. This system adopts the sites and the already-spawned post group and lights the heads from
    // the new driving's lamps (ADR-0456); it places no pole of its own (it once did, by the old signal clock's
    // links, where the loader had placed none).
    signalSites_.clear();
    signalHeads_.clear();
    headsModel_ = nullptr;
    headJunctions_.clear();
    engine::Entity adoptedPosts{};
    world.each<engine::StreetFurniture>([&](Entity, engine::StreetFurniture& f) {
        if (f.signalPoles.empty() || !signalSites_.empty()) return;
        for (const engine::StreetFurniture::Signal& s : f.signalPoles) {
            SignalSite st;
            st.base = s.base;
            st.face = s.face;
            st.side = Vec3(s.face.z, 0, -s.face.x);   // rightOf(face): road centre
            st.yaw = std::atan2(s.face.x, s.face.z);
            signalSites_.push_back(st);
            // the loader's post instances, in its order (a shared pole has none): one head each
            if (s.shared) continue;
            SignalHead h;
            h.city = s.city;
            h.junction = s.junction;
            h.arm = s.arm;
            // its arrow lens beside the head, on the side its turn goes: the far turn's toward the road's middle
            // (`side`: traffic keeps left, so the turn across the oncoming stream turns that way), the near turn's
            // the other
            const Mat4 lens = signalLensPose(st);
            h.arrowLens[0] = Mat4::trs(st.side * kArrowLensOffset, Quat(), Vec3(1, 1, 1)) * lens;
            h.arrowLens[1] = Mat4::trs(st.side * -kArrowLensOffset, Quat(), Vec3(1, 1, 1)) * lens;
            signalHeads_.push_back(h);
        }
        adoptedPosts = f.postGroup;
    });

    if (adoptedPosts.valid()) {
        signalPostGroup_ = adoptedPosts;   // loader owns the geometry
    } else {
        signalPostGroup_ = world.create();   // none placed: an empty group (nothing stands, nothing lights)
        InstanceGroup g;
        g.material = signalPostMaterial();
        g.renderLayer = engine::LayerSim;
        g.drawClass = engine::DrawClass::Furniture;
        world.add<InstanceGroup>(signalPostGroup_, g);
    }
    // ONE MODEL, ITS STATE A NUMBER: the head's own lamps light by the state each instance carries (mesh.vert,
    // FLAG_SIGNAL_STATE) -- no lens geometry rebuilt or pushed per signal per bake
    if (InstanceGroup* pg = world.get<InstanceGroup>(signalPostGroup_)) {
        pg->material.flags |= engine::RenderMaterial::FLAG_SIGNAL_STATE;
        if (pg->transforms.size() != signalHeads_.size()) {
            LOG_WARN << "[citysim] signal posts " << pg->transforms.size() << " vs " << signalHeads_.size()
                     << " heads: lamps unlit";
            signalHeads_.clear();
        }
    }

    // Curbside bay markings (R6b): one white outline instanced per bay —
    // two end ticks + the outer edge line of a 6.24 m parallel bay, riding just
    // above the asphalt. Local +Z = along the bay (like cars).
    //
    // The mesh is authored in BAND-WIDTH UNITS across (x in [-0.5, +0.5]) and the
    // instance scales x by the bay's Parking-band width, so the paint always ends
    // exactly where the band does. It used to be a fixed 2.2 m box hung 1.05 m
    // inside a hardcoded kerb line, whose outer edge lapped ~7 cm onto the
    // sidewalk — the "half on the sidewalk" Glenn saw.
    {
        engine::RenderMesh bay;
        const Vec3 white(0.85, 0.85, 0.85);
        auto stripe = [&](Real x0, Real z0, Real x1, Real z1) {
            MeshBuilder::emitQuad(bay, Vec3(x0, 0, z0), Vec3(x1, 0, z0),
                                  Vec3(x1, 0, z1), Vec3(x0, 0, z1),
                                  Vec3(0, 1, 0), white);
        };
        stripe(-0.49, 3.0, 0.49, 3.12);     // front tick
        stripe(-0.49, -3.12, 0.49, -3.0);   // back tick
        stripe(0.43, -3.12, 0.49, 3.12);    // outer (curb-side) edge line
        MeshHandle bayMesh{};
        if (assets) bayMesh = assets->acquireMesh(bay, "city:parkbay");
        parkBayGroup_ = world.create();
        InstanceGroup g;
        g.mesh = bayMesh;
        g.material.albedo = Vec3(1, 1, 1);
        g.material.roughness = 0.92f;
        g.renderLayer = 0;
        // Thousands of separate instances, so the per-instance distance cull in
        // RenderSystem actually bites here.
        g.drawClass = engine::DrawClass::GroundPaint;
        // WHICH SPACES ARE PAINTED: the ones this level's cars park in (ADR-0439): where the driving drives, THE ROAD
        // MODEL'S kerb spaces (RoadModel::kerbSpacesOf: stated once, asked here), each outline where a car in the space
        // stands (kerbSpacePose). Where it does not, none (the old driving's own bays were painted there until ADR-0461).
        const engine::RoadModel* spacesOf =
            sim_.drivingHost().active() && sim_.driving() ? sim_.driving()->model() : nullptr;
        // The outline mesh above is drawn for a space this long (its ticks 3.12 m either side of the middle); a space of
        // another length stretches it, so the ticks keep their place in the space.
        constexpr Real kOutlineDrawnFor = 7.0;
        if (spacesOf) {
            for (std::size_t s = 0; s < spacesOf->streets.size(); ++s)
                for (const engine::KerbSpace& space : spacesOf->kerbSpacesOf(engine::ModelStreetId(static_cast<uint32_t>(s)))) {
                    engine::KerbSpacePose pose;
                    if (!spacesOf->kerbSpacePose(space, pose)) continue;
                    // (the mesh's +x is the kerb side of a car facing +z, as for a bay: the outer line lies along the kerb)
                    const Real y = groundAt(pose.at.x, pose.at.y) + engine::kRoadMarkLift;
                    g.transforms.push_back(Mat4::trs(Vec3(pose.at.x, y, pose.at.y),
                                                     Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(pose.facing.x, pose.facing.y)),
                                                     Vec3(space.width, 1, space.length / kOutlineDrawnFor)));
                }
        }
        // ON THE ROAD ITSELF (ADR-0793): the outlines cut along the road's own triangles, as the lanes' paint is.
        // Placed level at the height of a space's middle, an outline hovered wherever the road slopes or cambers. The
        // group then only lists the spaces, with no mesh of its own to draw.
        if (assets && layOutlinesOnRoad(world, *assets, bay, g)) g.mesh = MeshHandle{};
        refreshBounds(&g);
        layOutByArea(g);   // (area by area: the renderer passes over the areas it cannot see, ADR-0587)
        world.add<InstanceGroup>(parkBayGroup_, g);
    }

    // (Stop bars, crosswalks and lane arrows are the lanes builder's, painted into its deck (ADR-0108); this bridge
    // drew a second set of floating quads from the graph, angles guessed, until ADR-0293.)

    // Hand the sim the pole foot positions (XZ) as static obstacles, so pedestrians
    // on the sidewalk steer around the signal poles and never stand inside one.
    {
        // (the placed poles, in the loader's order; a shared pole once per arm it serves)
        std::vector<engine::Vec2> poles;
        for (const SignalSite& st : signalSites_) poles.push_back(engine::Vec2(st.base.x, st.base.z));
        const std::size_t poleCount = poles.size();
        sim_.setStaticObstacles(std::move(poles));
        // ...and the street's FURNITURE: everything placed outdoors and drawn as furniture -- a bus stop's pole and
        // bench, lamps, signs, benches, a cafe's tables (Glenn: "the npcs probably need to recognize vehicles and
        // furniture as obstacles to avoid"). Each as a point with a body's clearance: the lean steers round it, the
        // push-out keeps a walker from standing in it. (Interiors stream in later and are not here: nobody walks the
        // pavement inside.)
        std::vector<engine::Vec2> furniture;
        world.each<engine::InstanceGroup>([&](Entity, engine::InstanceGroup& g) {
            if (g.drawClass != engine::DrawClass::Furniture) return;
            // (a MERGED mesh -- the street-name blades, the shop signs -- is one identity instance: not a thing on
            // the pavement at the world's origin)
            if (g.transforms.size() == 1 && std::fabs(g.transforms[0].m[0][3]) + std::fabs(g.transforms[0].m[2][3]) < 1e-6) return;
            for (const Mat4& m : g.transforms) furniture.push_back(engine::Vec2(m.m[0][3], m.m[2][3]));
        });
        world.each<engine::Transform, engine::Renderable>([&](Entity, engine::Transform& t, engine::Renderable& r) {
            if (r.drawClass == engine::DrawClass::Furniture) furniture.push_back(engine::Vec2(t.position.x, t.position.z));
        });
        sim_.addStaticObstacles(furniture, 0.75);
        // ...and the STREET TREES in their pits (drawn as scenery, so not furniture above: walkers went straight through
        // them, #406; Glenn: "he's really hellbent on walking into the path of every tree on the street"). A pit is
        // 1.4 m square: its half for clearance
        std::size_t treeCount = 0;
        world.each<engine::StreetFurniture>([&](Entity, engine::StreetFurniture& f) {
            std::vector<engine::Vec2> trees;
            trees.reserve(f.streetTrees.size());
            for (const Vec3& t : f.streetTrees) trees.push_back(engine::Vec2(t.x, t.z));
            sim_.addStaticObstacles(trees, 0.7);
            treeCount += trees.size();
        });
        // ...and the walls and posts of the kerb props that stand by their own shapes (a bus shelter, ADR-0575): a point
        // every 0.8 m along each, with a narrow clearance, so a walker goes round the shelter, not through its glass
        {
            std::vector<engine::Vec2> walls;
            for (const auto& q : propObstacles_) walls.push_back(engine::Vec2(q[0], q[1]));
            sim_.addStaticObstacles(walls, 0.3);   // (a seat on the bench is 0.33 m from the back wall's line)
            furniture.insert(furniture.end(), walls.begin(), walls.end());
        }
        LOG_INFO << "[citysim] walkers steer round " << sim_.staticObstacleCount() << " static obstacles ("
                 << poleCount << " signal poles, " << furniture.size() << " pieces of street furniture, " << treeCount
                 << " street trees)";
    }

    // Crosswalks are painted into the ROAD TEXTURE now (ADR-0062): the road mesher
    // bakes a set-back "metres past the junction mouth" coordinate into the
    // carriageway UV, and the RoadMarkings shader stripes the zebra band there — so
    // it's part of the road surface, set back on the approach, and never a floating
    // decal overlapping the centreline. The decal group stays empty. (Where a crosswalk IS is the road model's,
    // ModelCrosswalk, ADR-0452: the guessed "crosswalk centres" once kept here, read by nobody, are gone.)
    crosswalkGroup_ = world.create();
    world.add<InstanceGroup>(crosswalkGroup_, InstanceGroup{});   // empty: road paints the bars

    // Debug widgets (ADR-0061): per-agent footprint ring (one group per behaviour
    // state, coloured) + a forward trajectory arrow. The groups always exist so a
    // key can toggle them at runtime; they stay empty unless debugWidgets_ is on.
    {
        MeshHandle ringMesh{}, arrowMesh{}, stripMesh{};
        MeshHandle wedgeMesh{};
        if (assets) {
            ringMesh = assets->acquireMesh(ringXZ(), "city:dbgring");
            arrowMesh = assets->acquireMesh(arrowXZ(), "city:dbgarrow");
            stripMesh = assets->acquireMesh(stripXZ(), "city:dbglane");
            // The half-angle is baked into the wedge; the instance scale carries only the range.
            wedgeMesh = assets->acquireMesh(wedgeXZ(kPedConeHalfAngle), "city:dbgwedgeped");
        }
        const int stateCount = static_cast<int>(Agent::State::Count);
        for (int s = 0; s < stateCount; ++s) {
            footprintGroups_[s] = world.create();
            InstanceGroup g;
            g.mesh = ringMesh;
            g.material = widgetMaterial(stateColor(static_cast<Agent::State>(s)));
            world.add<InstanceGroup>(footprintGroups_[s], g);
        }
        forwardGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = arrowMesh;
            g.material = widgetMaterial(Vec3(0.15, 0.85, 0.95));   // cyan trajectory
            world.add<InstanceGroup>(forwardGroup_, g);
        }
        visionGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = wedgeMesh;
            g.material = widgetMaterial(kConeTint);
            world.add<InstanceGroup>(visionGroup_, g);
        }
        navLinkGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = stripMesh;
            g.material = widgetMaterial(kNavTint);
            world.add<InstanceGroup>(navLinkGroup_, g);
        }
        navNodeGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = ringMesh;
            g.material = widgetMaterial(kNavTint);
            world.add<InstanceGroup>(navNodeGroup_, g);
        }
        // City-plan outlines (ADR-0066): BLOCKS in magenta, LOTS in amber — the
        // "blocks → lots → buildings" story drawn on the ground, same painted-
        // outline style as the rest of the widgets.
        blockGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = stripMesh;
            g.material = widgetMaterial(Vec3(0.85, 0.30, 0.85));
            world.add<InstanceGroup>(blockGroup_, g);
        }
        lotGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = stripMesh;
            g.material = widgetMaterial(Vec3(0.95, 0.80, 0.25));
            world.add<InstanceGroup>(lotGroup_, g);
        }
        // Collider prisms (device: "a physics hull visualizer"): each building's
        // plan-prism collider drawn as its EXACT volume — a rim loop at the
        // prism base and top (ground strips at explicit heights) plus vertical
        // corner posts. Hot orange so a missing/short prism reads instantly.
        colliderStripGroup_ = world.create();
        {
            InstanceGroup g;
            g.mesh = stripMesh;
            g.material = widgetMaterial(Vec3(1.0, 0.45, 0.10));
            world.add<InstanceGroup>(colliderStripGroup_, g);
        }
        colliderPostGroup_ = world.create();
        {
            InstanceGroup g;
            if (assets) g.mesh = assets->acquirePrimitive("box", Vec3(1, 1, 1));
            g.material = widgetMaterial(Vec3(1.0, 0.45, 0.10));
            world.add<InstanceGroup>(colliderPostGroup_, g);
        }
    }

    // Bake the walk-point view ONCE (the "nav" layer: the sim's walk points, city_walk_points.h, each a short strip
    // along its walk) -- it depends only on the points, so unlike the per-agent widgets it never rebakes per frame.
    // syncGroups copies the cached transforms in (HUD on) or leaves the groups empty (HUD off). The bake uses no sim
    // RNG, so determinism is untouched.
    navLinkBake_.clear();
    navNodeBake_.clear();
    {
        const WalkPointMap& pts = sim_.walkPoints();
        for (int n = 0; n < pts.nodeCount(); ++n) {
            const Vec2 p = pts.nodes[static_cast<std::size_t>(n)], d = pts.along[static_cast<std::size_t>(n)];
            navLinkBake_.push_back(Mat4::trs(Vec3(p.x, groundAt(p.x, p.y) + 0.04, p.y),
                                             Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(d.x, d.y)), Vec3(0.15, 1, 2.0)));
            navNodeBake_.push_back(Mat4::trs(Vec3(p.x, groundAt(p.x, p.y) + 0.04, p.y), Quat(), Vec3(0.6, 1, 0.6)));
        }
    }

    // The CITY-PLAN outlines bake the first time they are shown (bakePlanOutlines): a
    // debug view that is off by default should not hold ~40 MB of GPU mesh (ADR-0096).
    assets_ = assets;
    planBaked_ = false;
    blockBake_.clear();
    lotBake_.clear();

    // Bake the COLLIDER-PRISM outlines once (device: "a physics hull
    // visualizer"): the exact Jolt volumes — a rim loop at each prism's world
    // base and top plus vertical corner posts. Heights are ABSOLUTE (they're
    // the collider's own), not ground-sampled.
    colliderStripBake_.clear();
    colliderPostBake_.clear();
    {
        auto rimLoop = [&](const engine::Poly2& poly, Real y) {
            const std::size_t n = poly.size();
            for (std::size_t i = 0; i < n; ++i) {
                Vec2 a = poly[i], b = poly[(i + 1) % n];
                Vec2 d(b.x - a.x, b.y - a.y);
                Real len = std::sqrt(d.x * d.x + d.y * d.y);
                if (len < 1e-6) continue;
                Real yaw = std::atan2(d.x, d.y);
                colliderStripBake_.push_back(Mat4::trs(
                    Vec3(a.x, y, a.y), Quat::fromAxisAngle(Vec3(0, 1, 0), yaw),
                    Vec3(0.14, 1, len)));
            }
        };
        world.each<engine::CityPlanDebug>([&](Entity, engine::CityPlanDebug& plan) {
            for (const engine::CityPlanDebug::Prism& pr : plan.prisms) {
                if (pr.plan.size() < 3) continue;
                rimLoop(pr.plan, pr.y0);
                rimLoop(pr.plan, pr.y1);
                const Real h = pr.y1 - pr.y0;
                if (h <= 0) continue;
                for (const Vec2& v : pr.plan)
                    colliderPostBake_.push_back(Mat4::trs(
                        Vec3(v.x, pr.y0 + h * 0.5, v.y), Quat(),
                        Vec3(0.12, h, 0.12)));
            }
        });
    }

    // Per-agent speed history for the brake-light hard-decel test (ADR-0065
    // follow-up); seeded to the warmed-up speed so the first bake sees no spurious
    // deceleration.
    drawCache_.clear();   // (an agent's speed history seeds on its first look: AgentDrawCache::fresh)

    // THE MARKERS AND THE RESIDENT WITH THE AGENT BRAIN (ADR-0441; city_brain.h), on a level that states any and that
    // the new driving drives. Last, once the city is seeded: seeding puts every walker where its day has it, and the
    // resident is put at their home marker after that.
    // THE CITY'S OWN HOUSEHOLDS (ADR-0490; brain_people.h), added to what the level states
    std::vector<engine::CityMarker> markers = params_.markers;
    std::vector<engine::CityResident> residents = params_.residents;
    std::vector<engine::CityHousehold> households = params_.households;
    std::vector<int> residentAgents;   // (empty: the level's own residents only, each the next walker)
    // (ADR-0494: on a level with no driving too, where they walk and ride and nobody has a car)
    const bool driven = sim_.driving() && sim_.driving()->model() && sim_.drivingHost().active();
    if (params_.brainPeople != 0 && sim_.roads() && sim_.roads()->built) {
        // WHERE PEOPLE CAN WALK TO AND FROM: the part of the walks a walker can get round that a place's stand joins
        // (CitySim::walkJoin, the very join a walk from or to it starts and ends by: the brain sends its people to their
        // places' stands). Their trips on foot stay within it (an island's towns are a part each, joined by train);
        // the households are counted by it (ADR-0563). Was the street map's walking network, which walked nobody after
        // #306 piece 6 W3 (ADR-0480).
        // ...and, for a home, where the households' cars can be parked: the kerb spaces the brain offers (the one list,
        // kerbSpacesOffered), kept to those beside lanes in a part of the road every vehicle class drives, any such
        // part of kSmallestTripPart lanes or more, not the largest alone (ADR-0563: a town cut off from the rest by road
        // still has its cars, driven within it; driving/trip_places.h; the brain, with the level's drivableSpacesOnly,
        // keeps those of the car's own class, so these are among them); as many of them free as its household has cars, which the home then holds, each car
        // naming its space (ADR-0493: there is no least number of spaces a home must have; a household has the cars it
        // can park)
        const engine::RoadModel& model = driven ? *sim_.driving()->model() : *sim_.roads();
        // (the households' cars hold the kerb spaces dealt them with the households: CitySim::assignPlaces, ADR-0573)
        const auto onFoot = [&](Vec2 p, const engine::RoadFrontage&) {
            engine::WalkPoint joined;
            uint32_t part = 0;
            return sim_.walkJoin(p, joined, &part) ? static_cast<int>(part) : -1;
        };
        {
            BrainPeople made;
            std::string err;
            if (!brainPeopleFromHouseholds(sim_, places_, model,
                                           params_.brainPeople < 0 ? std::numeric_limits<int>::max() : params_.brainPeople, onFoot, params_.seed, made, &err,
                                           params_.brainHouseholds)) {
                LOG_WARN << "[citysim] the brain's people from the households: " << err;
            } else {
                LOG_INFO << "[citysim] the brain's people from the households: " << made.describe();
                // (the level's own residents first, each the next walker not one of these)
                if (!residents.empty()) {
                    std::vector<bool> taken(sim_.agents().size(), false);
                    for (const int a : made.agents) taken[static_cast<std::size_t>(a)] = true;
                    for (std::size_t i = 0; i < sim_.agents().size() && residentAgents.size() < residents.size(); ++i) {
                        const Agent& a = sim_.agents()[i];
                        if (!taken[i] && !a.released && !a.playerControlled) residentAgents.push_back(static_cast<int>(i));
                    }
                }
                markers.insert(markers.end(), made.markers.begin(), made.markers.end());
                residents.insert(residents.end(), made.residents.begin(), made.residents.end());
                households.insert(households.end(), made.households.begin(), made.households.end());
                residentAgents.insert(residentAgents.end(), made.agents.begin(), made.agents.end());
            }
        }
    }
    if ((!markers.empty() || !residents.empty()) && ((sim_.driving() && sim_.drivingHost().active()) || params_.brainPeople != 0)) {
        std::string brainReport;
        if (sim_.startBrain(world, markers, residents, households, residentAgents, drivingClassOfSlot, &brainReport,
                            params_.drivableSpacesOnly, &places_))
            LOG_INFO << "[citysim] agent brain: " << brainReport;
        else
            LOG_WARN << "[citysim] agent brain: no markers and no resident on this level: " << brainReport;
    }

    built_ = true;
    syncGroups(world);
    return true;
}

// (The four-wheel fit and its tilt low-pass are the sim's: CityPoses::bodyOnWheels, smoothUp, city_poses.cpp.)

Mat4 CityRenderSystem::agentPose(const Agent& a) const {
    // A WALKER is the sim's walker pose (city_poses.h): the drawing calls it. (Every agent is one since ADR-0461: the
    // cars are entities, drawn by syncCarEntities where their CityCarPose is.)
    return sim_.poses().walkerPose(sim_, a, params_.pedSize.y);
}

std::vector<Vec3> CityRenderSystem::carGroupHalfExtents() const { return sim_.poses().halfExtents(sim_); }

Mat4 CityRenderSystem::signalLensPose(const SignalSite& st) {
    // Level with the green lamp of the three-lamp head (mirror of street_kit::emitTrafficSignal): the head hangs at
    // the arm end (along `side`), red on top / amber / green on the bottom, lenses on the facing side.
    engine::SignalParams sp;
    Vec3 headTop = st.base + Vec3(0, sp.armHeight - 0.1, 0) + st.side * (sp.armLength - 0.2);
    Vec3 headCenter = headTop + Vec3(0, -0.55, 0);
    constexpr Real kGreenSlot = -0.42;
    // the head's lamp discs stand 0.22 m out and are 0.06 thick (street_kit::emitTrafficSignal): the plate's back
    // face 1 cm in front of them, turned the way the head faces
    Vec3 p = headCenter + Vec3(0, kGreenSlot, 0) + st.face * 0.27;
    return Mat4::trs(p, Quat::fromAxisAngle(Vec3(0, 1, 0), st.yaw), Vec3(1, 1, 1));
}

// THE NUMBER A POST INSTANCE CARRIES FOR ITS HEAD'S FACE (mesh.vert FLAG_SIGNAL_STATE: 0 none, 1 green, 2 amber,
// 3 red), from what the new driving's lamps show there (driving::headAt).
int CityRenderSystem::headFaceNumber(driving::Lamp face) {
    switch (face) {
    case driving::Lamp::Green:
    case driving::Lamp::GreenArrow: return 1;
    case driving::Lamp::Yellow: return 2;
    case driving::Lamp::Red:
    case driving::Lamp::RedMayTurn: return 3;
    case driving::Lamp::Dark: return 0;
    }
    return 0;
}

driving::HeadShows CityRenderSystem::signalHeadShows(std::size_t head) const {
    const driving::Driving* d = sim_.drivingHost().active() ? sim_.driving() : nullptr;
    if (!d || !d->lightsRun() || !d->roads() || d->model() != headsModel_ || head >= headJunctions_.size())
        return driving::HeadShows{};
    return driving::headAt(*d->roads(), d->rightOfWay(), headJunctions_[head],
                           static_cast<uint32_t>(signalHeads_[head].arm), d->clockSeconds());
}

void CityRenderSystem::tieSignalHeads(World& world) {
    // Where the new driving drives (its model is one city of the level's road model), each head attached to an arm
    // of that city's junctions shows the lamps of the lane level's junction there; elsewhere it is dark (ADR-0456).
    const driving::Driving* d = sim_.drivingHost().active() ? sim_.driving() : nullptr;
    const engine::RoadModel* model = d ? d->model() : nullptr;
    if (model == headsModel_ && headJunctions_.size() == signalHeads_.size()) return;
    headsModel_ = model;
    headJunctions_.assign(signalHeads_.size(), engine::JunctionId());
    if (!model) return;
    int city = -1;
    world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& rm) {
        for (std::size_t c = 0; c < rm.cities.size() && city < 0; ++c)
            if (rm.cities[c].get() == model) city = static_cast<int>(c);
    });
    if (city < 0) return;
    int tied = 0;
    for (std::size_t k = 0; k < signalHeads_.size(); ++k) {
        const SignalHead& h = signalHeads_[k];
        if (h.city != city || h.junction < 0 || h.arm < 0) continue;
        headJunctions_[k] = model->laneJunctionOf(engine::ModelJunctionId(static_cast<uint32_t>(h.junction)));
        tied += headJunctions_[k].valid() ? 1 : 0;
    }
    LOG_INFO << "[citysim] signal heads lit by the new driving's lamps: " << tied << " of " << signalHeads_.size();
}

// Bake the emissive car lamps (ADR-0065 follow-up). Same shape as the signal
// lenses: clear each per-kind group, then for every DRAWN car push a small
// emissive box at each lit lamp marker's WORLD pose. Only the lit lamps are
// pushed, so a phase change (headlights on at dusk, brakes on braking) just moves
// transforms between batches — cheap, a handful of quads per car, rebuilt per step.
// THE LAMPS ARE THE BODY'S (ADR-0342, #186): each drawn car's lit lamps as a mask on its body instance (the bottom
// row, FLAG_LAMP_STATE), lighting the lenses the body was built with. They were emissive boxes pushed at the lamp
// markers in their own groups -- a second thing to keep in step with the body, and when it was not, headlights hung
// in the air over a parked car (ADR-0341) or glowed inside a bus.
void CityRenderSystem::syncCarLamps(World& world) {
    trafficLights_.clear();
    static const int headKind = engine::lightKindId("headlight");
    static const int tailKind = engine::lightKindId("tail_light");
    static const int brakeKind = engine::lightKindId("brake_light");

    const bool drawCars = !carGroups_.empty();

    // Turn signals blink off the SIM clock — deterministic (~1.5 Hz, 50% duty), so
    // the bake is reproducible and headless-testable. A render-time wall clock
    // would be acceptable too (a non-deterministic blink is fine per the ADR), but
    // the sim clock keeps determinism intact.
    // (the new driving's cars blink off ITS clock: the agent sim's does not run in a level with nobody walking -- the
    // traffic lab -- and an indicator read off it stayed lit without blinking)
    const bool blinkOn = engine::lampBlinkOn(sim_.driving() ? static_cast<Real>(sim_.driving()->clockSeconds())
                                                              : sim_.seconds());
    std::unordered_map<int, uint32_t> masks;   // the lit lamps of each drawn car, by its key in carAgentIds_
    // Darkness from the SUN where a render view has staged one (the
    // viewer), else from the sim's own clock (headless/offline). The two
    // clocks are NOT synced, which is why traffic used to keep its
    // headlights off all night while the player's car had them on.
    const bool dark = solarStaged_
                          ? solarElevation_ < engine::kLampDuskSunY
                          : clockIsDark(sim_.timeOfDay());
    // A CAR'S LAMPS AS LIGHTS (ADR-0362): a beam from each headlight marker of variant `v`'s body, a red glow behind
    // each tail lamp (brighter braking), the body drawn at `body`; LightSystem picks which cars are lit
    const auto lampLights = [&](const Mat4& body, int v, const engine::VehicleLamps& lamps, uint32_t group) {
        const Vec3 fwd = normalize(body.transformDirection(Vec3(0, 0, 1)));
        const Vec3 beamDir = normalize(fwd + Vec3(0, -0.14, 0));
        for (const LampMarker& lm : carLights_[static_cast<std::size_t>(v)]) {
            engine::LightCandidate c;
            c.group = group;
            if (lamps.head && lm.name.rfind("headlight", 0) == 0) {
                c.kind = headKind;
                c.position = body.transformPoint(lm.pos) + fwd * 0.25;
                c.direction = beamDir;
            } else if (lm.name.rfind("taillight", 0) == 0) {
                c.kind = lamps.brake ? brakeKind : tailKind;
                c.position = body.transformPoint(lm.pos) - fwd * 0.3;
            } else {
                continue;
            }
            trafficLights_.push_back(c);
        }
    };

    // THE CARS, which are entities (ADR-0444, ADR-0453): lit from the driving's own braking (its acceleration, or held
    // at rest; its indicator from Driving::signalSide), while on a trip (a car at rest is dark (ADR-0341):
    // standing in its space, or left in a lane)
    if (drawCars && sim_.driving()) {
        world.each<CityCarBody, CityCarLink, CityCarOnLane>([&](Entity e, CityCarBody& body, CityCarLink& link, CityCarOnLane& lane) {
            AgentDrawCache& dc = drawCache(entityCarKey(body.id));
            const Real prev = dc.fresh ? lane.speed : dc.prevSpeed;
            dc.prevSpeed = lane.speed;
            dc.fresh = false;
            const int v = parkedVariant(body.slot, body.type);
            const int key = entityCarDrawKey(body, link);
            const CityCarPose* pose = world.get<CityCarPose>(e);
            if (!pose || !lane.driven || v < 0 || v >= static_cast<int>(carLights_.size())) return;
            engine::VehicleLamps lamps = engine::vehicleLampState(lane.braking ? engine::LampMotion::Holding : engine::LampMotion::Rolling,
                                                            lane.speed, prev, dark, 0);
            // (its indicator, from the driving: set beside the brakes, which a car signalling may also be on)
            lamps.left = lane.signal < 0;
            lamps.right = lane.signal > 0;
            const uint32_t m = engine::lampMask(lamps, blinkOn);
            if (m) masks[key] = m;
            if (lamps.head || lamps.brake) lampLights(pose->body, v, lamps, 0x20000000u | body.id);
        });
    }
    // A BUS ON THE CLOCK (ADR-0574): its lamps as a car rolling on its trip, from the mask alone (no light of its own:
    // it is past the near ring, where the lamps' lights are not looked at)
    if (drawCars) {
        world.each<CityCarBody, CityCarLink, CityCarOnClock>([&](Entity, CityCarBody& body, CityCarLink& link, CityCarOnClock& clock) {
            const int v = parkedVariant(body.slot, body.type);
            if (!clock.moving || v < 0 || v >= static_cast<int>(carLights_.size())) return;
            const engine::VehicleLamps lamps = engine::vehicleLampState(engine::LampMotion::Rolling, 10.0, 10.0, dark, 0);
            const uint32_t m = engine::lampMask(lamps, blinkOn);
            if (m) masks[entityCarDrawKey(body, link)] = m;
        });
    }
    // ...onto the body instances syncGroups drew this bake (carAgentIds_ runs beside each group's transforms): only cars
    // on a lane have lit lamps (masks are made above for them alone), so only their instances are looked at
    // (onLaneInstances_, syncCarEntities: the island's 16,000 parked cars were each looked up, ADR-0569)
    if (!masks.empty())
        for (const std::pair<uint32_t, uint32_t>& vk : onLaneInstances_) {
            if (vk.first >= carGroups_.size() || vk.first >= carAgentIds_.size()) continue;
            InstanceGroup* g = world.get<InstanceGroup>(carGroups_[vk.first]);
            const std::vector<int>& ids = carAgentIds_[vk.first];
            if (!g || vk.second >= ids.size() || vk.second >= g->transforms.size()) continue;
            const auto it = masks.find(ids[vk.second]);
            if (it != masks.end()) g->transforms[vk.second].m[3][0] = static_cast<Real>(it->second);
        }
    copyDistantBodies(world);
}

// THE BUSES' BOARDS (ADR-0485; the boards themselves are ADR-0351's, engine/procgen/city/shop_signs.h): amber LED dots on
// a black board, lit day and night. Outside, the line's number and which way round its loop it runs, CLOCKWISE or
// ANTICLOCKWISE as a map shows it (a loop has no end to name); inside, behind the cab, NEXT and the street of the stop
// it is going to. The labels are the road file's lines and their stops' names (a stop's " 2" for a second stop on the
// same street dropped: the street is what a rider reads).
void CityRenderSystem::makeBusBoards(engine::FrameContext& ctx) {
    busBoardsTried_ = true;
    const engine::Font* font = engine::signFont();
    const engine::RoadModel* model = sim_.roads();
    if (!font || !assets_ || !model || model->busLines.empty()) return;
    std::vector<std::string> labels;
    std::map<std::string, int> rowOf;
    const auto row = [&](const std::string& l) {
        const auto it = rowOf.find(l);
        if (it != rowOf.end()) return it->second;
        labels.push_back(l);
        return rowOf[l] = static_cast<int>(labels.size()) - 1;
    };
    const auto upper = [](std::string t) {
        for (char& c : t) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        return t;
    };
    busLineRow_.assign(model->busLines.size(), -1);
    busNextRow_.assign(model->busLines.size(), {});
    busNameRow_.assign(model->busLines.size(), -1);
    for (std::size_t L = 0; L < model->busLines.size(); ++L) {
        const engine::ModelBusLine& line = model->busLines[L];
        Real a2 = 0;   // the loop's turn, from its stops (x east, z down the map)
        for (std::size_t k = 0; k < line.calls.size(); ++k) {
            const Vec2 p = model->busStopLane(model->stopOf(line, k)).at, q = model->busStopLane(model->stopOf(line, (k + 1) % line.calls.size())).at;
            a2 += p.x * q.y - q.x * p.y;
        }
        // (the line's own label, its town's number or a regional one, ADR-0574; none: its number in the file)
        const std::string number = line.label.empty() ? std::to_string(L + 1) : upper(line.label);
        busLineRow_[L] = row(number + "|" + (a2 > 0 ? "CLOCKWISE" : "ANTICLOCKWISE"));
        // (a stop's timetable lists the lines calling there, each its number and its name: "2|SALTWOOD LINE 2")
        busNameRow_[L] = row(number + "|" + upper(line.name.empty() ? line.id : line.name));
        for (const uint32_t c : line.calls) {
            std::string name = model->busStops[c].name;
            const std::size_t sp = name.find_last_of(' ');
            if (sp != std::string::npos && sp + 1 < name.size() &&
                name.find_first_not_of("0123456789", sp + 1) == std::string::npos)
                name.resize(sp);
            busNextRow_[L].push_back(name.empty() ? busLineRow_[L] : row("NEXT|" + upper(name)));
        }
    }
    engine::TextImage day, lit;
    engine::busSignImages(*font, labels, day, lit);
    const engine::TextureHandle dayTex = ctx.renderer.uploadTexture(day.w, day.h, 4, day.rgba.data());
    const engine::TextureHandle litTex = ctx.renderer.uploadTexture(lit.w, lit.h, 4, lit.rgba.data());
    for (int k = 0; k < static_cast<int>(labels.size()); ++k) {
        InstanceGroup g;
        g.mesh = assets_->acquireMesh(engine::busSignMesh(k, static_cast<int>(labels.size())), "city:busboard" + std::to_string(k));
        g.material.albedo = Vec3(1, 1, 1);
        g.material.roughness = 0.35f;
        g.material.albedoMap = dayTex;
        g.material.emissiveMap = litTex;
        g.material.emission = Vec3(1, 1, 1) * 2.4;
        g.material.flags |= engine::RenderMaterial::FLAG_TWO_SIDED;   // (the quad's winding faces in; seen from the saloon too)
        g.renderLayer = engine::LayerSim;
        g.drawClass = engine::DrawClass::Furniture;
        const Entity e = ctx.world.create();
        ctx.world.add<InstanceGroup>(e, g);
        busBoardGroups_.push_back(e);
    }
    // (past this no board is drawn, buses' and stops' alike: a lit 2 m board at 250 m is about 8 by 1 pixels on a
    // 2560-wide screen at a 90-degree view, so it goes without a pop; the stops' small panels are long unreadable by
    // then)
    for (const Entity e : busBoardGroups_)
        if (InstanceGroup* g = ctx.world.get<InstanceGroup>(e)) g->drawDistance = 250.0;
    LOG_INFO << "[citysim] bus boards: " << labels.size() << " labels on " << model->busLines.size() << " lines, "
             << stopTimetables_.size() << " stop timetables";
}

// Each bus's boards where its body's markers put them (the kit bus: dest_sign at the front, dest_sign_rear,
// dest_sign_side in the kerb-side pane, stop_display behind the cab; each board faces +Z, so the back one is turned
// round, the side one turned to face out, and the two inside ones are half the front's width), named for the renderer's
// interpolation like the bodies.
bool CityRenderSystem::busCabinOf(World& world, Entity bus, BusCabin& cabin, Mat4* drawn) const {
    const CityCarBody* body = world.get<CityCarBody>(bus);
    const CityCarLink* link = world.get<CityCarLink>(bus);
    if (!body || !link || !world.has<CityBusRuns>(bus)) return false;
    // (a bus on the clock is drawn, its body only: no cabin to get into until it is raised onto the road, ADR-0574)
    if (world.get<CityBusRuns>(bus)->far) return false;
    const int v = parkedVariant(body->slot, body->type);
    if (v < 0 || v >= static_cast<int>(carPassengerSeats_.size()) || v >= static_cast<int>(carDoors_.size())) return false;
    const std::size_t k = static_cast<std::size_t>(v);
    if (carPassengerSeats_[k].empty() || carDoors_[k].empty()) return false;
    // ITS FRAME: where its body is this step (CityCarPose: what it is drawn from, set every step whether drawn or not,
    // ADR-0454 -- not a lookup among the drawn instances, whose keys are a draw's, not a car's); a bus the near tier has
    // made a physical car (engine::Vehicle, no pose) where physics has it, as the driver's own seat takes its car
    // (VehicleSystem::stepSeat)
    const Mat4* at = nullptr;
    cabin.frame = "step";
    if (const CityCarPose* pose = world.get<CityCarPose>(bus)) at = &pose->body;
    Mat4 physical;
    const engine::Transform* bt = world.get<engine::Transform>(bus);
    if (!at && bt && world.has<engine::Vehicle>(bus)) {
        physical = bt->matrix();
        at = &physical;
        cabin.frame = "physics";
    }
    if (!at) return false;
    cabin.seats = carPassengerSeats_[k];
    cabin.facing = carPassengerFacing_[k];
    cabin.doors = carDoors_[k];
    cabin.driverSeat = k < carDriverSeat_.size() ? carDriverSeat_[k] : Vec3(0, 0, 0);
    const std::vector<Vec3> he = carGroupHalfExtents();
    const Vec3 h = k < he.size() ? he[k] : Vec3(body->width * 0.5, body->height * 0.5, body->length * 0.5);
    cabin.halfWidth = h.x;
    cabin.halfLength = h.z;
    if (drawn) *drawn = *at;
    return true;
}

// Where a car entity's body is DRAWN this bake (its instance in its slot's group, by its draw key; ADR-0485: what the
// boards and the riders ride, as the cabin and the glass do). Null: not drawn.
bool CityRenderSystem::drawnBody(World& world, int slot, int key, Mat4& out) const {
    if (slot < 0 || slot >= static_cast<int>(carGroups_.size()) || slot >= static_cast<int>(carAgentIds_.size())) return false;
    const InstanceGroup* g = world.get<InstanceGroup>(carGroups_[static_cast<std::size_t>(slot)]);
    if (!g) return false;
    const std::vector<int>& ids = carAgentIds_[static_cast<std::size_t>(slot)];
    for (std::size_t k = 0; k < ids.size() && k < g->transforms.size(); ++k)
        if (ids[k] == key) {
            // (the lamps' mask rides the instance's bottom row, syncCarLamps; a board or a door posed by a matrix that
            // still carried it was projected by it -- Glenn: "the bus' digital sign has triangles that stretch really
            // far", whenever its brake lamps or indicators were lit)
            out = g->transforms[k];
            out.m[3][0] = out.m[3][1] = out.m[3][2] = 0;
            out.m[3][3] = 1;
            return true;
        }
    return false;
}

// Each bus's door leaves where its drawn body puts them, slid open by busDoorsOpenness (the one answer the player's way
// on and off reads too), named for the renderer's interpolation like the bodies.
void CityRenderSystem::syncBusDoors(World& world) {
    std::vector<InstanceGroup*> groups;
    for (const std::vector<DoorLeafGroups>& slot : carDoorLeaves_)
        for (const DoorLeafGroups& lg : slot)
            for (Entity e : {lg.paint, lg.glass})
                if (InstanceGroup* g = e.valid() ? world.get<InstanceGroup>(e) : nullptr) {
                    g->beginStep();
                    groups.push_back(g);
                }
    if (groups.empty()) return;
    std::size_t open = 0;
    world.each<CityBusRuns, CityCarBody, CityCarLink>([&](Entity, CityBusRuns& runs, CityCarBody& body, CityCarLink& link) {
        if (runs.far) return;   // (a bus on the clock: its body only, past the ring, ADR-0574)
        const int v = parkedVariant(body.slot, body.type);
        if (v < 0 || v >= static_cast<int>(carDoorLeaves_.size())) return;
        const std::vector<DoorLeafGroups>& leaves = carDoorLeaves_[static_cast<std::size_t>(v)];
        if (leaves.empty()) return;
        Mat4 drawnPose;
        if (!drawnBody(world, v, entityCarDrawKey(body, link), drawnPose)) return;
        const Mat4* drawn = &drawnPose;
        const Real f = busDoorsOpenness(runs);
        if (f > 0) open += leaves.size();
        for (std::size_t li = 0; li < leaves.size(); ++li) {
            const Vec3 s = leaves[li].slide * f;
            const Mat4 at = *drawn * Mat4::translate(s.x, s.y, s.z);
            const uint64_t key = (uint64_t(0x6D) << 56) | (uint64_t(body.id) << 8) | static_cast<uint64_t>(li);
            if (InstanceGroup* g = leaves[li].paint.valid() ? world.get<InstanceGroup>(leaves[li].paint) : nullptr) g->push(at, key);
            if (InstanceGroup* g = leaves[li].glass.valid() ? world.get<InstanceGroup>(leaves[li].glass) : nullptr) g->push(at, key);
        }
    });
    // (the leaves travel the town with their buses: the town's cull sphere, as the boards')
    std::size_t drawn = 0;
    for (InstanceGroup* g : groups) {
        g->boundsCenter = Vec3(0, 0, 0);
        g->boundsRadius = 6000.0;
        drawn += g->transforms.size();
    }
    busDoorsDrawn_ = drawn;
    busDoorsOpenDrawn_ = open;
}

void CityRenderSystem::syncBusBoards(World& world) {
    // `buses?` (ADR-0485): every bus, its line and stop and where it is, and the riders' counts -- written every bake
    // while somebody is asking, else once in 30 bakes (ADR-0622: a line of text a bus, sorted and joined, every bake,
    // was 0.38 ms of each; a first question finds it at most a second old)
    if (sim_.buses().any() && (answers_.secondsSinceAsked() < 5.0 || ++busesAnswerBakes_ % 30 == 0)) {
        std::vector<std::pair<uint32_t, std::string>> rows;
        world.each<CityBusRuns, CityCarBody, engine::Transform>([&](Entity e, CityBusRuns& runs, CityCarBody& body, engine::Transform& t) {
            char b[192];
            const Vec2 h = carHeading(t);
            std::snprintf(b, sizeof b, " | bus %u line %u %s stop %u at %.1f %.1f %.1f heading %.2f %.2f aboard %d%s", body.id, runs.line + 1,
                          runs.standing ? "standing at" : "going to", runs.stop + 1, t.position.x, t.position.y, t.position.z, h.x, h.y,
                          sim_.buses().aboardOn(e), runs.far ? " far (on the clock)" : "");
            rows.push_back({body.id, b});
        });
        std::sort(rows.begin(), rows.end());
        const BusRiders::Counts& rc = sim_.buses().counts();
        std::string out = std::to_string(rows.size()) + " buses; riders: " + std::to_string(rc.waits) + " waits, " +
                          std::to_string(rc.boardings) + " boardings, " + std::to_string(rc.alightings) + " got off";
        // (the bus carrying the player, and their seat on it: the spot book's, ADR-0577)
        Entity playerBus;
        world.each<CityCarCarriesPlayer>([&](Entity e, CityCarCarriesPlayer&) { if (!playerBus.valid()) playerBus = e; });
        int playerSeat = -1;
        for (const engine::SpotKey& k : sim_.spotBook().playerHolds())
            if (playerBus.valid() && k.group == BusRiders::groupOf(playerBus)) playerSeat = static_cast<int>(k.spot);
        if (playerBus.valid())
            if (const CityCarBody* pb = world.get<CityCarBody>(playerBus))
            {
                out += "; you: aboard bus " + std::to_string(pb->id) + (playerSeat >= 0 ? ", seat " + std::to_string(playerSeat) : ", standing");
                // ...and where your body is, in the bus as drawn and in the world (a probe's drift check)
                Entity me;
                world.each<engine::Transform, engine::ControlledBy>([&](Entity e, engine::Transform&, engine::ControlledBy&) {
                    if (!me.valid()) me = e;
                });
                BusCabin cab;
                Mat4 drawnAt;
                const engine::Transform* mt = me.valid() ? world.get<engine::Transform>(me) : nullptr;
                if (mt && busCabinOf(world, playerBus, cab, &drawnAt)) {
                    const Vec3 l = drawnAt.inverse().transformPoint(mt->position);
                    char b[160];
                    std::snprintf(b, sizeof b, " at %.4f %.4f %.4f in the bus (%.2f %.2f %.2f; its %s frame; physical %d)", l.x, l.y,
                                  l.z, mt->position.x, mt->position.y, mt->position.z, cab.frame,
                                  world.has<engine::Vehicle>(playerBus) ? 1 : 0);
                    out += b;
                }
            }
        out += "; " + std::to_string(busBoardsDrawn_) + " boards drawn, " + std::to_string(busRidersDrawn_) + " riders drawn, " +
               std::to_string(busDoorsDrawn_) + " door parts drawn (" + std::to_string(busDoorsOpenDrawn_) + " leaves open)" +
               (busRiderLooks_.empty() ? " (no rider looks: no slot has seats)" : "") + busRiderNote_;
        for (const std::pair<uint32_t, std::string>& r : rows) out += r.second;
        answers_.set("buses?", out);
    }
    if (busBoardGroups_.empty()) return;
    std::vector<InstanceGroup*> groups;
    for (Entity e : busBoardGroups_) {
        InstanceGroup* g = world.get<InstanceGroup>(e);
        if (g) g->beginStep();
        groups.push_back(g);
    }
    world.each<CityBusRuns, CityCarBody, CityCarLink>([&](Entity, CityBusRuns& runs, CityCarBody& body, CityCarLink& link) {
        if (runs.far) return;   // (a bus on the clock: its body only, past the ring, ADR-0574)
        const int v = parkedVariant(body.slot, body.type);
        if (v < 0 || v >= static_cast<int>(carLights_.size()) || runs.line >= busLineRow_.size()) return;
        Mat4 drawnPose;
        if (!drawnBody(world, v, entityCarDrawKey(body, link), drawnPose)) return;
        const Mat4* drawn = &drawnPose;
        const std::vector<int>& next = busNextRow_[runs.line];
        const uint32_t ahead = runs.standing && !next.empty() ? (runs.stop + 1) % static_cast<uint32_t>(next.size()) : runs.stop;
        const int lineRow = busLineRow_[runs.line];
        const int nextRow = ahead < next.size() ? next[ahead] : lineRow;
        uint64_t b = 0;
        for (const LampMarker& m : carLights_[static_cast<std::size_t>(v)]) {
            const Mat4 at = Mat4::translate(m.pos.x, m.pos.y, m.pos.z);
            Mat4 local;
            int r = lineRow;
            if (m.name == "dest_sign") local = at;
            else if (m.name == "dest_sign_rear") local = at * Mat4::rotateY(engine::PI);
            else if (m.name == "dest_sign_side") local = at * Mat4::rotateY(m.pos.x >= 0 ? engine::PI * 0.5 : -engine::PI * 0.5) * Mat4::scale(0.5, 1, 1);
            else if (m.name == "stop_display") {
                local = at * Mat4::rotateY(engine::PI) * Mat4::scale(0.5, 1, 1);
                r = nextRow;
            } else
                continue;
            InstanceGroup* g = r >= 0 && r < static_cast<int>(groups.size()) ? groups[static_cast<std::size_t>(r)] : nullptr;
            if (g) g->push(*drawn * local, (uint64_t(0x6B) << 56) | (uint64_t(body.id) << 8) | b);
            ++b;
        }
    });
    // THE STOPS' TIMETABLES (ADR-0575): at each stop's panel, the lines calling there, one board a line down the panel,
    // each a quarter of a bus board's width and half again its height
    if (const engine::RoadModel* model = sim_.roads()) {
        std::map<std::string, std::size_t> lineOf;
        for (std::size_t L = 0; L < model->busLines.size(); ++L) lineOf[model->busLines[L].id] = L;
        for (std::size_t si = 0; si < stopTimetables_.size(); ++si) {
            const engine::CitySimConfig::StopTimetable& st = stopTimetables_[si];
            for (std::size_t i = 0; i < st.lines.size(); ++i) {
                const auto it = lineOf.find(st.lines[i]);
                if (it == lineOf.end() || it->second >= busNameRow_.size()) continue;
                const int r = busNameRow_[it->second];
                InstanceGroup* g = r >= 0 && r < static_cast<int>(groups.size()) ? groups[static_cast<std::size_t>(r)] : nullptr;
                if (!g) continue;
                const Real down = 0.25 - static_cast<Real>(i) * 0.11;   // (from the panel's top, a row a line)
                g->push(st.at * Mat4::translate(0, down, 0) * Mat4::scale(0.26, 0.45, 1),
                        (uint64_t(0x6C) << 56) | (uint64_t(si) << 8) | static_cast<uint64_t>(i));
            }
        }
    }
    // THE RIDERS ABOARD (ADR-0485): one seated figure on each seat, in order, for each rider the bus carries
    if (InstanceGroup* stand = busStanderGroup_.valid() ? world.get<InstanceGroup>(busStanderGroup_) : nullptr) {
        stand->beginStep();
        stand->boundsCenter = Vec3(0, 0, 0);
        stand->boundsRadius = 6000.0;
    }
    if (!busRiderLooks_.empty()) {
        std::vector<InstanceGroup*> looks;
        for (Entity g : busRiderLooks_) {
            looks.push_back(world.get<InstanceGroup>(g));
            if (looks.back()) looks.back()->beginStep();
        }
        world.each<CityBusRuns, CityCarBody, CityCarLink>([&](Entity e, CityBusRuns& runs, CityCarBody& body, CityCarLink& link) {
            if (runs.far) return;   // (a bus on the clock: its body only, ADR-0574)
            const int v = parkedVariant(body.slot, body.type);
            if (v < 0 || v >= static_cast<int>(carPassengerSeats_.size())) return;
            Mat4 drawnPose;
            if (!drawnBody(world, v, entityCarDrawKey(body, link), drawnPose)) return;
            const Mat4* drawn = &drawnPose;
            const std::vector<Vec3>& seats = carPassengerSeats_[static_cast<std::size_t>(v)];
            const std::vector<Vec3>& facing = carPassengerFacing_[static_cast<std::size_t>(v)];
            // WHO IS ON WHICH SEAT (ADR-0577): the riders' seats as they booked them; those with none stand in the aisle
            std::vector<std::pair<int, int>> seated;
            std::vector<int> standing;
            sim_.buses().aboardOn(e, seated, standing);
            const int n = static_cast<int>(seated.size());
            if (n > 0 && busRiderNote_.empty()) {   // (`buses?`: the first seated bus's seats, as placed)
                char b[400];
                const Vec3 o = drawn->transformPoint(Vec3(0, 0, 0)), fw = drawn->transformPoint(Vec3(0, 0, 1)) - o;
                const Vec3 p0 = drawn->transformPoint(seats[0]);
                std::snprintf(b, sizeof b, "; seats of bus %u (slot %d, %zu seats, %zu facings): seat0 %.2f %.2f %.2f facing %.2f %.2f %.2f; "
                              "body at %.1f %.1f %.1f forward %.2f %.2f %.2f; seat0 drawn at %.1f %.1f %.1f",
                              body.id, v, seats.size(), facing.size(), seats[0].x, seats[0].y, seats[0].z,
                              facing.empty() ? 0.0 : facing[0].x, facing.empty() ? 0.0 : facing[0].y, facing.empty() ? 0.0 : facing[0].z,
                              o.x, o.y, o.z, fw.x, fw.y, fw.z, p0.x, p0.y, p0.z);
                busRiderNote_ = b;
            }
            for (const std::pair<int, int>& sa : seated) {
                const std::size_t k = static_cast<std::size_t>(sa.first);
                if (k >= seats.size()) continue;
                const Vec3& s = seats[k];
                // turned to face the way its seat faces (a wall bench: the aisle); the figure faces +Z
                const Vec3 f = k < facing.size() ? facing[k] : Vec3(0, 0, 1);
                const Quat turn = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(f.x, f.z));
                // (who sits there: a look by the bus and the seat -- the rider's own body when the sim says who, owed)
                InstanceGroup* riders = looks[engine::hashPair(body.id, static_cast<uint32_t>(k)) % looks.size()];
                if (riders)
                    riders->push(*drawn * Mat4::trs(s, turn, Vec3(1, 1, 1)),
                                 (uint64_t(0x6C) << 56) | (uint64_t(body.id) << 12) | static_cast<uint64_t>(k));
            }
            // standing: down the aisle's middle from its front, 0.6 m apart, facing forward (a standing body is built about
            // its middle, 0.9 m over its feet, on the doors' floor)
            if (InstanceGroup* stand = busStanderGroup_.valid() ? world.get<InstanceGroup>(busStanderGroup_) : nullptr;
                stand && !standing.empty() && !seats.empty()) {
                Real front = seats[0].z, back = seats[0].z;
                for (const Vec3& s : seats) { front = std::max(front, s.z); back = std::min(back, s.z); }
                const std::vector<Vec3>& doors = carDoors_[static_cast<std::size_t>(v)];
                const Real floorY = doors.empty() ? seats[0].y - 0.45 : doors[0].y;
                for (std::size_t i = 0; i < standing.size(); ++i) {
                    const Real z = front - 0.3 - static_cast<Real>(i) * 0.6;
                    if (z < back) break;   // (more than the aisle holds: the rest are not drawn)
                    stand->push(*drawn * Mat4::translate(0, floorY + 0.9, z), (uint64_t(0x6D) << 56) | (uint64_t(body.id) << 12) | i);
                }
            }
        });
        busRidersDrawn_ = 0;
        for (InstanceGroup* riders : looks) {
            if (!riders) continue;
            riders->boundsCenter = Vec3(0, 0, 0);
            riders->boundsRadius = 6000.0;
            busRidersDrawn_ += riders->transforms.size();
        }
    }
    // (a group's cull sphere would otherwise be its transforms' at the last refresh, or none: the boards travel the
    // town with their buses, so the town's)
    std::size_t boards = 0;
    for (InstanceGroup* g : groups)
        if (g) {
            g->boundsCenter = Vec3(0, 0, 0);
            g->boundsRadius = 6000.0;
            boards += g->transforms.size();
        }
    busBoardsDrawn_ = boards;
}

// The distant forms' groups (mid and far, ADR-0570) draw the same cars as the near ones: their poses, ids (the renderer's
// interpolation) and lamp masks, copied after the bake is complete (the mask is written last, syncCarLamps).
void CityRenderSystem::copyDistantBodies(World& world) {
    for (std::size_t v = 0; v < carGroups_.size(); ++v) {
        const InstanceGroup* near = world.get<InstanceGroup>(carGroups_[v]);
        if (!near) continue;
        // (the standing cars' prefix is the near group's, kept: copied whole only in the two bakes its own poses and last
        // step's are made anew, ADR-0569; else the rest after it)
        const std::size_t keep = v < kept_.standing.size() ? kept_.standing[v] : 0;
        for (const std::vector<Entity>* forms : {&carMidGroups_, &carFarGroups_}) {
            if (v >= forms->size() || !(*forms)[v].valid()) continue;
            InstanceGroup* to = world.get<InstanceGroup>((*forms)[v]);
            if (!to) continue;
            const bool patchedNow = v < kept_.edits.size() && !kept_.edits[v].empty();   // (#364: copied whole that bake)
            if (kept_.bakesSince <= 1 || patchedNow || keep == 0 || to->transforms.size() < keep || to->prevTransforms.size() < keep) {
                to->transforms = near->transforms;
                to->ids = near->ids;
                to->prevTransforms = near->prevTransforms;
                to->prevIds = near->prevIds;
            } else {
                const auto tail = [keep](auto& into, const auto& from) {
                    into.resize(keep);
                    into.insert(into.end(), from.begin() + static_cast<std::ptrdiff_t>(keep), from.end());
                };
                tail(to->transforms, near->transforms);
                tail(to->ids, near->ids);
                tail(to->prevTransforms, near->prevTransforms);
                tail(to->prevIds, near->prevIds);
            }
            to->boundsCenter = near->boundsCenter;
            to->boundsRadius = near->boundsRadius;
            to->runs = near->runs;   // (the same members, area by area, ADR-0587)
            // THE CHECK (a test's, setCheckKeptCars): a distant form is the near group's instances, bit for bit
            if (checkKept_) {
                bool same = to->transforms.size() == near->transforms.size() && to->ids == near->ids &&
                            to->prevIds == near->prevIds && to->prevTransforms.size() == near->prevTransforms.size();
                for (std::size_t i = 0; same && i < near->transforms.size(); ++i)
                    same = std::memcmp(&to->transforms[i], &near->transforms[i], sizeof(Mat4)) == 0;
                for (std::size_t i = 0; same && i < near->prevTransforms.size(); ++i)
                    same = std::memcmp(&to->prevTransforms[i], &near->prevTransforms[i], sizeof(Mat4)) == 0;
                if (!same) ++keptMismatches_;
            }
        }
    }
}

std::size_t CityRenderSystem::carsLit(World& world, uint32_t bits) const {
    std::size_t n = 0;
    for (Entity e : carGroups_)
        if (const InstanceGroup* g = world.get<InstanceGroup>(e))
            for (const Mat4& t : g->transforms)
                if (static_cast<uint32_t>(t.m[3][0] + 0.5) & bits) ++n;
    return n;
}

// Bake the CITY-PLAN outlines (ADR-0066), on first show (syncGroups).
void CityRenderSystem::bakePlanOutlines(World& world) {
    // The CITY-PLAN outlines (ADR-0066): every block/lot polygon
    // (published by the loader as CityPlanDebug) is stroked as ONE CLOSED
    // RIBBON (device: "use the ribbon library ... form polygon shapes
    // properly") — a continuous mitred loop, not per-edge strips with corner
    // gaps. Draped at each polygon's local ground height (a block is small vs
    // the terrain, so one height reads flat). The group shows the merged mesh
    // via a single identity transform; the show/hide toggle stays the same.
    planBaked_ = true;
    engine::AssetManager* assets = assets_;
    if (assets) {
        engine::RenderMesh blockRib, lotRib;
        auto strokePoly = [&](const engine::Poly2& poly, double halfW,
                              double lift, engine::RenderMesh& into) {
            if (poly.size() < 3) return;
            std::vector<engine::Vec2> pts(poly.begin(), poly.end());
            const engine::Vec2 c = engine::centroid(poly);
            engine::MeshBuilder::append(
                into, engine::strokeRibbon(pts, {halfW}, groundAt(c.x, c.y) + lift,
                                           engine::Vec3(1, 1, 1), /*closed=*/true));
        };
        world.each<engine::CityPlanDebug>([&](Entity, engine::CityPlanDebug& plan) {
            for (const engine::Poly2& b : plan.blocks) strokePoly(b, 0.45, 0.06, blockRib);
            for (const engine::Poly2& l : plan.lots) strokePoly(l, 0.26, 0.05, lotRib);
        });
        if (!blockRib.vertices.empty()) {
            MeshHandle h = assets->acquireMesh(blockRib, "city:blockoutline");
            if (auto* g = world.get<InstanceGroup>(blockGroup_)) {
                g->mesh = h;
                g->boundsCenter = Vec3(0, 0, 0);
                g->boundsRadius = 6000.0;   // city-wide merged mesh: never cull
            }
            blockBake_ = {Mat4()};
        }
        if (!lotRib.vertices.empty()) {
            MeshHandle h = assets->acquireMesh(lotRib, "city:lotoutline");
            if (auto* g = world.get<InstanceGroup>(lotGroup_)) {
                g->mesh = h;
                g->boundsCenter = Vec3(0, 0, 0);
                g->boundsRadius = 6000.0;
            }
            lotBake_ = {Mat4()};
        }
    }

}

// THE BEACH'S THINGS (towelGroups_): a towel under each body lying out on the ground (its head end at the head, the
// way the body lies), and an umbrella over each group lying out on the sand, its pole beside the middle of their heads.
void CityRenderSystem::syncBeachThings(World& world) {
    std::array<std::vector<Mat4>, 8> towels, umbrellas;
    const std::vector<CitySim::Session>& sessions = sim_.sessions();
    const std::vector<CitySim::ActivityArea>& areas = sim_.areas();
    for (std::size_t si = 0; si < sessions.size(); ++si) {
        const CitySim::Session& se = sessions[si];
        if (se.state == CitySim::Session::State::Dead) continue;
        int lying = 0;
        for (int m : se.members) {
            CitySim::RestPose rp;
            if (!sim_.restPose(m, rp) || rp.kind != CitySim::RestPose::Kind::Lie || rp.raised) continue;
            ++lying;
            const Vec2 head = rp.pos - rp.face * 0.875;   // (the towel's z = 0 end)
            towels[(static_cast<uint32_t>(m) * 2654435761u) >> 29]   // (a colour each: the top bits of a Knuth hash)
               .push_back(
                Mat4::translate(head.x, groundAt(head.x, head.y) + 0.005, head.y) * Mat4::rotateY(std::atan2(rp.face.x, rp.face.y)));
        }
        if (lying == 0 || se.def < 0 || se.area < 0 || se.area >= static_cast<int>(areas.size()) ||
            areas[static_cast<std::size_t>(se.area)].kind != "beach")
            continue;
        // the pole 0.6 m up from the heads, between the middle two (an odd group: beside the middle one)
        const Vec2 side(se.axis.y, -se.axis.x);
        const Real gap = sim_.activityCatalog().defs[static_cast<std::size_t>(se.def)].radius;   // (memberPlace's spread)
        const Vec2 pole = se.center + side * ((se.members.size() % 2u) ? gap * 0.5 : 0.0) - se.axis * 0.3;
        const Vec2 origin = pole - se.axis * 1.1;   // (the umbrella's pole is 1.1 m along its +z)
        umbrellas[(static_cast<uint32_t>(si) * 2654435761u + 0x9E37u) >> 29].push_back(
            Mat4::translate(origin.x, groundAt(pole.x, pole.y), origin.y) * Mat4::rotateY(std::atan2(se.axis.x, se.axis.y)));
    }
    auto put = [&](const std::array<std::vector<Entity>, 8>& groups, const std::array<std::vector<Mat4>, 8>& xf) {
        for (std::size_t c = 0; c < 8; ++c)
            for (Entity e : groups[c])
                if (InstanceGroup* g = world.get<InstanceGroup>(e)) {
                    g->transforms = xf[c];
                    refreshBounds(g);
                }
    };
    put(towelGroups_, towels);
    put(umbrellaGroups_, umbrellas);
}

// (Where a car entity's body is each step, and a walker's, are the sim's: city_poses.h CityPoses. The drawing reads
// CityCarPose and calls the walker pose.)

// THE NEW DRIVING'S CARS ARE ENTITIES (ADR-0444, ADR-0453; city_car.h), drawn by the same means as the sim's own cars,
// into the same instanced groups, where their bodies are this step (CityCarPose). Its instance's name is its number,
// so the renderer draws it between bakes whether it is driven or parked; its key in carAgentIds_ is its driver while
// somebody sits at its wheel (the driver is drawn in the seat, the glass and cabin swapped near the player, as for any
// car with a driver), else entityCarKey.
bool CityRenderSystem::keptStanding(const CityCarBody& body, const CityCarLink& link, bool onLane, int& v) const {
    v = parkedVariant(body.slot, body.type);
    if (v < 0 || v >= static_cast<int>(carGroups_.size())) return false;
    return !onLane && entityCarDrawKey(body, link) < 0;
}

void CityRenderSystem::syncCarEntities(World& world, std::vector<InstanceGroup*>& cars) {
    onLaneInstances_.clear();
    if (carAgentIds_.size() != cars.size()) carAgentIds_.assign(cars.size(), {});
    // THE CARS LOOKED AT since the last bake (CityPoses::takeLookedCars): every other car's pose and lane are as they
    // were. The prefix is baked anew when one of them is in it and changed or left it, or wants to be in it.
    std::vector<Entity> looked;
    const bool some = sim_.poses().takeLookedCars(looked);
    engine::SparseSet<CityCarOnLane>* lanes = world.componentPool<CityCarOnLane>();
    engine::SparseSet<CityCarBody>* bodies = world.componentPool<CityCarBody>();
    engine::SparseSet<CityCarLink>* links = world.componentPool<CityCarLink>();
    engine::SparseSet<CityCarPose>* poses = world.componentPool<CityCarPose>();
    engine::SparseSet<CityCarOnClock>* clocks = world.componentPool<CityCarOnClock>();
    // (a bus on the clock moves as a lane car does, every step: baked with them, never into the standing prefix, ADR-0574)
    const auto onLane = [&](Entity e) {
        return (lanes && lanes->containsIndex(e.index)) || (clocks && clocks->containsIndex(e.index));
    };
    const auto inKept = [&](uint32_t id) { return id < kept_.bakedVersion.size() && kept_.bakedVersion[id] != 0; };
    bool anew = !some || !kept_.valid || kept_.standing.size() != cars.size();
    // THE CARS THAT JOIN, LEAVE OR CHANGE IN THE PREFIX (#364): each patched into its model's prefix below
    struct Change {
        const CityCarBody* body;
        const CityCarLink* link;
        const CityCarPose* pose;
        bool wants;
        int v;
    };
    std::vector<Change> changes;
    const auto changed = [&](const CityCarBody& body, bool wants, const CityCarPose* pose) {
        return wants != inKept(body.id) || (wants && kept_.bakedVersion[body.id] != pose->version);
    };
    if (!anew && bodies && links && poses)
        for (const Entity e : looked) {
            const CityCarBody* body = world.alive(e) ? bodies->get(e.index) : nullptr;
            if (!body) continue;   // (gone: the pools' members changed, and every car was looked at)
            const CityCarLink* link = links->get(e.index);
            const CityCarPose* pose = poses->get(e.index);
            int v = -1;
            const bool wants = link && pose && keptStanding(*body, *link, onLane(e), v) && cars[static_cast<std::size_t>(v)];
            if (changed(*body, wants, pose)) changes.push_back({body, link, pose, wants, v});
            // (posed off a lane with somebody at the wheel: baked with the lane cars, every bake)
            if (!wants && pose && !onLane(e) && std::find(kept_.offLane.begin(), kept_.offLane.end(), e) == kept_.offLane.end())
                kept_.offLane.push_back(e);
        }
    // (one somebody was at the wheel of, standing now with nobody: into the prefix)
    for (std::size_t i = 0; !anew && i < kept_.offLane.size(); ++i) {
        const Entity e = kept_.offLane[i];
        const CityCarBody* body = world.alive(e) && bodies ? bodies->get(e.index) : nullptr;
        const CityCarLink* link = body && links ? links->get(e.index) : nullptr;
        const CityCarPose* pose = link && poses ? poses->get(e.index) : nullptr;
        int v = -1;
        if (pose && keptStanding(*body, *link, onLane(e), v) && cars[static_cast<std::size_t>(v)])
            changes.push_back({body, link, pose, true, v});
    }
    // ...PATCHED (#364): in the body group and its keys now, in last bake's instances (the prefix first); the glass and
    // the distant forms take the model's prefix whole from the body afterwards. A car is found in its model's prefix by
    // its instance id; one that joins goes in after the last of its area's cars (the prefix stays in area order,
    // ADR-0587). Anything unlike the record (a car not where it says): the prefix is baked anew.
    const std::size_t models = cars.size();
    bool patched = false;
    if (!anew) {
        kept_.edits.assign(models, {});
        kept_.carried.assign(models, {});
        kept_.before = kept_.standing;
        if (kept_.bakedModel.size() < kept_.bakedVersion.size()) kept_.bakedModel.resize(kept_.bakedVersion.size(), 0);
        const auto edit = [&](std::size_t v, const PrefixEdit& pe) {
            std::vector<int>& keys = carAgentIds_[v];
            if (pe.kind == PrefixEdit::Erase) keys.erase(keys.begin() + static_cast<std::ptrdiff_t>(pe.at));
            else if (pe.kind == PrefixEdit::Insert) keys.insert(keys.begin() + static_cast<std::ptrdiff_t>(pe.at), pe.key);
            patchPrefix(cars[v], kept_.standing[v], {pe}, 0, &kept_.carried[v]);
            kept_.edits[v].push_back(pe);
            patched = true;
        };
        const auto slotOf = [&](std::size_t v, uint64_t iid) -> int {
            const InstanceGroup* g = cars[v];
            if (!g) return -1;
            for (std::size_t i = 0; i < kept_.standing[v] && i < g->ids.size(); ++i)
                if (g->ids[i] == iid) return static_cast<int>(i);
            return -1;
        };
        // (its place: in its area, by instance id -- sortByArea's order, so the patched prefix is the one a bake anew makes)
        const auto insertAt = [&](std::size_t v, const Mat4& xf, uint64_t iid) {
            const InstanceGroup* g = cars[v];
            const int64_t a = areaOf(xf);
            std::size_t i = std::min(kept_.standing[v], g->transforms.size());
            while (i > 0) {
                const int64_t ai = areaOf(g->transforms[i - 1]);
                if (ai < a || (ai == a && g->ids[i - 1] < iid)) break;
                --i;
            }
            return static_cast<uint32_t>(i);
        };
        for (const Change& ch : changes) {
            const CityCarBody& body = *ch.body;
            if (!changed(body, ch.wants, ch.pose)) continue;   // (named twice: patched already)
            const uint64_t iid = kCarEntityInstance | (static_cast<uint64_t>(body.id) << 8);
            const bool was = inKept(body.id);
            const std::size_t from = was ? kept_.bakedModel[body.id] : 0;
            int at = -1;
            if (was && (from >= models || !cars[from] || (at = slotOf(from, iid)) < 0)) { anew = true; break; }
            const std::size_t to = static_cast<std::size_t>(std::max(ch.v, 0));
            if (was && ch.wants && from == to && areaOf(cars[from]->transforms[static_cast<std::size_t>(at)]) == areaOf(ch.pose->body)) {
                PrefixEdit pe;
                pe.kind = PrefixEdit::Set;
                pe.at = static_cast<uint32_t>(at);
                pe.xf = ch.pose->body;
                pe.id = iid;
                edit(from, pe);
            } else {
                if (was) {
                    PrefixEdit pe;
                    pe.kind = PrefixEdit::Erase;
                    pe.at = static_cast<uint32_t>(at);
                    pe.id = iid;
                    edit(from, pe);
                }
                if (ch.wants) {
                    PrefixEdit pe;
                    pe.kind = PrefixEdit::Insert;
                    pe.at = insertAt(to, ch.pose->body, iid);
                    pe.xf = ch.pose->body;
                    pe.id = iid;
                    pe.key = entityCarDrawKey(body, *ch.link);
                    edit(to, pe);
                }
            }
            if (body.id >= kept_.bakedVersion.size()) {
                kept_.bakedVersion.resize(body.id + 1, 0);
                kept_.bakedModel.resize(body.id + 1, 0);
            }
            kept_.bakedVersion[body.id] = ch.wants ? ch.pose->version : 0;
            kept_.bakedModel[body.id] = static_cast<uint16_t>(to);
        }
        // (each patched model's prefix sphere, anew)
        for (std::size_t v = 0; !anew && v < models; ++v) {
            if (kept_.edits[v].empty() || !cars[v]) continue;
            const std::size_t k = std::min(kept_.standing[v], cars[v]->transforms.size());
            if (k == 0) { kept_.radius[v] = -1; continue; }
            Vec3 c(0, 0, 0);
            for (std::size_t i = 0; i < k; ++i) c = c + translationOf(cars[v]->transforms[i]);
            c = c / static_cast<Real>(k);
            Real r = 0;
            for (std::size_t i = 0; i < k; ++i) r = std::max(r, (translationOf(cars[v]->transforms[i]) - c).length());
            kept_.centre[v] = c;
            kept_.radius[v] = r;
        }
    }
    kept_.rebuilt = anew;
    kept_.bakesSince = anew ? 0 : kept_.bakesSince + 1;
    ++(anew ? anewBakes_ : keptBakes_);
    if (!anew && patched) ++patchedBakes_;
    // THE STANDING CARS, IN THE WORLD'S ORDER: the prefix of each model's group (all `bakes` of them anew, or just
    // collected into `scratch` for the check)
    const auto bakeStanding = [&](std::vector<std::vector<Mat4>>* xf, std::vector<std::vector<uint64_t>>* ids,
                                  std::vector<std::vector<int>>* keys, std::vector<Entity>* offLane) {
        // (in the car pool's order, whichever pool is smallest: the order changes only when the cars do, and then the
        // prefix is baked anew)
        if (!links || !poses) return;
        world.each<CityCarBody>([&](Entity e, CityCarBody& body) {
            const CityCarLink* lp = links->get(e.index);
            const CityCarPose* pp = poses->get(e.index);
            if (!lp || !pp) return;
            const CityCarLink& link = *lp;
            const CityCarPose& pose = *pp;
            int v = -1;
            const bool lane = onLane(e);
            if (!keptStanding(body, link, lane, v) || !cars[static_cast<std::size_t>(v)]) {
                if (offLane && !lane && v >= 0 && v < static_cast<int>(cars.size()) && cars[static_cast<std::size_t>(v)]) offLane->push_back(e);
                return;
            }
            const std::size_t k = static_cast<std::size_t>(v);
            (*xf)[k].push_back(pose.body);
            (*ids)[k].push_back(kCarEntityInstance | (static_cast<uint64_t>(body.id) << 8));
            (*keys)[k].push_back(entityCarDrawKey(body, link));
            if (offLane == &kept_.offLane) {
                if (body.id >= kept_.bakedVersion.size()) {
                    kept_.bakedVersion.resize(body.id + 1, 0);
                    kept_.bakedModel.resize(body.id + 1, 0);
                }
                kept_.bakedVersion[body.id] = pose.version;
                kept_.bakedModel[body.id] = static_cast<uint16_t>(k);
            }
        });
    };
    if (anew) {
        kept_ = KeptCars{};
        kept_.valid = true;
        kept_.rebuilt = true;
        kept_.standing.assign(models, 0);
        kept_.centre.assign(models, Vec3(0, 0, 0));
        kept_.radius.assign(models, -1);
        std::vector<std::vector<Mat4>> xf(models);
        std::vector<std::vector<uint64_t>> ids(models);
        std::vector<std::vector<int>> keys(models);
        using Clock = std::chrono::steady_clock;
        const auto ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
        const Clock::time_point a0 = Clock::now();
        bakeStanding(&xf, &ids, &keys, &kept_.offLane);
        const Clock::time_point a1 = Clock::now();
        for (std::size_t v = 0; v < models; ++v) sortByArea(xf[v], ids[v], keys[v]);   // (area by area, ADR-0587)
        const Clock::time_point a2 = Clock::now();
        double boundsMs = 0;
        anewStanding_ = 0;
        for (std::size_t v = 0; v < models; ++v) {
            carAgentIds_[v] = keys[v];
            if (!cars[v]) continue;
            cars[v]->beginStep();
            for (std::size_t i = 0; i < xf[v].size(); ++i) cars[v]->push(xf[v][i], ids[v][i]);
            kept_.standing[v] = xf[v].size();
            anewStanding_ += xf[v].size();
            if (xf[v].empty()) continue;
            const Clock::time_point b0 = Clock::now();
            struct BoundsTimer {
                double& to;
                Clock::time_point from;
                ~BoundsTimer() { to += std::chrono::duration<double, std::milli>(Clock::now() - from).count(); }
            } boundsTimer{boundsMs, b0};
            Vec3 c(0, 0, 0);
            for (const Mat4& m : xf[v]) c = c + translationOf(m);
            c = c / static_cast<Real>(xf[v].size());
            Real r = 0;
            for (const Mat4& m : xf[v]) r = std::max(r, (translationOf(m) - c).length());
            kept_.centre[v] = c;
            kept_.radius[v] = r;
        }
        const Clock::time_point a3 = Clock::now();
        anewScanMs_ = ms(a0, a1);
        anewSortMs_ = ms(a1, a2);
        anewBoundsMs_ = boundsMs;
        anewPushMs_ = ms(a2, a3) - boundsMs;
    } else {
        for (std::size_t v = 0; v < models; ++v) {
            carAgentIds_[v].resize(kept_.standing[v]);
            if (cars[v]) {
                cars[v]->beginStepKeeping(kept_.standing[v]);
                // (the cars that left the prefix this step: where they stood, for the renderer to draw them from)
                if (v < kept_.carried.size())
                    for (const auto& c : kept_.carried[v]) {
                        cars[v]->prevTransforms.push_back(c.first);
                        cars[v]->prevIds.push_back(c.second);
                    }
            }
        }
        // THE CHECK (a test's): the prefix a bake anew would make, beside the one kept
        if (checkKept_) {
            std::vector<std::vector<Mat4>> xf(models);
            std::vector<std::vector<uint64_t>> ids(models);
            std::vector<std::vector<int>> keys(models);
            bakeStanding(&xf, &ids, &keys, nullptr);
            // (since the prefix is patched, #364: the same cars in the same areas, each with its own pose and key, area by area
            // in order -- within an area a car patched in stands after the rest, where a bake anew puts it in the pools' order)
            for (std::size_t v = 0; v < models; ++v) {
                sortByArea(xf[v], ids[v], keys[v]);
                if (!cars[v]) continue;
                bool same = xf[v].size() == kept_.standing[v] && carAgentIds_[v].size() >= kept_.standing[v] &&
                            cars[v]->transforms.size() >= kept_.standing[v];
                std::unordered_map<uint64_t, std::size_t> fresh;
                for (std::size_t i = 0; same && i < xf[v].size(); ++i) fresh[ids[v][i]] = i;
                for (std::size_t i = 0; same && i < xf[v].size(); ++i) {
                    const auto it = fresh.find(cars[v]->ids[i]);
                    same = it != fresh.end() && std::memcmp(&xf[v][it->second], &cars[v]->transforms[i], sizeof(Mat4)) == 0 &&
                           keys[v][it->second] == carAgentIds_[v][i] && areaOf(xf[v][i]) == areaOf(cars[v]->transforms[i]);
                }
                if (!same) ++keptMismatches_;
            }
        }
    }
    // THE REST, EVERY BAKE: the cars on a lane in the lanes' order, then those off one somebody is at the wheel of
    drivenEmpty_.clear();
    const auto bakeMoving = [&](Entity e, const CityCarBody& body, const CityCarLink& link, const CityCarPose& pose, bool lane,
                                bool driven) {
        const int v = parkedVariant(body.slot, body.type);
        if (v < 0 || v >= static_cast<int>(cars.size()) || !cars[static_cast<std::size_t>(v)]) return;
        InstanceGroup* g = cars[static_cast<std::size_t>(v)];
        // (a car on a lane: its instance, where the lamps go, ADR-0569)
        if (lane) onLaneInstances_.push_back({static_cast<uint32_t>(v), static_cast<uint32_t>(g->transforms.size())});
        g->push(pose.body, kCarEntityInstance | (static_cast<uint64_t>(body.id) << 8));
        const int key = entityCarDrawKey(body, link);
        carAgentIds_[static_cast<std::size_t>(v)].push_back(key);
        // ON A TRIP WITH NOBODY SEATED: a far driver's (ADR-0517: a far person sits in no car, to save the work, but
        // the brain has them driving it). Drawn with somebody at the wheel all the same -- the seated figure is
        // nobody in particular -- or every car away from the player crossed town empty (Glenn, 2026-12-14: "how come
        // we don't see agents driving in cars?")
        if (driven && link.driver < 0) drivenEmpty_.insert(key);
        (void)e;
    };
    world.each<CityCarOnLane, CityCarBody, CityCarLink, CityCarPose>(
        [&](Entity e, CityCarOnLane& on, CityCarBody& body, CityCarLink& link, CityCarPose& pose) {
            bakeMoving(e, body, link, pose, true, on.driven);
        });
    world.each<CityCarOnClock, CityCarBody, CityCarLink, CityCarPose>(
        [&](Entity e, CityCarOnClock&, CityCarBody& body, CityCarLink& link, CityCarPose& pose) {
            bakeMoving(e, body, link, pose, true, false);
        });
    std::size_t keep = 0;
    for (const Entity e : kept_.offLane) {
        const CityCarBody* body = world.alive(e) && bodies ? bodies->get(e.index) : nullptr;
        const CityCarLink* link = body && links ? links->get(e.index) : nullptr;
        const CityCarPose* pose = link && poses ? poses->get(e.index) : nullptr;
        int v = -1;
        if (!pose || onLane(e) || keptStanding(*body, *link, false, v)) continue;   // (on a lane now, or unposed; not
                                                                                       // standing: checked above)
        kept_.offLane[keep++] = e;
        bakeMoving(e, *body, *link, *pose, false, false);
    }
    kept_.offLane.resize(keep);
}

// The bounds of a group whose first `kept` instances are the standing cars' prefix (sphere `centre`, `radius`; -1:
// none): the sphere round the prefix's and the rest's, padded as refreshBounds pads (ADR-0569)
namespace {
void keptBounds(InstanceGroup* g, std::size_t kept, Vec3 centre, Real radius, bool prefixAnew) {
    if (!g) return;
    if (kept == 0 || radius < 0) { refreshBounds(g); return; }
    areaRuns(g, kept, prefixAnew);
    Vec3 c(0, 0, 0);
    const std::size_t n = g->transforms.size();
    for (std::size_t i = kept; i < n; ++i) c = c + translationOf(g->transforms[i]);
    Real r = -1;
    if (n > kept) {
        c = c / static_cast<Real>(n - kept);
        r = 0;
        for (std::size_t i = kept; i < n; ++i) r = std::max(r, (translationOf(g->transforms[i]) - c).length());
    }
    if (r >= 0) {
        // (the sphere round both spheres)
        const Vec3 d = c - centre;
        const Real dl = d.length();
        if (dl + r > radius) {
            if (dl + radius <= r) { centre = c; radius = r; }
            else {
                const Real R = (dl + radius + r) * 0.5;
                centre = dl > 1e-9 ? centre + d * ((R - radius) / dl) : centre;
                radius = R;
            }
        }
    }
    g->boundsCenter = centre;
    g->boundsRadius = radius + 5.0;
}
}  // namespace

void CityRenderSystem::syncGroups(World& world) {
    std::vector<InstanceGroup*> cars;
    cars.reserve(carGroups_.size());
    for (Entity e : carGroups_) cars.push_back(world.get<InstanceGroup>(e));
    InstanceGroup* ped = world.get<InstanceGroup>(pedGroup_);
    InstanceGroup* pedSeated = pedSeatedGroup_.valid() ? world.get<InstanceGroup>(pedSeatedGroup_) : nullptr;
    if (pedSeated) pedSeated->transforms.clear();
    InstanceGroup* pedGround = pedGroundGroup_.valid() ? world.get<InstanceGroup>(pedGroundGroup_) : nullptr;
    std::array<InstanceGroup*, engine::kLiePoses> pedLie{};
    for (std::size_t v = 0; v < pedLie.size(); ++v) {
        pedLie[v] = pedLieGroups_[v].valid() ? world.get<InstanceGroup>(pedLieGroups_[v]) : nullptr;
        if (pedLie[v]) pedLie[v]->transforms.clear();
    }
    if (pedGround) pedGround->transforms.clear();
    InstanceGroup* boardsG[2];
    for (int k = 0; k < 2; ++k) {
        boardsG[k] = crowdBoardGroups_[k].valid() ? world.get<InstanceGroup>(crowdBoardGroups_[k]) : nullptr;
        if (boardsG[k]) boardsG[k]->transforms.clear();
    }
    // a rider's board, at its feet the way it heads (activities.lua `ride`)
    auto boardUnder = [&](int ai, Real x, Real feetY, Real z, Real yaw) {
        const Ride r = sim_.rideOf(ai);
        InstanceGroup* bg = r == Ride::Skateboard ? boardsG[0] : r == Ride::Scooter ? boardsG[1] : nullptr;
        if (bg) bg->transforms.push_back(Mat4::translate(x, feetY, z) * Mat4::rotateY(yaw));
        return CityPoses::rideDeck(r);   // the deck it stands on
    };
    InstanceGroup* sig[kLensColourCount];
    for (int s = 0; s < kLensColourCount; ++s) sig[s] = world.get<InstanceGroup>(signalGroups_[s]);

    // (moving: each instance named, so the renderer draws it between its last step and this one -- InstanceGroup::ids)
    // (the car groups begin their step in syncCarEntities: the standing cars' prefix is kept, ADR-0569)
    if (ped) ped->beginStep();
    for (int s = 0; s < kLensColourCount; ++s) if (sig[s]) sig[s]->transforms.clear();

    pedAgentIds_.assign(1, {});
    // RT_DUMP_STATS: where the sync goes, section by section (the island profile: 13 ms a bake)
    static const bool syncStats = std::getenv("RT_DUMP_STATS") != nullptr;
    static double secMs[7] = {0, 0, 0, 0, 0, 0, 0};
    static int secCalls = 0;
    auto secT = std::chrono::steady_clock::now();
    double bakeSec[7] = {0, 0, 0, 0, 0, 0, 0};   // (this bake's, for the spike line)
    const auto syncT0 = std::chrono::steady_clock::now();
    auto sec = [&](int k) {
        if (!syncStats) return;
        const auto n = std::chrono::steady_clock::now();
        const double d = std::chrono::duration<double, std::milli>(n - secT).count();
        secMs[k] += d;
        bakeSec[k] += d;
        secT = n;
    };
    const auto& agents = sim_.agents();
    // the draw cache: a new bake; every 600, drop what has not been drawn for that long
    if (++drawBake_ % 600 == 0)
        for (auto it = drawCache_.begin(); it != drawCache_.end();)
            it = drawBake_ - it->second.used > 600 ? drawCache_.erase(it) : std::next(it);
    // the K tier only, ascending (agents() order): a far agent has no render membership
    for (int nearIdx : sim_.streetAgents()) {
        const std::size_t ai = static_cast<std::size_t>(nearIdx);
        const Agent& a = agents[ai];
        // P4: a far (V) agent has NO render membership — no instance, no lamp,
        // no kinematic proxy (the physics diff keys off these id lists).
        if (ped && !pedsExternallyOwned_) {   // walkers owned externally: no bake
            if (!sim_.pedVisible(static_cast<int>(ai))) continue;   // indoors / riding
            // HOW TALL (people.lua band heights by age): every pose scaled about its feet, or its hip on a seat
            const Real s = sim_.bodyScale(static_cast<int>(ai));
            const Mat4 sized = Mat4::scale(s, s, s);
            CitySim::RestPose rp;
            if (sim_.restPose(static_cast<int>(ai), rp)) {   // sitting (M5), on the grass, lying in the sun
                const Mat4 yaw = Mat4::rotateY(std::atan2(rp.face.x, rp.face.y));
                if (rp.kind == CitySim::RestPose::Kind::Seat) {
                    if (pedSeated) pedSeated->transforms.push_back(Mat4::translate(rp.pos.x, rp.hip, rp.pos.y) * yaw * sized);
                } else if (rp.kind == CitySim::RestPose::Kind::SitGround) {
                    if (pedGround)
                        pedGround->transforms.push_back(
                            Mat4::translate(rp.pos.x, groundAt(rp.pos.x, rp.pos.y) + kGroundSitHip * s, rp.pos.y) * yaw * sized);
                } else if (InstanceGroup* lie = pedLie[ai % pedLie.size()]) {   // on its back, head away from the way
                    // it faces (its feet point there), in its own pose of the few
                    const Real bed = rp.raised ? rp.hip : groundAt(rp.pos.x, rp.pos.y);   // (a lounger's, or the ground)
                    lie->transforms.push_back(Mat4::translate(rp.pos.x, bed + kLieHalfDepth * s, rp.pos.y) *
                                                 yaw * Mat4::rotateX(-engine::PI * 0.5) * sized);
                }
                continue;
            }
            Real feet = 0;
            const Mat4 pose = sim_.poses().walkerStandingPose(sim_, static_cast<int>(ai), params_.pedSize.y, &feet);
            boardUnder(static_cast<int>(ai), pose.m[0][3], feet, pose.m[2][3], std::atan2(a.heading.x, a.heading.y));
            ped->push(pose, movingId(a, 0));
            pedAgentIds_[0].push_back(static_cast<int>(ai));
        }
    }
    sec(0);
    // THE CARS, which are entities and no row of the sim's (ADR-0444, ADR-0453), into the car groups
    syncCarEntities(world, cars);

    // THE SIGNAL HEADS (ADR-0456): each shows what the new driving's lamps show for the traffic arriving by the arm
    // it is attached to (driving::headAt): its face in its post instance's bottom row (mesh.vert lights that lamp),
    // its arrow as a separate lens beside it. Dark where the new driving does not drive (the old levels): there is no
    // other clock. The pole assembly (signalPostGroup_) is static and left untouched.
    sec(1);
    tieSignalHeads(world);
    if (InstanceGroup* pg = signalPostGroup_.valid() ? world.get<InstanceGroup>(signalPostGroup_) : nullptr) {
        // A PHASE ON THE JOB POOL (ADR-0561, sim_phase.h): each head's lamps read off the driving's clock on its own,
        // its face into its own post instance; then the arrows' lenses, in head order (the island: 3,019 heads)
        const std::size_t heads = std::min(signalHeads_.size(), pg->transforms.size());
        headShows_.resize(heads);
        engine::sim_phase::decide(static_cast<int>(heads), [&](int i) {
            const std::size_t k = static_cast<std::size_t>(i);
            headShows_[k] = signalHeadShows(k);
            pg->transforms[k].m[3][0] = static_cast<Real>(headFaceNumber(headShows_[k].face));
        });
        for (std::size_t k = 0; k < heads; ++k) {
            const driving::HeadShows& h = headShows_[k];
            if (h.arrow == driving::Lamp::Dark) continue;
            InstanceGroup* lens = sig[static_cast<int>(h.arrow == driving::Lamp::GreenArrow ? LensColour::Green : LensColour::Amber)];
            if (lens) lens->transforms.push_back(signalHeads_[k].arrowLens[h.arrowFor == driving::Movement::NearTurn ? 1 : 0]);
        }
    }

    // (THE MID-RANGE BAND of the old far tier's stand-ins went with the tiers, ADR-0499: a far person on a walk is drawn by
    // the GPU crowd, ADR-0495)
    farDrawn_ = 0;

    for (std::size_t v = 0; v < cars.size(); ++v)
        if (v < kept_.standing.size()) keptBounds(cars[v], kept_.standing[v], kept_.centre[v], kept_.radius[v], kept_.rebuilt);
        else refreshBounds(cars[v]);
    refreshBounds(ped);
    refreshBounds(pedSeated);
    refreshBounds(pedGround);
    for (InstanceGroup* lie : pedLie) refreshBounds(lie);
    for (InstanceGroup* bg : boardsG) refreshBounds(bg);
    for (int s = 0; s < kLensColourCount; ++s) refreshBounds(sig[s]);
    syncBeachThings(world);

    sec(2);
    // SEE-INTO VEHICLES. The clear glass rides exactly its bodies' transforms
    // (bodies and agent ids were pushed in lockstep above), and the driver is
    // posed on the same pose, on the driver's seat. (The passengers a bus or a
    // cab carried went with them, ADR-0460.)
    {
        // (the people at the wheel and astride, ADR-0711: a look each, by the vehicle)
        std::vector<InstanceGroup*> drivers, riders;
        for (Entity g : driverLooks_) drivers.push_back(world.get<InstanceGroup>(g));
        for (Entity g : riderLooks_) riders.push_back(world.get<InstanceGroup>(g));
        for (InstanceGroup* g : drivers) if (g) g->beginStep();
        for (InstanceGroup* g : riders) if (g) g->beginStep();
        // THE NEAR SWAP (fleet v2): the kNearCount moving cars nearest the camera, within kNearIn m (kept
        // until kNearOut, so a car at the edge does not flicker), draw clear glass, their cabin and driver.
        // Centred on the camera, not the player (Glenn, 2026-12-14: flying the camera round the city showed no
        // drivers at all, because the cars it looked at were all far from the player). Playing, the camera is on
        // the player anyway. Before the first frame: the sim's centre.
        {
            constexpr Real kNearIn = 50.0, kNearOut = 58.0;
            constexpr std::size_t kNearCount = 12;
            std::vector<std::pair<Real, int>> cand;
            int noCabin = 0;
            if (haveSwapCentre_ || sim_.hasTierCenter()) {
                const Vec2 c = haveSwapCentre_ ? swapCentre_ : sim_.tierCenter();
                for (std::size_t v = 0; v < cars.size() && v < carSeeInto_.size(); ++v) {
                    if (!cars[v] || carSeeInto_[v]) continue;
                    // (from the standing cars' prefix on: nobody is at the wheel of any of those, ADR-0569)
                    const std::size_t from = v < kept_.standing.size() ? kept_.standing[v] : 0;
                    for (std::size_t k = from; k < carAgentIds_[v].size() && k < cars[v]->transforms.size(); ++k) {
                        const int ai = carAgentIds_[v][k];
                        if (!atWheel(ai)) continue;   // a car left at the kerb is not swapped: nobody in it
                        // (where the car is drawn: a household car's driver is not where the car is, ADR-0444)
                        const Mat4& xf = cars[v]->transforms[k];
                        const Real d = (Vec2(xf.m[0][3], xf.m[2][3]) - c).length();
                        if (d >= (nearSwap_.count(ai) ? kNearOut : kNearIn)) continue;
                        if (!carInteriorGroups_[v].valid()) { ++noCabin; continue; }   // (nothing to see in: kept opaque)
                        cand.push_back({d, ai});
                    }
                }
            }
            std::sort(cand.begin(), cand.end());
            nearSwap_.clear();
            for (std::size_t i = 0; i < cand.size() && i < kNearCount; ++i) nearSwap_.insert(cand[i].second);
            nearNoCabin_ = noCabin;
        }
        for (std::size_t v = 0; v < cars.size() && v < carGlassGroups_.size(); ++v) {
            if (!cars[v]) continue;
            const bool always = carSeeInto_[v] != 0;
            const std::vector<int>& ids = carAgentIds_[v];
            InstanceGroup* clear = carGlassGroups_[v].valid() ? world.get<InstanceGroup>(carGlassGroups_[v]) : nullptr;
            InstanceGroup* opaque = carGlassOpaqueGroups_[v].valid() ? world.get<InstanceGroup>(carGlassOpaqueGroups_[v]) : nullptr;
            InstanceGroup* cabin = carInteriorGroups_[v].valid() ? world.get<InstanceGroup>(carInteriorGroups_[v]) : nullptr;
            // THE STANDING CARS' GLASS (ADR-0569): the prefix's, kept with their bodies; baked anew with them
            const std::size_t standing = v < kept_.standing.size() ? kept_.standing[v] : 0;
            // (a model whose prefix was patched this bake takes its glass's whole: every standing car's, from the body's)
            const bool anew = kept_.rebuilt || v >= kept_.clear.size() || (v < kept_.edits.size() && !kept_.edits[v].empty());
            if (anew) {
                if (kept_.clear.size() != cars.size()) {
                    kept_.clear.assign(cars.size(), 0);
                    kept_.opaque.assign(cars.size(), 0);
                    kept_.cabin.assign(cars.size(), 0);
                }
                if (clear) clear->beginStep();
                if (opaque) opaque->beginStep();
                if (cabin) cabin->beginStep();
            } else {
                if (clear) clear->beginStepKeeping(kept_.clear[v]);
                if (opaque) opaque->beginStepKeeping(kept_.opaque[v]);
                if (cabin) cabin->beginStepKeeping(kept_.cabin[v]);
            }
            for (std::size_t k = anew ? 0 : standing; k < cars[v]->transforms.size(); ++k) {
                if (anew && k == standing) {
                    kept_.clear[v] = clear ? clear->transforms.size() : 0;
                    kept_.opaque[v] = opaque ? opaque->transforms.size() : 0;
                    kept_.cabin[v] = cabin ? cabin->transforms.size() : 0;
                }
                const Mat4& xf = cars[v]->transforms[k];
                const uint64_t body = k < cars[v]->ids.size() ? cars[v]->ids[k] : 0;   // its parts ride its name
                const int ai = k < ids.size() ? ids[k] : -1;
                // near-swapped only when the slot HAS a cabin to show (a kit body without one keeps its glass
                // opaque rather than showing an empty shell through clear glass)
                const bool seen = always || (nearSwap_.count(ai) && cabin);
                if (seen) {
                    if (clear) clear->push(xf, body | 1);
                    if (cabin) cabin->push(xf, body | 2);
                } else if (opaque) {
                    opaque->push(xf, body | 1);
                } else if (clear) {
                    clear->push(xf, body | 1);   // a slot with no opaque form keeps its clear glass
                }
            }
            if (anew && standing >= cars[v]->transforms.size()) {   // (all of them standing: the counts after the last)
                kept_.clear[v] = clear ? clear->transforms.size() : 0;
                kept_.opaque[v] = opaque ? opaque->transforms.size() : 0;
                kept_.cabin[v] = cabin ? cabin->transforms.size() : 0;
            }
            const Vec3 kc = v < kept_.centre.size() ? kept_.centre[v] : Vec3(0, 0, 0);
            const Real kr = v < kept_.radius.size() ? kept_.radius[v] : Real(-1);
            keptBounds(clear, kept_.clear[v], kc, kr, anew);
            keptBounds(opaque, kept_.opaque[v], kc, kr, anew);
            keptBounds(cabin, kept_.cabin[v], kc, kr, anew);
            const bool hasDriver = carHasDriver_[v] != 0;
            // a seat with bars is ridden astride (a motorbike's, a bicycle's); a wheel is driven (a car's, a bus's)
            const std::vector<InstanceGroup*>& pool = v < carSeatGeom_.size() && !carSeatGeom_[v].wheel ? riders : drivers;
            if (!hasDriver || pool.empty()) continue;
            const Real fit = v < carSeatGeom_.size() ? engine::seatFit(carSeatGeom_[v].headroom) : Real(1);   // (under its roof)
            for (std::size_t k = standing; k < ids.size() && k < cars[v]->transforms.size(); ++k) {
                const int ai = ids[k];
                if (!always && (!nearSwap_.count(ai) || !carInteriorGroups_[v].valid())) continue;   // behind opaque glass: nobody to see
                const Mat4& xf = cars[v]->transforms[k];
                // NOBODY SITS IN A PARKED CAR (Glenn: "npc bodies sitting dormant in their parked cars ... They should
                // either be in a house dormant or disappeared"): a driver is in the seat only while the car is on a
                // trip (moving); at rest the person is indoors and the car stands empty
                if (!atWheel(ai)) continue;
                const uint64_t body = k < cars[v]->ids.size() ? cars[v]->ids[k] : 0;
                if (InstanceGroup* g = pool[lookOf(body, pool.size())])
                    g->push(xf * Mat4::trs(carDriverSeat_[v], Quat(), Vec3(fit, fit, fit)), body | 3);
            }
        }
        for (InstanceGroup* g : drivers) refreshBounds(g);
        for (InstanceGroup* g : riders) refreshBounds(g);
    }

    sec(3);
    // Debug widgets: a ground footprint (coloured by state) + a forward arrow per
    // agent, scaled to the agent's speed so it reads as the present trajectory.
    {
        constexpr int kStateCount = static_cast<int>(Agent::State::Count);
        InstanceGroup* foot[kStateCount];
        for (int s = 0; s < kStateCount; ++s) {
            foot[s] = world.get<InstanceGroup>(footprintGroups_[s]);
            if (foot[s]) foot[s]->transforms.clear();
        }
        InstanceGroup* fwd = world.get<InstanceGroup>(forwardGroup_);
        if (fwd) fwd->transforms.clear();
        InstanceGroup* cone = world.get<InstanceGroup>(visionGroup_);
        if (cone) cone->transforms.clear();
        // The navgraph view is a static bake: copy it in when the HUD is on,
        // leave the groups empty when it's off (mirrors the vanishing rings).
        InstanceGroup* navL = world.get<InstanceGroup>(navLinkGroup_);
        InstanceGroup* navN = world.get<InstanceGroup>(navNodeGroup_);
        const bool showNav = debugWidgets_ && showWalkPoints_;
        if (navL) navL->transforms = showNav ? navLinkBake_ : std::vector<Mat4>{};
        if (navN) navN->transforms = showNav ? navNodeBake_ : std::vector<Mat4>{};
        // City-plan outlines (static bakes, same show-or-empty pattern).
        const bool showPlan = debugWidgets_ && showPlan_;
        if (showPlan && !planBaked_) bakePlanOutlines(world);
        InstanceGroup* blk = world.get<InstanceGroup>(blockGroup_);
        InstanceGroup* lot = world.get<InstanceGroup>(lotGroup_);
        if (blk) blk->transforms = showPlan ? blockBake_ : std::vector<Mat4>{};
        if (lot) lot->transforms = showPlan ? lotBake_ : std::vector<Mat4>{};
        // Collider prisms (static bake, same pattern).
        const bool showCol = debugWidgets_ && showColliders_;
        InstanceGroup* colS = world.get<InstanceGroup>(colliderStripGroup_);
        InstanceGroup* colP = world.get<InstanceGroup>(colliderPostGroup_);
        if (colS) colS->transforms = showCol ? colliderStripBake_ : std::vector<Mat4>{};
        if (colP) colP->transforms = showCol ? colliderPostBake_ : std::vector<Mat4>{};
        const auto& agents = sim_.agents();
        for (std::size_t ai = 0; ai < agents.size() && debugWidgets_; ++ai) {
            const Agent& a = agents[ai];
            Real x = a.pos.x, z = a.pos.y;
            Vec2 heading = a.heading;
            // Where this agent is TRYING to go (the arrow's tip): the ghost's
            // short-horizon intent by default; the bridge's pursuit target when
            // the body is external.
            Vec2 goal = a.pos + a.heading * (2.0 + a.speed);
            Agent::State ringState = a.state;   // body truth may override below
            // Externally-owned walkers (ADR-0062): the widget must ring the
            // PHYSICAL body, not the planner ghost — the ghost legitimately runs
            // ahead or behind, and a ring around it is an empty circle on the
            // ground. Use the bridge-reported real pose; a walker with no
            // reported body (not yet spawned) draws none.
            if (pedsExternallyOwned_) {
                const std::vector<ExternalAgentPose>& poses = externalPedPoses_;
                bool reported = false;
                for (const ExternalAgentPose& p : poses)
                    if (p.agentId == static_cast<int>(ai)) {
                        x = p.pos.x;
                        z = p.pos.y;
                        heading = p.heading;
                        goal = p.target;
                        if (p.stateOverride >= 0 &&
                            p.stateOverride < static_cast<int>(Agent::State::Count))
                            ringState = static_cast<Agent::State>(p.stateOverride);
                        reported = true;
                        break;
                    }
                if (!reported) continue;
            }
            // Projected onto the GROUND like painted road markings (always
            // visible the way lane paint is), just proud of the asphalt/sidewalk.
            Real y = groundAt(x, z) + a.elevation + 0.06;
            // Ring sized to the body, proud of it so the painted rim always shows
            const Real radius = params_.pedSize.x * 0.9 * 1.2;
            InstanceGroup* fg = foot[static_cast<int>(ringState)];
            if (showAgentWidgets_ && fg) fg->transforms.push_back(
                Mat4::trs(Vec3(x, y, z), Quat(), Vec3(radius, 1, radius)));
            if (showAgentWidgets_ && fwd && a.moving) {
                // The INTENT arrow: from the agent to where it's trying to go —
                // the pursuit target for external bodies, the ghost's short-
                // horizon aim otherwise. Reads as "this is my plan".
                Vec2 toGoal(goal.x - x, goal.y - z);
                Real dist = std::sqrt(toGoal.x * toGoal.x + toGoal.y * toGoal.y);
                Real len = std::max(Real(0.8), std::min(Real(8.0), dist));
                Real yaw = dist > 1e-4 ? std::atan2(toGoal.x, toGoal.y)
                                       : std::atan2(heading.x, heading.y);
                fwd->transforms.push_back(Mat4::trs(
                    Vec3(x, y, z), Quat::fromAxisAngle(Vec3(0, 1, 0), yaw),
                    Vec3(0.30, 1, len)));   // wide enough to read at street level
            }
            // The sensing wedge: what this walker can SEE, yawed to its heading
            // and scaled to its cone range (the half-angle is baked into the
            // mesh). Moving walkers only, and just below the ring so the two
            // never z-fight.
            InstanceGroup* cg = cone;
            if (showVisionCones_ && cg && a.moving) {
                const Real range = kPedConeRange;
                Real coneYaw = std::atan2(heading.x, heading.y);
                cg->transforms.push_back(Mat4::trs(
                    Vec3(x, y - 0.01, z),
                    Quat::fromAxisAngle(Vec3(0, 1, 0), coneYaw),
                    Vec3(range, 1, range)));
            }
        }
        for (int s = 0; s < kStateCount; ++s) refreshBounds(foot[s]);
        refreshBounds(fwd);
        refreshBounds(cone);
        refreshBounds(navL);
        refreshBounds(navN);
        // Block/lot outlines are ONE city-wide merged mesh drawn at a single
        // identity transform, so their extent lives in the MESH geometry, not
        // the transforms. refreshBounds derives the cull sphere from the
        // transforms, which for one identity instance collapses to a ~5 m
        // sphere at the origin — so the whole overlay popped in and out with
        // view direction (device: "they're glued together as one object and
        // the origin determines if it appears"). Give them a city-wide sphere.
        if (blk) { blk->boundsCenter = Vec3(0, 0, 0); blk->boundsRadius = 6000.0; }
        if (lot) { lot->boundsCenter = Vec3(0, 0, 0); lot->boundsRadius = 6000.0; }
    }

    sec(4);
    // Car lamps (ADR-0342): each drawn car's lit lamps onto its body instance, and the bus signs. Always baked.
    syncCarLamps(world);
    syncBusBoards(world);
    syncBusDoors(world);
    sec(5);
    // THE SLOW BAKES (#364; RT_DUMP_STATS, RT_SYNC_SPIKE_MS, default 3): each one, by section, and whether it baked the
    // standing cars' prefix anew (and that bake's parts); every 300 bakes, how many were slow, the mean and the p99, and
    // how many bakes baked the prefix anew
    if (syncStats) {
        static const double slowMs = std::getenv("RT_SYNC_SPIKE_MS") ? std::atof(std::getenv("RT_SYNC_SPIKE_MS")) : 3.0;
        static std::vector<double> window;
        static int slow = 0, slowAnew = 0, anewInWindow = 0;
        const double total = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - syncT0).count();
        window.push_back(total);
        if (kept_.rebuilt) ++anewInWindow;
        // (RT_SYNC_TRACE=<file>: every bake's time and whether it baked the prefix anew, one line each, for exact counts)
        static FILE* trace = std::getenv("RT_SYNC_TRACE") ? std::fopen(std::getenv("RT_SYNC_TRACE"), "w") : nullptr;
        if (trace) {
            std::fprintf(trace, "%.4f %d\n", total, kept_.rebuilt ? 1 : 0);
            std::fflush(trace);
        }
        if (total >= slowMs) {
            ++slow;
            if (kept_.rebuilt) ++slowAnew;
            LOG_INFO << "[stats] SLOW BAKE " << total << " ms: agents " << bakeSec[0] << ", parked cars " << bakeSec[1]
                     << ", signals + bounds " << bakeSec[2] << ", see-into " << bakeSec[3] << ", debug " << bakeSec[4]
                     << ", lamps " << bakeSec[5] << " | prefix "
                     << (kept_.rebuilt ? "ANEW" : "kept");
            if (kept_.rebuilt)
                LOG_INFO << "[stats]   the prefix anew: " << anewStanding_ << " standing; scan " << anewScanMs_ << ", sort "
                         << anewSortMs_ << ", push " << anewPushMs_ << ", bounds " << anewBoundsMs_ << " ms";
        }
        if (window.size() >= 300) {
            std::vector<double> sorted = window;
            std::sort(sorted.begin(), sorted.end());
            double sum = 0;
            for (double d : sorted) sum += d;
            LOG_INFO << "[stats] group sync over " << sorted.size() << " bakes: mean " << sum / static_cast<double>(sorted.size())
                     << " ms, p99 " << sorted[sorted.size() * 99 / 100] << " ms, max " << sorted.back() << " ms; " << slow
                     << " at or over " << slowMs << " ms (" << slowAnew << " of them baked the prefix anew); " << anewInWindow
                     << " bakes baked the prefix anew";
            window.clear();
            slow = slowAnew = anewInWindow = 0;
        }
    }
    if (syncStats && ++secCalls % 300 == 0) {
        LOG_INFO << "[stats] group sync ms per bake: agents " << secMs[0] / secCalls << ", parked cars " << secMs[1] / secCalls
                 << ", signals + bounds " << secMs[2] / secCalls << ", see-into vehicles " << secMs[3] / secCalls
                 << ", debug widgets " << secMs[4] / secCalls << ", car lamps " << secMs[5] / secCalls;
        for (double& m : secMs) m = 0;
        secCalls = 0;
    }
}

// PEOPLE INSIDE (campus M4). The sim rests an indoor agent at its place's door, undrawn; a streamed interior's
// furniture set says where in the building a body can be. Once a second: count who is indoors at each streamed
// building's place, and put that many on its seats and beds (planOccupants -- the same seats for the same count, so
// a refresh adds or removes people rather than shuffling them), marking the spots taken so the player is not
// offered someone's seat.
void CityRenderSystem::stepIndoors(World& world, Real dt) {
    indoorAcc_ += dt;
    if (indoorAcc_ < 1.0) return;
    indoorAcc_ = 0;
    InstanceGroup* sit = indoorSitGroup_.valid() ? world.get<InstanceGroup>(indoorSitGroup_) : nullptr;
    InstanceGroup* body = indoorBodyGroup_.valid() ? world.get<InstanceGroup>(indoorBodyGroup_) : nullptr;
    if (!sit || !body) return;
    sit->transforms.clear();
    body->transforms.clear();
    indoorDrawn_ = 0;
    const engine::CityBuildings* cb = nullptr;
    world.each<engine::CityBuildings>([&](Entity, engine::CityBuildings& c) { cb = &c; });
    // A SLOT: one place's people on its own pieces -- each shop unit's (its staff behind the counter, its customers at
    // its tables), and the building's own (the flats, the offices) on the rest
    struct Slot { PlaceId place; std::vector<uint8_t> units; int people = 0, staff = 0; };
    struct Inside { engine::Interactables* set; Entity setEntity; int building; std::vector<Slot> slots; };
    std::vector<Inside> inside;
    world.each<engine::Interactables>([&](Entity setEntity, engine::Interactables& set) {
        if (set.building < 0 || !cb || set.building >= static_cast<int>(cb->records.size())) return;
        // which interior this is: its shop units' floor heights (a storey window of a tower has its own, or none)
        std::vector<double> unitsKey;
        unitsKey.reserve(set.units.size());
        for (const auto& un : set.units) unitsKey.push_back(un.y0);
        auto it = buildingPlace_.find(set.building);
        if (it != buildingPlace_.end() && it->second.units != unitsKey) {
            LOG_INFO << "[indoors] building " << set.building << ": another interior window (" << it->second.units.size()
                     << " -> " << unitsKey.size() << " shop units), matched afresh";
            buildingPlace_.erase(it);
            it = buildingPlace_.end();
        }
        if (it == buildingPlace_.end()) {
            // the places whose sites are inside this building's plan; each shop unit takes the one inside its room
            // (two storeys of a mall over the same rooms: the lower unit the lower id, as they were exported)
            const engine::BuildingRecord& r = cb->records[static_cast<std::size_t>(set.building)];
            std::vector<PlaceId> cand;
            if (r.plan.size() >= 3)
                for (const Place& p : places_.places())
                    if (engine::pointInPolygon(r.plan, p.site)) cand.push_back(p.id);
            BuildingPeople bp;
            bp.units = unitsKey;
            bp.unit.assign(set.units.size(), kNoPlace);
            std::vector<std::size_t> order(set.units.size());
            for (std::size_t u = 0; u < order.size(); ++u) order[u] = u;
            std::stable_sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return set.units[x].y0 < set.units[y].y0; });
            std::vector<uint8_t> claimed(cand.size(), 0);
            for (std::size_t u : order)
                for (std::size_t c = 0; c < cand.size(); ++c)
                    if (!claimed[c] && set.units[u].rect.size() >= 3 && engine::pointInPolygon(set.units[u].rect, places_[cand[c]].site)) {
                        bp.unit[u] = cand[c];
                        claimed[c] = 1;
                        break;
                    }
            for (std::size_t c = 0; c < cand.size() && bp.whole == kNoPlace; ++c)
                if (!claimed[c]) bp.whole = cand[c];
            it = buildingPlace_.emplace(set.building, std::move(bp)).first;
            if (std::getenv("RT_CAMPUS_DEBUG")) {
                int matched = 0;
                for (PlaceId q : it->second.unit) matched += q != kNoPlace;
                std::fprintf(stderr, "[indoors] building %d (%s, campus %d, %d floors, %zu pieces): place %d, %zu shop units (%d with a place), %zu places inside\n",
                             set.building, r.recipe.c_str(), r.params.campus, r.params.floors, set.pieces.size(),
                             it->second.whole == kNoPlace ? -1 : static_cast<int>(it->second.whole), set.units.size(), matched, cand.size());
                for (std::size_t u = 0; u < set.units.size(); ++u) {
                    const auto& rr = set.units[u].rect;
                    Vec2 c(0, 0);
                    for (const Vec2& q : rr) c = c + q * (1.0 / rr.size());
                    const PlaceId q = it->second.unit[u];
                    int pieces = 0;
                    for (const engine::InteractPiece& ip : set.pieces) pieces += ip.unit == static_cast<int>(u);
                    std::fprintf(stderr, "[indoors unit] building %d unit %zu at %.1f %.1f y %.1f (%.1f x %.1f), %d pieces: place %d %s\n", set.building, u, c.x, c.y,
                                 set.units[u].y0, rr.size() > 2 ? (rr[1] - rr[0]).length() : 0.0, rr.size() > 3 ? (rr[3] - rr[0]).length() : 0.0, pieces,
                                 q == kNoPlace ? -1 : static_cast<int>(q), q == kNoPlace ? "" : places_[q].name.c_str());
                }
                for (PlaceId q : cand) {
                    bool got = false;
                    for (PlaceId x : it->second.unit) got = got || x == q;
                    if (!got) std::fprintf(stderr, "[indoors unit] building %d place %u \"%s\" (%s) site %.1f %.1f has no unit\n", set.building,
                                           static_cast<unsigned>(q), places_[q].name.c_str(), placeTypeName(places_[q].type), places_[q].site.x, places_[q].site.y);
                }
            }
        }
        const BuildingPeople& bp = it->second;
        Inside in{&set, setEntity, set.building, {}};
        Slot whole{bp.whole, std::vector<uint8_t>(set.units.size() + 1, 0)};
        whole.units[0] = 1;   // the building's own pieces, and any shop unit that found no place
        for (std::size_t u = 0; u < bp.unit.size(); ++u) {
            if (bp.unit[u] == kNoPlace) { whole.units[u + 1] = 1; continue; }
            Slot s{bp.unit[u], std::vector<uint8_t>(set.units.size() + 1, 0)};
            s.units[u + 1] = 1;
            in.slots.push_back(std::move(s));
        }
        if (bp.whole != kNoPlace) in.slots.push_back(std::move(whole));
        if (!in.slots.empty()) inside.push_back(std::move(in));
    });
    // WHO IS IN, AND WHO OF THEM WORKS THERE (ADR-0508): the brain's answer, by place. (It was the people resting at
    // each place's door, read from the street list -- which since ADR-0499 holds nobody indoors, so every interior
    // stood empty, its staff's posts too.)
    if (!inside.empty() && sim_.brain()) {
        sim_.brain()->insidePlaces(insideByPlace_);
        for (Inside& in : inside)
            for (Slot& s : in.slots) {
                const std::unordered_map<PlaceId, PlaceInside>::const_iterator q = insideByPlace_.find(s.place);
                if (q == insideByPlace_.end()) continue;
                s.people = q->second.people;
                s.staff = q->second.staff;
            }
    }
    const engine::FurnitureLibrary& lib = engine::FurnitureLibrary::global();
    const Real h = sim_.clockHours();
    // THE BUILDINGS' PREFAB COPIES (ADR-0522): a seat or a bed on one takes a person as the kit's do. Each building's
    // copies are held by one entity (engine::PrefabBatches), found here by the building's record.
    std::unordered_map<int, engine::Entity> holderOf;
    world.each<engine::PrefabBatches>([&](engine::Entity e, engine::PrefabBatches& b) { if (b.building >= 0) holderOf[b.building] = e; });
    // WHO IS ON WHICH SEAT (ADR-0578): the world's spot book, each place's people booking as one holder (counted, not
    // named); the player's spots are left to them
    engine::SpotBook& book = sim_.spotBook();
    for (Inside& in : inside) {
        engine::Interactables& set = *in.set;
        const std::unordered_map<int, engine::Entity>::const_iterator holder = holderOf.find(in.building);
        // this building's bookings from the last plan given back first: the plan is the same for the same count, so
        // the same seats are booked again (the player, who books outside this, never sees them let go)
        std::vector<std::pair<engine::SpotKey, int32_t>>& booked = indoorBooked_[in.building];
        for (const std::pair<engine::SpotKey, int32_t>& b : booked) book.release(b.first, b.second);
        booked.clear();
        std::vector<std::pair<uint32_t, uint32_t>>& heldSpots = indoorHeldSpots_[in.building];   // (the copies' uses on)
        std::vector<engine::BatchSpot> spots;   // the free ones
        if (holder != holderOf.end()) engine::batchSpots(world, holder->second, spots, &book);
        std::vector<std::pair<uint32_t, uint32_t>> nowSpots;
        for (Slot& s : in.slots) {
            engine::OccupantPlan plan;
            plan.holder = engine::SpotBook::insideOf(s.place);
            plan.people = s.people;
            plan.staff = s.staff;
            plan.units = &s.units;
            plan.night = (h >= 22.5 || h < 6.5) && places_[s.place].type == PlaceType::Home;   // asleep at home, not at work
            plan.lecturer = cb->records[static_cast<std::size_t>(in.building)].params.campus == 1 && s.people > 0 && !plan.night;
            plan.seed = static_cast<uint32_t>(in.building);
            const std::vector<engine::Occupant> occ =
                engine::planOccupants(set, lib, plan, spots.empty() ? nullptr : &spots, &book, in.setEntity);
            for (const engine::Occupant& o : occ) {
                if (o.batchSpot >= 0) {
                    const engine::BatchSpot& spot = spots[static_cast<std::size_t>(o.batchSpot)];
                    nowSpots.emplace_back(spot.copy, spot.use);
                    const engine::SpotKey k{engine::SpotGroup{holder->second, spot.copy}, spot.use};
                    if (book.book(k, plan.holder)) booked.emplace_back(k, plan.holder);
                } else {
                    for (uint32_t b = 0; b < 32; ++b)
                        if (o.spots & (1u << b)) {
                            const engine::SpotKey k{engine::SpotGroup{in.setEntity, o.piece}, b};
                            if (book.book(k, plan.holder)) booked.emplace_back(k, plan.holder);
                        }
                }
                (o.pose == engine::Occupant::Pose::Sit ? sit : body)->transforms.push_back(o.at);
                ++indoorDrawn_;
            }
            if (std::getenv("RT_CAMPUS_DEBUG") && s.people > 0) {
                const Place& p = places_[s.place];
                int lie = 0, stand = 0;
                for (const engine::Occupant& o : occ) { lie += o.pose == engine::Occupant::Pose::Lie; stand += o.pose == engine::Occupant::Pose::Stand; }
                int onPrefabs = 0;
                for (const engine::Occupant& o : occ) onPrefabs += o.batchSpot >= 0;
                std::fprintf(stderr, "[indoors] %.2f h building %d place %u (%s \"%s\" at %.0f %.0f): %d inside (%d staff), %zu placed (%d lying, %d standing, %d on prefab copies)\n",
                             h, in.building, static_cast<unsigned>(s.place), placeTypeName(p.type), p.name.c_str(), p.site.x, p.site.y,
                             s.people, s.staff, occ.size(), lie, stand, onPrefabs);
                for (const engine::Occupant& o : occ)   // where to stand and look at them: 3 m in front, looking back
                    if (o.pose == engine::Occupant::Pose::Stand) {
                        const Vec3 at(o.at.m[0][3], o.at.m[1][3], o.at.m[2][3]);
                        const Vec3 f = normalize(Vec3(o.at.m[0][2], 0, o.at.m[2][2]));
                        const Vec3 eye = at + f * 3.0 + Vec3(0, 0.75, 0);
                        std::fprintf(stderr, "[indoors view] place %u staff at %.2f %.2f %.2f camera %.2f %.2f %.2f -12 %.1f\n",
                                     static_cast<unsigned>(s.place), at.x, at.y, at.z, eye.x, eye.y, eye.z,
                                     std::atan2(-f.x, f.z) * 57.29577951308232);
                        break;
                    }
            }
        }
        // the prefab copies' seats a body is on now, as their own state (a rocking chair rocks): off the ones this plan
        // no longer fills, then on the new, each in the order it was planned (a seat held from one step to the next is
        // left alone: nobody is stood up and sat down again every step)
        if (holder != holderOf.end()) {
            auto among = [](const std::vector<std::pair<uint32_t, uint32_t>>& list, const std::pair<uint32_t, uint32_t>& one) {
                return std::find(list.begin(), list.end(), one) != list.end();
            };
            for (const std::pair<uint32_t, uint32_t>& was : heldSpots)
                if (!among(nowSpots, was)) engine::setBatchUseOn(world, holder->second, was.first, was.second, false);
            for (const std::pair<uint32_t, uint32_t>& is : nowSpots)
                if (!among(heldSpots, is)) engine::setBatchUseOn(world, holder->second, is.first, is.second, true);
        }
        heldSpots = nowSpots;
    }
    refreshBounds(sit);   // a group with no bounds is culled whole
    refreshBounds(body);
    // a building released since: forget what we held there
    for (auto it = indoorBooked_.begin(); it != indoorBooked_.end();) {   // (its bookings let go)
        bool live = false;
        for (const Inside& in : inside) live = live || in.building == it->first;
        if (!live)
            for (const std::pair<engine::SpotKey, int32_t>& b : it->second) book.release(b.first, b.second);
        it = live ? std::next(it) : indoorBooked_.erase(it);
    }
    for (auto it = indoorHeldSpots_.begin(); it != indoorHeldSpots_.end();) {   // (its copies went with it)
        bool live = false;
        for (const Inside& in : inside) live = live || in.building == it->first;
        it = live ? std::next(it) : indoorHeldSpots_.erase(it);
    }
}

void CityRenderSystem::step(World& world, Real dt) {
    if (!built_) return;
    // THE WEATHER the trips set out in (ADR-0610, ADR-0611): the sky's state, the hour's air and the simulation's last
    // field, copied into the sim's own before its tick (unless a test holds its own)
    if (!sim_.weatherHeld()) {
        CitySim::Weather w = sim_.weather();
        bool any = false;
        world.each<engine::WeatherNow>([&](Entity, engine::WeatherNow& now) {
            if (!now.active) return;
            w.kind = static_cast<int>(now.kind);
            w.air = now.air;
            any = true;
        });
        world.each<engine::WeatherField>([&](Entity, engine::WeatherField& f) { if (f.sim) { w.field = f.sim; any = true; } });
        w.sunY = solarElevation_;   // (the sun the last frame lit by: ADR-0727)
        any = true;
        // (the `rain` command's rain is in the field now, a disc round the camera like the panel's -- ADR-0636: the
        //  city's people get it from there, as from any rain)
        if (w.field) w.rainMmH = 0.0f;
        if (any) sim_.setWeather(std::move(w));
    }
#ifdef RT_ENABLE_SCRIPTING
    {   // HOW PEOPLE SOAK AND DRY (ADR-0616): wetness.lua's (read once, a copy of three numbers a step)
        const engine::WetBook& b = engine::wetBook();
        sim_.setPersonWetRules(CitySim::PersonWetRules{b.personSoakMm, b.personDryIndoorsH, b.personDryOutdoorsH});
    }
#endif
    stepIndoors(world, dt);
    // THE PLAYER AT A CAR'S WHEEL (ADR-0578): the driver's seat of the car they are in is theirs in the spot book (the
    // car is the group, its driver's seat spot 0) -- a household's, taken with its driver put out, or any other; let
    // go once they are out of it, however they got out. (A bus's seat is the bus ride's.)
    {
        engine::SpotBook& book = sim_.spotBook();
        Entity player, car;
        world.each<engine::Transform, engine::ControlledBy>([&](Entity e, engine::Transform&, engine::ControlledBy&) {
            if (!player.valid()) player = e;
        });
        if (const engine::InVehicle* iv = player.valid() ? world.get<engine::InVehicle>(player) : nullptr)
            if (iv->vehicle.valid() && world.has<CityCarBody>(iv->vehicle) && !world.has<CityBusRuns>(iv->vehicle)) car = iv->vehicle;
        const engine::SpotKey wheel{engine::SpotGroup{car, 0}, 0};
        const std::vector<engine::SpotKey> held = book.playerHolds();
        for (const engine::SpotKey& k : held)
            if (k.group.owner.valid() && k.group.part == 0 && !(car.valid() && k == wheel) &&
                (!world.alive(k.group.owner) || (world.has<CityCarBody>(k.group.owner) && !world.has<CityBusRuns>(k.group.owner))))
                book.release(k, engine::SpotBook::kPlayer);
        if (car.valid()) book.book(wheel, engine::SpotBook::kPlayer);
    }
    bakeDt_ = dt;   // the tilt low-pass keys its gain to the bake interval
    // CADENCE IS THE SIM'S OWN (P8.2e): hand it the level's period, scaled by
    // the adaptive load multiplier, and let it decide whether this call
    // advances anything. The bridge's job is time in, poses out — deciding a
    // system's rate one layer above the state it governs is what let the far
    // tier's bucket phase silently disagree with it.
    sim_.setTickPeriod(params_.localHz > 0.0
                           ? (1.0 / params_.localHz) * static_cast<Real>(loadMul_)
                           : 0.0);
    // Three-tier traffic (P4): feed the sim the player's position each fixed
    // step — the V/K bubble's centre. No player entity (headless tests, menu
    // scenes) clears it, and everything stays K. Inert unless the level set
    // tieredAgents; deterministic for a deterministic world.
    {
        bool haveCentre = false;
        // A FOLLOWED PERSON first (setViewFocus): the view is on them, so the bodies are drawn round them
        if (hasViewFocus_) {
            sim_.setTierCenter(viewFocus_);
            haveCentre = true;
        }
        // THE PLAYER, identified by ControlledBy — not "the first entity that
        // happens to have a CharacterController". Every walker has one of
        // those, so this used to centre the whole tier bubble on an arbitrary
        // pedestrian, and which one depended on component-pool churn. The
        // bubble decides who is simulated, drawn and given a body, so it has to
        // follow the actual player.
        world.each<engine::Transform, engine::ControlledBy>(
            [&](Entity, engine::Transform& t, engine::ControlledBy&) {
                if (haveCentre) return;
                sim_.setTierCenter(engine::Vec2(t.position.x, t.position.z));
                haveCentre = true;
            });
        // Fallback for hosts that stand in a bare character for the player (the
        // headless tier tests do exactly this). A real level's player carries
        // ControlledBy, so the walker crowd can never win the branch above.
        if (!haveCentre)
            world.each<engine::CharacterController>(
                [&](Entity e, engine::CharacterController&) {
                    if (haveCentre) return;
                    if (const engine::Transform* t = world.get<engine::Transform>(e)) {
                        sim_.setTierCenter(engine::Vec2(t->position.x, t->position.z));
                        haveCentre = true;
                    }
                });
        if (!haveCentre) sim_.clearTierCenter();
    }
    // RT_DUMP_STATS: split the fixed-step bill — CitySim::step vs the group
    // bake — so the 20fps hunt names its target (8km-city plan P6).
    static const bool dumpStats = std::getenv("RT_DUMP_STATS") != nullptr;
    if (!dumpStats) {
        sim_.step(dt, params_.hoursPerSecond);
        sim_.poses().stepCarPoses(world, sim_, dt);   // (every step: the cars' bodies are the sim's, ADR-0454)
        if (bakeThisStep_) syncGroups(world);
        return;
    }
    static double simMs = 0.0, syncMs = 0.0;
    static int calls = 0;
    const CitySim::PhaseTimes ph0 = sim_.phaseTimes();
    // THE FIXED STEP'S BILL, BY PART (the 30 fps breakdown): the sim on the steps it ticked and on the others, the
    // car poses, and inside the ticks the crowd's tick, the driving and the brain
    static double tickSimMs = 0, otherSimMs = 0, posesMs = 0, crowdMs = 0, drivingMs = 0, brainMs = 0, wetMs = 0;
    static int tickSteps = 0, otherSteps = 0;
    const double crowd0 = sim_.phaseTimes().total;
    const double driving0 = sim_.drivingHost().cost().modelMs + sim_.drivingHost().cost().watchMs + sim_.drivingHost().cost().hostMs;
    const double brain0 = sim_.brain() ? sim_.brain()->cost().ms : 0.0;
    const double wet0 = sim_.wetnessMs();
    auto t0 = std::chrono::steady_clock::now();
    sim_.step(dt, params_.hoursPerSecond);
    auto tSim = std::chrono::steady_clock::now();
    sim_.poses().stepCarPoses(world, sim_, dt);
    auto t1 = std::chrono::steady_clock::now();
    {
        const double ms = std::chrono::duration<double, std::milli>(tSim - t0).count();
        (sim_.tickedLastStep() ? tickSimMs : otherSimMs) += ms;
        (sim_.tickedLastStep() ? tickSteps : otherSteps) += 1;
        posesMs += std::chrono::duration<double, std::milli>(t1 - tSim).count();
        crowdMs += (sim_.phaseTimes().total - crowd0) / 1000.0;
        drivingMs += sim_.drivingHost().cost().modelMs + sim_.drivingHost().cost().watchMs + sim_.drivingHost().cost().hostMs - driving0;
        brainMs += (sim_.brain() ? sim_.brain()->cost().ms : 0.0) - brain0;
        wetMs += sim_.wetnessMs() - wet0;
        if (tickSteps + otherSteps >= 600) {
            const double n = tickSteps + otherSteps, tn = std::max(1, tickSteps);
            LOG_INFO << "[stats] fixed-step parts (ms a step, over " << n << " steps): the sim on its " << tickSteps << " ticks "
                     << tickSimMs / tn << " (the crowd's tick " << crowdMs / tn << ", the driving " << drivingMs / tn
                     << ", the brain " << brainMs / tn << ", people getting wet " << wetMs / tn << " (" << sim_.wetPeopleCount()
                     << " wet), the rest " << (tickSimMs - crowdMs - drivingMs - brainMs - wetMs) / tn
                     << "), on its " << otherSteps << " other steps " << otherSimMs / std::max(1, otherSteps)
                     << "; car poses " << posesMs / n;
            // the driving's tick, part by part (Driving::tickParts), over the same window
            static driving::Driving::TickParts partsWere;
            if (const driving::Driving* d = sim_.driving()) {
                const driving::Driving::TickParts& p = d->tickParts();
                const double dn = static_cast<double>(std::max<uint64_t>(1, p.ticks - partsWere.ticks));
                LOG_INFO << "[stats] the driving's tick (ms a tick, over " << (p.ticks - partsWere.ticks) << " ticks, "
                         << d->cars().size() << " cars, " << (p.decided - partsWere.decided) / dn << " deciding a tick): lists "
                         << (p.lists - partsWere.lists) / dn << ", announce " << (p.announce - partsWere.announce) / dn
                         << ", things " << (p.things - partsWere.things) / dn << " (" << (p.thingsSeen - partsWere.thingsSeen) / dn
                         << " things; their cells " << (p.thingsIndex - partsWere.thingsIndex) / dn << ", lists "
                         << (p.thingsLists - partsWere.thingsLists) / dn << "), due " << (p.due - partsWere.due) / dn
                         << ", decide " << (p.decide - partsWere.decide) / dn << ", apply " << (p.apply - partsWere.apply) / dn
                         << ", settle " << (p.settle - partsWere.settle) / dn << ", move " << (p.move - partsWere.move) / dn
                         << ", crash " << (p.crash - partsWere.crash) / dn;
                partsWere = p;
            }
            // the brain's own split (CityBrainCost, since the start)
            if (sim_.brain()) LOG_INFO << "[stats] the brain since the start: " << sim_.brain()->cost().describe();
            if (sim_.brain()) LOG_INFO << "[stats] fluid days measures: " << sim_.brain()->measuresText();
            tickSimMs = otherSimMs = posesMs = crowdMs = drivingMs = brainMs = wetMs = 0;
            tickSteps = otherSteps = 0;
        }
    }
    if (bakeThisStep_) syncGroups(world);
    auto t2 = std::chrono::steady_clock::now();
    simMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
    syncMs += std::chrono::duration<double, std::milli>(t2 - t1).count();
    // RT_SPIKE_MS=<ms>: the threshold (default 16); 0 logs every tick, what a spike is compared against
    static const double spikeMs = std::getenv("RT_SPIKE_MS") ? std::atof(std::getenv("RT_SPIKE_MS")) : 16.0;
    if (std::chrono::duration<double, std::milli>(t2 - t0).count() > spikeMs &&
        (sim_.phaseTimes().steps != ph0.steps || std::chrono::duration<double, std::milli>(t2 - t1).count() > 16.0))
        LOG_INFO << "[stats] SPIKE citysim step " << std::chrono::duration<double, std::milli>(t1 - t0).count()
                 << " ms, group sync " << std::chrono::duration<double, std::milli>(t2 - t1).count() << " ms"
                 << " | phases ms: rehash " << (sim_.phaseTimes().rehash - ph0.rehash) / 1000.0
                 << " goals " << (sim_.phaseTimes().goals - ph0.goals) / 1000.0
                 << " sensed " << (sim_.phaseTimes().sensedBuild - ph0.sensedBuild) / 1000.0
                 << " gaps " << (sim_.phaseTimes().gaps - ph0.gaps) / 1000.0
                 << " active " << (sim_.phaseTimes().activeList - ph0.activeList) / 1000.0
                 << " move " << (sim_.phaseTimes().advMove - ph0.advMove) / 1000.0
                 << " pairs " << (sim_.phaseTimes().advPairs - ph0.advPairs) / 1000.0
                 << " pop " << (sim_.phaseTimes().advPop - ph0.advPop) / 1000.0
                 << " solver " << (sim_.phaseTimes().advSolver - ph0.advSolver) / 1000.0
                 << " tail " << (sim_.phaseTimes().advance - ph0.advance) / 1000.0
                 << " total " << (sim_.phaseTimes().total - ph0.total) / 1000.0;
    if (++calls % 300 == 0) {
        // `moving` means "has an open route" — it stays true through red
        // lights, crash freezes, car-following stops and the far tier's
        // modelled junction dwells. On its own it cannot tell a jam from a
        // backlog of trips still in flight, so count the ones with actual
        // speed beside it: a big gap between the two IS the jam.
        int moving = 0, rolling = 0;
        for (const Agent& a : sim_.agents()) {
            if (a.moving) {
                ++moving;
                if (a.speed > 0.5) ++rolling;
            }
        }
        const CitySim::PhaseTimes& pt = sim_.phaseTimes();
        const double solverSteps = static_cast<double>(std::max(1, pt.steps));
        LOG_INFO << "[stats] walkers' relaxation per step: " << pt.solverWalkers / solverSteps << " walkers, "
                 << pt.solverWaiting / solverSteps << " of them waiting, " << pt.solverNeighbours / solverSteps
                 << " neighbours, " << pt.solverPasses / solverSteps << " passes (since the start)";
        LOG_INFO << "[stats] citysim step " << (simMs / calls)
                 << " ms, group sync " << (syncMs / calls)
                 << " ms (per fixed step) | hour " << sim_.clockHours()
                 << " | out on the street " << sim_.streetAgents().size()
                 << ", moving " << moving << ", rolling " << rolling
                 << " | far crowd travellers " << crowdLive_ << " drawn " << crowdDrawnSeen_;
        simMs = syncMs = 0.0;
        calls = 0;
    }
}

void CityRenderSystem::onStart(engine::FrameContext& ctx) {
    // THE THREADS THE SIM'S PHASES MAY USE during play (ADR-0560; Glenn: "so it doesn't take over the whole machine"):
    // the setting `sim.threads`, or RT_SIM_THREADS for one run
    engine::sim_phase::setThreads(static_cast<int>(ctx.settings.getDouble("sim.threads", engine::sim_phase::kDefaultSimThreads)));
    ctx.actions.bindButton("agent_widgets", engine::KeyCode::J);   // toggle debug widgets
    // Semicolon, not L: L is the car's headlight toggle (VehicleSystem), and
    // switching lights used to flash the whole block/lot plan on with it.
    ctx.actions.bindButton("plan_widgets", engine::KeyCode::Semicolon);
    ctx.actions.bindButton("brain_widgets", engine::KeyCode::Slash);   // the agent brain's overlay (CityBrainSystem)
    onSimHour_ = ctx.events.listen<engine::SimHourQuery>([this](const engine::SimHourQuery& q) {
        if (q.hours != nullptr && built_) *q.hours = sim_.clockHours();
    });
    onPin_ = ctx.events.listen<engine::PinRequest>([this](const engine::PinRequest& r) { pinRequests_.push_back(r); });
    onFindPlace_ = ctx.events.listen<engine::FindPlaceRequest>([this](const engine::FindPlaceRequest& r) {
        findPlace_ = r.name;
    });
    onLayer_ = ctx.events.listen<engine::CityLayerRequest>([this](const engine::CityLayerRequest& r) {
        layerRequests_.push_back(r);
    });
    onJitter_ = ctx.events.listen<engine::JitterRequest>([this](const engine::JitterRequest& r) {
        jitterRequests_.push_back(r);
    });
    for (const char* q : {"traffic?", "opensigns?", "findplace?", "buses?"})
        answers_.bind(ctx.commands, "CityRenderSystem", q);
    answers_.bind(ctx.commands, "CityRenderSystem", "jitter?", "nothing recorded (ask with `jitter`)");
    answers_.bind(ctx.commands, "CityRenderSystem", "pin?", "none followed");
    // `ground? x z [r]` asks (r dumps the area to RT_GROUND_DUMP); `ground?` alone reads the answer.
    if (ctx.commands != nullptr)
        answerGround_ = ctx.commands->bind("ground?", "CityRenderSystem", [this](const engine::ControlCommand& cmd) -> std::string {
            if (cmd.args.size() >= 2) {
                groundQuery_ = cmd.args[0] + " " + cmd.args[1] + (cmd.args.size() >= 3 ? " " + cmd.args[2] : "");
                return "ok staged (poll `ground?` with no args)";
            }
            return "ok " + groundResult_;
        });
    bindDrivingVerbs(ctx);
}

void CityRenderSystem::feedGpuCrowd(engine::FrameContext& ctx) {
    if (!built_ || !farPedGroup_.valid()) return;
    World& world = ctx.world;
    if (!crowdInit_) {
        crowdInit_ = true;
        if (std::getenv("RT_NO_FAR_BAND")) return;
        const bool onGpu = ctx.renderer.supportsGpuCrowd();
        // what a traveller is drawn as: the band's stand-in, the box person
        std::vector<engine::Renderer::CrowdKind> kinds;
        const InstanceGroup* pg = world.get<InstanceGroup>(farPedGroup_);
        if (!pg) return;
        kinds.push_back({pg->mesh, pg->material, 0.9f, static_cast<float>(farPedDistance), 60.0f});
        if (onGpu) ctx.renderer.setCrowdKinds(kinds);
        farCrowdKinds_ = kinds;
        // every walk's segments, each way, with their heights (the walks' own: a bridge's sidewalk is up on the bridge)
        const engine::RoadModel* model = sim_.roads();
        if (!model || !model->built) return;   // (no walks: no far travellers)
        const engine::LaneGraph& G = model->laneLevel;
        crowdWalkSeg_.assign(G.walks.size(), 0);
        uint32_t segs = 0;
        for (std::size_t w = 0; w < G.walks.size(); ++w) {
            crowdWalkSeg_[w] = segs;
            segs += G.walks[w].curve.count > 1 ? G.walks[w].curve.count - 1 : 0;
        }
        crowdRevBase_ = segs;
        std::vector<float> L(static_cast<std::size_t>(segs) * 2 * 6);
        crowdLinkLen_.assign(static_cast<std::size_t>(segs) * 2, 0.0f);
        for (std::size_t w = 0; w < G.walks.size(); ++w) {
            const engine::Range c = G.walks[w].curve;
            for (uint32_t j = 0; j + 1 < c.count; ++j) {
                const Vec2 a = G.points[c.first + j], b = G.points[c.first + j + 1];
                const float ha = static_cast<float>(G.heights[c.first + j]), hb = static_cast<float>(G.heights[c.first + j + 1]);
                const uint32_t f = crowdWalkSeg_[w] + j, r = crowdRevBase_ + f;
                float* o = &L[static_cast<std::size_t>(f) * 6];
                o[0] = static_cast<float>(a.x); o[1] = ha; o[2] = static_cast<float>(a.y);
                o[3] = static_cast<float>(b.x); o[4] = hb; o[5] = static_cast<float>(b.y);
                float* q = &L[static_cast<std::size_t>(r) * 6];
                q[0] = o[3]; q[1] = o[4]; q[2] = o[5];
                q[3] = o[0]; q[4] = o[1]; q[5] = o[2];
                crowdLinkLen_[f] = crowdLinkLen_[r] = static_cast<float>((b - a).length());
            }
        }
        if (onGpu) ctx.renderer.setCrowdLinks(L);
        else crowdLinks_ = std::move(L);
        gpuCrowd_ = onGpu;
        cpuCrowd_ = !onGpu;
        // THE CPU BAND STOPS HERE, so empty what it drew. It runs in the fixed step and this in the frame's update: a
        // fixed step before the first update filled the stand-in groups with every far car round the spawn, and with
        // the band off nothing cleared them -- a frozen first-frame snapshot of box cars on the streets and the
        // freeway for the whole session, drawn by the ordinary instanced path, no collider (Glenn: "a black small
        // cube on top of a gray bigger rectilinear block. I could pass through them").
        if (InstanceGroup* g = world.get<InstanceGroup>(farPedGroup_)) g->transforms.clear();
        LOG_INFO << "[citysim] far crowd placed on the " << (onGpu ? "GPU: " : "CPU: ") << kinds.size() << " kinds, " << segs << " walk segments each way";
    }
    if (!gpuCrowd_ && !cpuCrowd_) return;
    const std::vector<Agent>& agents = sim_.agents();
    bool all = false;
    sim_.takeCrowdChanges(crowdChanges_, all);
    if (crowdSlot_.size() != agents.size()) { crowdSlot_.assign(agents.size(), -1); all = true; }
    const std::size_t arenaBefore = crowdArena_.size() / 2;
    crowdDirtySlots_.clear();
    constexpr uint32_t kPedKind = 0;   // (the one kind: the box person)
    auto refresh = [&](int i) {
        const Agent& a = agents[static_cast<std::size_t>(i)];
        const engine::RoadModel* model = sim_.roads();
        const bool live = model && !a.released && !a.playerControlled &&
                          a.farWalk && a.route.found && a.leg >= 0 && a.leg < static_cast<int>(a.route.steps.size());
        int& slot = crowdSlot_[static_cast<std::size_t>(i)];
        if (!live) {
            if (slot >= 0) {
                crowdGarbage_ += crowdRec_[static_cast<std::size_t>(slot)].routeLen;
                crowdRec_[static_cast<std::size_t>(slot)] = engine::Renderer::CrowdAgent{};
                crowdOwner_[static_cast<std::size_t>(slot)] = -1;
                crowdFree_.push_back(slot);
                crowdDirtySlots_.push_back(static_cast<uint32_t>(slot));
                --crowdLive_;
                slot = -1;
            }
            return;
        }
        if (slot < 0) {
            if (!crowdFree_.empty()) { slot = crowdFree_.back(); crowdFree_.pop_back(); }
            else { slot = static_cast<int>(crowdRec_.size()); crowdRec_.emplace_back(); crowdOwner_.push_back(-1); }
            crowdOwner_[static_cast<std::size_t>(slot)] = i;
            ++crowdLive_;
        }
        engine::Renderer::CrowdAgent r = crowdRec_[static_cast<std::size_t>(slot)];
        // ITS SPAN, laid from where it is (W3): the segments of the steps it has left, the first from the segment it
        // stands on; dist0 is how far into that first segment it is
        const engine::LaneGraph& G = model->laneLevel;
        if (r.live) crowdGarbage_ += r.routeLen;
        r.routeOff = static_cast<uint32_t>(crowdArena_.size() / 2);
        const auto segOf = [&](const engine::Range& c, Real at) {   // the segment of a walk's curve holding `at`
            const Real* s0 = G.along.data() + c.first;
            const Real* s1 = s0 + c.count;
            const std::ptrdiff_t k = std::upper_bound(s0, s1, at) - s0 - 1;
            return static_cast<uint32_t>(std::clamp<std::ptrdiff_t>(k, 0, static_cast<std::ptrdiff_t>(c.count) - 2));
        };
        float cum = 0;
        uint32_t laid = 0;
        Real cur = 0;
        Vec2 curDir(1, 0);
        for (std::size_t k = static_cast<std::size_t>(a.leg); k < a.route.steps.size(); ++k) {
            const engine::roads::WalkStep& s = a.route.steps[k];
            const engine::Range c = G.walks[s.walk.index].curve;
            if (c.count < 2) continue;
            Real from = s.from;
            if (k == static_cast<std::size_t>(a.leg)) {   // from where it stands
                const Real along = std::fabs(s.to - s.from);
                from = s.from + (s.forward ? 1.0 : -1.0) * std::min(a.distOnLeg, along);
                cur = from;
            }
            const uint32_t jf = segOf(c, from), jt = segOf(c, s.to);
            const uint32_t base = crowdWalkSeg_[s.walk.index];
            auto push = [&](uint32_t seg) {
                uint32_t bits;
                std::memcpy(&bits, &cum, sizeof bits);
                crowdArena_.push_back(seg);
                crowdArena_.push_back(bits);
                cum += crowdLinkLen_[seg];
                ++laid;
            };
            if (s.forward) {
                if (k == static_cast<std::size_t>(a.leg)) {
                    r.dist0 = static_cast<float>(cur - G.along[c.first + jf]);
                    curDir = G.points[c.first + jf + 1] - G.points[c.first + jf];
                }
                for (uint32_t j = jf; j <= jt; ++j) push(base + j);
            } else {
                if (k == static_cast<std::size_t>(a.leg)) {
                    r.dist0 = static_cast<float>(G.along[c.first + jf + 1] - cur);
                    curDir = G.points[c.first + jf] - G.points[c.first + jf + 1];
                }
                for (uint32_t j = jf + 1; j-- > jt;) push(crowdRevBase_ + base + j);
            }
        }
        r.routeLen = laid;
        r.t0 = static_cast<float>(a.vLastTick);
        r.speed = static_cast<float>(a.speed > 0.3 ? a.speed : 1.3 * a.speedFactor);
        const Real dl = curDir.length();
        const Vec2 dir = dl > 1e-6 ? curDir * (1.0 / dl) : Vec2(1, 0);
        const engine::roads::WalkStep& s0 = a.route.steps[static_cast<std::size_t>(a.leg)];
        r.side = static_cast<float>(dot(a.pos - G.pointAt(s0.walk, cur), Vec2(dir.y, -dir.x)));
        r.kind = kPedKind;
        r.live = 1u | (static_cast<uint32_t>(std::lround(std::clamp(a.wet, 0.0f, 1.0f) * 255.0f)) << 8);   // (+ how wet: ADR-0616)
        crowdRec_[static_cast<std::size_t>(slot)] = r;
        crowdDirtySlots_.push_back(static_cast<uint32_t>(slot));
    };
    if (all) for (int i = 0; i < static_cast<int>(agents.size()); ++i) refresh(i);
    else for (int i : crowdChanges_) if (i >= 0 && i < static_cast<int>(agents.size())) refresh(i);
    // HOW WET THE FAR PEOPLE ARE (ADR-0616/0617): a record is written when its trip changes; its wetness is brought up
    // to date a slice of the records a frame (all of them every 120 frames, in slot order), each rewritten only if its
    // 8-bit wetness changed -- no frame pays for the whole crowd at once (it was a 3.8 ms spike every two seconds)
    {
        static const bool timeIt = std::getenv("RT_DUMP_STATS") != nullptr;
        const auto w0 = std::chrono::steady_clock::now();
        const std::size_t total = crowdRec_.size();
        const std::size_t slice = (total + 119) / 120;
        std::size_t rewritten = 0;
        for (std::size_t k = 0; k < slice && total > 0; ++k) {
            const std::size_t slot = crowdWetCursor_++ % total;
            engine::Renderer::CrowdAgent& r = crowdRec_[slot];
            const int owner = crowdOwner_[slot];
            if (!(r.live & 1u) || owner < 0 || owner >= static_cast<int>(agents.size())) continue;
            const uint32_t want = static_cast<uint32_t>(std::lround(std::clamp(agents[static_cast<std::size_t>(owner)].wet, 0.0f, 1.0f) * 255.0f));
            if (want == ((r.live >> 8) & 255u)) continue;
            r.live = 1u | (want << 8);
            crowdDirtySlots_.push_back(static_cast<uint32_t>(slot));
            ++rewritten;
        }
        if (timeIt) {
            static double ms = 0;
            static std::size_t frames = 0, written = 0;
            ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
            written += rewritten;
            if (++frames == 600) {
                LOG_INFO << "[stats] far people's wetness re-sync " << ms / frames << " ms a frame, " << static_cast<double>(written) / frames
                         << " records rewritten a frame (a slice of " << slice << " of " << total << ")";
                ms = 0;
                frames = written = 0;
            }
        }
    }
    // the arena: compacted when its garbage outweighs what is live (every record's route re-laid, every record sent)
    bool relaid = false;
    if (crowdGarbage_ > 1000000 && crowdGarbage_ * 2 > crowdArena_.size() / 2) {
        std::vector<uint32_t> fresh;
        fresh.reserve(crowdArena_.size() / 2);
        for (engine::Renderer::CrowdAgent& r : crowdRec_) {
            if (!r.live) continue;   // (its span keeps its base leg: the entries move together)
            const uint32_t off = static_cast<uint32_t>(fresh.size() / 2);
            fresh.insert(fresh.end(), crowdArena_.begin() + r.routeOff * 2, crowdArena_.begin() + (r.routeOff + r.routeLen) * 2);
            r.routeOff = off;
        }
        crowdArena_.swap(fresh);
        crowdGarbage_ = 0;
        relaid = true;
    }
    if (cpuCrowd_) {
        placeFarCrowd(ctx);
        return;
    }
    if (relaid || crowdArena_.size() / 2 > arenaBefore) ctx.renderer.setCrowdRoutes(crowdArena_, relaid ? 0 : arenaBefore);
    if (relaid || all || !crowdDirtySlots_.empty()) ctx.renderer.setCrowdAgents(crowdRec_, crowdDirtySlots_, relaid || all);
    ctx.renderer.setCrowdClock(static_cast<float>(sim_.seconds()));
    // THE POSED WALKERS (ADR-0528): their kinds after the far ones, when they grew; their records when a tick wrote them;
    // and how far through the tick this frame is drawn -- the walker entities' own (drawnAgentPos at the last fixed step,
    // blended toward it by the frame's interpolation), so a walker looks the same as a record and as an entity
    if (nearCrowd_.kindsVersion != nearKindsSent_) {
        std::vector<engine::Renderer::CrowdKind> all = farCrowdKinds_;
        all.insert(all.end(), nearCrowd_.kinds.begin(), nearCrowd_.kinds.end());
        ctx.renderer.setCrowdKinds(all);
        nearKindsSent_ = nearCrowd_.kindsVersion;
        nearPosedSent_ = nearCrowd_.posedVersion - 1;   // (the runs laid again: the records sent again too)
    }
    // THE CLIPS the near people are posed by (ADR-0691), when one was added
    if (nearCrowd_.clipsVersion != nearClipsSent_) {
        ctx.renderer.setCrowdClips(nearCrowd_.clipFrames, nearCrowd_.clips);
        nearClipsSent_ = nearCrowd_.clipsVersion;
    }
    // the tick records and the step records (ADR-0691), as one list, when either changed
    const bool newTick = nearCrowd_.posedVersion != nearPosedSent_;
    if (newTick || nearCrowd_.steppedVersion != nearSteppedSent_) {
        nearSent_.assign(nearCrowd_.posed.begin(), nearCrowd_.posed.end());
        nearSent_.insert(nearSent_.end(), nearCrowd_.stepped.begin(), nearCrowd_.stepped.end());
        ctx.renderer.setCrowdPosed(nearSent_, newTick);
        nearPosedSent_ = nearCrowd_.posedVersion;
        nearSteppedSent_ = nearCrowd_.steppedVersion;
    }
    {
        const Real period = sim_.tickPeriod();
        const Real alpha = std::clamp(ctx.interpolation, 0.0, 1.0);
        const Real behind = (1.0 - alpha) * ctx.clock.fixedStep();
        // the step records' slide: the frame's own blend between the last two steps (the entities'), and last frame's in
        // this step's terms -- one less for each step since (ADR-0691)
        const float stepFrac = static_cast<float>(alpha);
        const float stepPrev = stepFracValid_ ? stepFracLast_ - static_cast<float>(nearCrowd_.steps - stepsAtFrame_) : stepFrac;
        stepFracLast_ = stepFrac;
        stepsAtFrame_ = nearCrowd_.steps;
        stepFracValid_ = true;
        ctx.renderer.setCrowdPosedClock(static_cast<float>(tickSlideFraction(sim_.secondsSinceTick() - behind, period)), stepFrac,
                                        stepPrev);
    }
    crowdDrawnSeen_ = static_cast<int>(ctx.renderer.crowdDrawn());
}

// THE FAR CROWD WITHOUT A GPU ONE (WebGPU, a headset): every record placed at the sim's clock,
// those in the stand-in's range drawn as one instance group. Every frame, so they move smoothly between ticks.
void CityRenderSystem::placeFarCrowd(engine::FrameContext& ctx) {
    InstanceGroup* g = ctx.world.get<InstanceGroup>(farPedGroup_);
    if (!g || farCrowdKinds_.empty()) return;
    const engine::Renderer::CrowdKind& kind = farCrowdKinds_[0];
    const Vec3 eye = ctx.view.camera.position;
    const float now = static_cast<float>(sim_.seconds());
    g->material.noShadow = true;   // (as the GPU crowd's far kinds: thousands would fill the shadow pass's instances)
    g->transforms.clear();
    Mat4 m;
    for (const engine::Renderer::CrowdAgent& r : crowdRec_) {
        if (!farTravellerModel(r, crowdLinks_, crowdArena_, now, kind.yOffset, m)) continue;
        const Real d = (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - eye).length();
        if (d <= kind.maxDistance && d >= kind.minDistance) g->transforms.push_back(m);
    }
    g->boundsCenter = eye;
    g->boundsRadius = kind.maxDistance + 2.0;
    g->drawDistance = kind.maxDistance;
    crowdDrawnSeen_ = static_cast<int>(g->transforms.size());   // (in range, before the view's cull)
}

void CityRenderSystem::listSignedStaff() {
    if (signedStaffOf_ == sim_.agents().size() && !signedStaff_.empty()) return;
    const auto& ag = sim_.agents();
    signedStaff_.clear();
    for (std::size_t i = 0; i < ag.size(); ++i) {
        const PlaceId w = ag[i].workPlace;
        if (w != kNoPlace && w < static_cast<PlaceId>(signedPlace_.size()) && w < static_cast<PlaceId>(places_.size()) && signedPlace_[w])
            signedStaff_.push_back(static_cast<int>(i));
    }
    signedAtWork_.resize(signedStaff_.size());
    for (std::size_t k = 0; k < signedStaff_.size(); ++k)   // all of them once, so the first count is whole
        signedAtWork_[k] = sim_.atWorkNow(ag[static_cast<std::size_t>(signedStaff_[k])]) ? 1 : 0;
    shiftCursor_ = 0;
    signedStaffOf_ = ag.size();
}

void CityRenderSystem::dealOpenSigns(World& world, Vec3 cam) {
    Real nearD = 1e30;
    Vec3 nearAt, nearN;
    std::vector<uint16_t> hired;
    if (signedPlace_.size() != places_.size()) {   // once: which places have a sign (the rest need nobody counted)
        signedPlace_.assign(places_.size(), 0);
        world.each<engine::OpenSigns>([&](Entity, engine::OpenSigns& os) {
            for (int ai : os.place) {
                const PlaceId pid = ai >= 0 && ai < static_cast<int>(placeOfAuthored_.size()) ? placeOfAuthored_[static_cast<std::size_t>(ai)] : kNoPlace;
                if (pid != kNoPlace && pid < static_cast<PlaceId>(signedPlace_.size())) signedPlace_[pid] = 1;
            }
        });
    }
    // WHO IS ON SHIFT, from the signed places' staff (listed once per population: places are assigned at build) and
    // their at-work flags, which update() refreshes a thirtieth at a time -- walking the island's 238k agents and
    // taking 7k schedule snapshots here, every half second, was an 8 ms frame twice a second (a stutter)
    listSignedStaff();
    std::vector<int> staff;
    hired.assign(places_.size(), 0);
    onShift_.assign(places_.size(), 0);
    for (std::size_t k = 0; k < signedStaff_.size(); ++k) {
        const int ai = signedStaff_[k];
        const PlaceId w = sim_.agents()[static_cast<std::size_t>(ai)].workPlace;
        if (hired[w] < 0xFFFF) ++hired[w];
        if (signedAtWork_[k] && onShift_[w] < 0xFFFF) ++onShift_[w];
        if (w == signWatch_) staff.push_back(ai);
    }
    PlaceId nearPid = kNoPlace;
    const Real clock = sim_.clockHours();
    int signs = 0, lit = 0, closed = 0, unstaffed = 0, noHire = 0;
    world.each<engine::OpenSigns, InstanceGroup>([&](Entity, engine::OpenSigns& os, InstanceGroup& g) {
        bool changed = false;
        for (std::size_t k = 0; k < os.at.size(); ++k) {
            const int ai = os.place[k];
            const PlaceId pid = ai >= 0 && ai < static_cast<int>(placeOfAuthored_.size()) ? placeOfAuthored_[static_cast<std::size_t>(ai)] : kNoPlace;
            bool on = false;
            if (pid != kNoPlace && pid < static_cast<PlaceId>(onShift_.size())) {
                const bool open = places_[pid].openAt(clock), staffed = onShift_[pid] > 0;
                on = open && staffed;
                closed += !open;
                unstaffed += open && !staffed;
                noHire += open && !staffed && hired[pid] == 0;
            }
            ++signs;
            lit += on;
            const uint8_t v = on ? 1 : 0;
            if (os.lit[k] != v) { os.lit[k] = v; changed = true; }
            if (on) {
                const Vec3 at(os.at[k].m[0][3], os.at[k].m[1][3], os.at[k].m[2][3]);
                if ((at - cam).length() < nearD) { nearD = (at - cam).length(); nearAt = at; nearN = Vec3(os.at[k].m[0][2], 0, os.at[k].m[2][2]); nearPid = pid; }
            }
        }
        if (!changed) return;
        InstanceGroup* dark = world.get<InstanceGroup>(os.dark);
        g.transforms.clear();
        if (dark) dark->transforms.clear();
        for (std::size_t k = 0; k < os.at.size(); ++k) {
            if (os.lit[k]) g.transforms.push_back(os.at[k]);
            else if (dark) dark->transforms.push_back(os.at[k]);
        }
    });
    // the nearest lit sign's place and its staff (as of the last deal): where each one is and whether the sim has them
    // at work -- the answer to "the sign is lit but nobody's in there"
    std::string who;
    if (signWatch_ != kNoPlace && signWatch_ < places_.size()) {
        const Place& wp = places_[signWatch_];
        int drawnFor = 0;   // stepIndoors' buildings that draw THIS place's people
        for (const auto& kv : buildingPlace_) {
            drawnFor += kv.second.whole == signWatch_;
            for (PlaceId q : kv.second.unit) drawnFor += q == signWatch_;
        }
        char h[256];
        std::snprintf(h, sizeof(h), " | place %u %s \"%s\" door %.1f %.1f, %d streamed buildings draw its people; staff:",
                      static_cast<unsigned>(signWatch_), placeTypeName(wp.type), wp.name.c_str(), wp.door.x, wp.door.y, drawnFor);
        who = h;
        for (int ai : staff) {
            const Agent& a = sim_.agents()[static_cast<std::size_t>(ai)];
            char b[160];
            std::snprintf(b, sizeof(b), " %d[act %d%s%s at %.0f %.0f]", ai, static_cast<int>(a.activity), a.indoors ? " in" : "",
                          a.moving ? " moving" : "", a.pos.x, a.pos.y);
            if (who.size() < 1500) who += b;
        }
    }
    signWatch_ = nearPid;
    char buf[256];
    std::snprintf(buf, sizeof(buf), "nearest lit %.1f %.1f %.1f facing %.2f %.2f (%.0f m); %d OPEN signs: %d lit, %d closed for the night, %d open but nobody on shift (%d with nobody hired) (%.2f h)",
                  nearAt.x, nearAt.y, nearAt.z, nearN.x, nearN.z, nearD < 1e29 ? nearD : -1.0, signs, lit, closed, unstaffed, noHire, clock);
    answers_.set("opensigns?", buf + who);
}

void CityRenderSystem::measureJitter(engine::FrameContext& ctx) {
    for (const engine::JitterRequest& req : jitterRequests_) {
        int id = req.agent;
        const int frames = req.frames;
        const Vec3 cam = ctx.view.camera.position;
        if (id < 0) {   // the nearest moving walker (the cars are entities, which `jitter` does not follow yet)
            Real best = 80.0 * 80.0;
            const auto& ag = sim_.agents();
            for (std::size_t i = 0; i < ag.size(); ++i) {
                const Agent& a = ag[i];
                if (a.speed < 0.5 || a.released || !sim_.pedVisible(static_cast<int>(i))) continue;
                const Real dx = a.pos.x - cam.x, dz = a.pos.y - cam.z;
                if (dx * dx + dz * dz < best) { best = dx * dx + dz * dz; id = static_cast<int>(i); }
            }
        }
        jitterAgent_ = id;
        jitterFrames_ = std::max(10, frames);
        jitter_.clear();
        answers_.set("jitter?", id < 0 ? "no moving walker near" : "recording agent " + std::to_string(id));
    }
    jitterRequests_.clear();
    if (jitterAgent_ < 0 || jitterAgent_ >= static_cast<int>(sim_.agents().size())) return;
    const Agent& a = sim_.agents()[static_cast<std::size_t>(jitterAgent_)];
    // where the RENDERER draws its body this frame: the baked instance, between its last step and this one by the
    // frame's interpolation when the group names its instances (InstanceGroup::ids), else as baked
    const uint64_t want = movingId(a, 0);
    bool found = false;
    Mat4 drawnM;
    Vec3 p(a.pos.x, 0, a.pos.y);
    std::vector<Entity> drawn = carGroups_;
    drawn.push_back(pedGroup_);
    for (Entity e : drawn) {
        const InstanceGroup* g = ctx.world.get<InstanceGroup>(e);
        if (!g) continue;
        for (std::size_t i = 0; i < g->ids.size() && i < g->transforms.size(); ++i) {
            if (g->ids[i] != want) continue;
            const Mat4& cur = g->transforms[i];
            p = Vec3(cur.m[0][3], 0, cur.m[2][3]);
            drawnM = cur;
            static const bool noLerp = std::getenv("RT_NO_INSTANCE_LERP") != nullptr;   // (as the renderer draws it)
            for (std::size_t j = 0; !noLerp && j < g->prevIds.size() && j < g->prevTransforms.size(); ++j)
                if (g->prevIds[j] == want) {
                    const Mat4& pr = g->prevTransforms[j];
                    const Real al = ctx.interpolation;
                    p = Vec3(pr.m[0][3] + (cur.m[0][3] - pr.m[0][3]) * al, 0, pr.m[2][3] + (cur.m[2][3] - pr.m[2][3]) * al);
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 4; ++c) drawnM.m[r][c] = pr.m[r][c] + (cur.m[r][c] - pr.m[r][c]) * al;
                    break;
                }
            found = true;
            break;
        }
        if (found) break;
    }
    // the camera in the vehicle's own drawn frame (the rotation's columns are its axes): what a rider sees move
    const Vec3 rel = ctx.view.camera.position - Vec3(drawnM.m[0][3], drawnM.m[1][3], drawnM.m[2][3]);
    Vec3 inV;
    for (int c = 0; c < 3; ++c) {
        const Vec3 axis(drawnM.m[0][c], drawnM.m[1][c], drawnM.m[2][c]);
        const Real len2 = std::max(axis.lengthSquared(), Real(1e-12));
        (c == 0 ? inV.x : c == 1 ? inV.y : inV.z) = dot(rel, axis) / len2;
    }
    jitter_.push_back({p, ctx.view.camera.position, ctx.frameDelta, inV});
    if (static_cast<int>(jitter_.size()) < jitterFrames_) return;
    // per frame: how far it moved over how long the frame was -- an even glide is a steady speed every frame;
    // a shake is speeds jumping about (a frame that moved it nothing, then one that moved it double)
    auto stats = [&](auto pick, Real& mean, Real& cv, int& still) {
        std::vector<Real> v;
        for (std::size_t i = 1; i < jitter_.size(); ++i) {
            const Real dt = std::max(jitter_[i].dt, Real(1e-4));
            const Vec3 d = pick(jitter_[i]) - pick(jitter_[i - 1]);
            v.push_back(std::sqrt(d.x * d.x + d.z * d.z) / dt);
        }
        mean = 0;
        for (Real x : v) mean += x;
        mean /= std::max<std::size_t>(1, v.size());
        Real var = 0;
        still = 0;
        for (Real x : v) { var += (x - mean) * (x - mean); still += x < mean * 0.25 ? 1 : 0; }
        cv = mean > 1e-6 ? std::sqrt(var / std::max<std::size_t>(1, v.size())) / mean : 0;
    };
    Real vm, vcv, cm, ccv, rm, rcv;
    int vs, cs, rs;
    stats([](const JitterSample& s) { return s.at; }, vm, vcv, vs);
    stats([](const JitterSample& s) { return s.cam; }, cm, ccv, cs);
    stats([](const JitterSample& s) { return s.cam - s.at; }, rm, rcv, rs);   // the camera against the vehicle
    // THE SHAKE ITSELF: frame-to-frame jerk of the camera against the vehicle -- the second difference of their
    // offset, which a steady ride (however it turns or brakes, a frame at a time) keeps near zero, mm
    Real jerk = 0, vjerk = 0;
    for (std::size_t i = 2; i < jitter_.size(); ++i) {
        const Vec3 r0 = jitter_[i - 2].cam - jitter_[i - 2].at, r1 = jitter_[i - 1].cam - jitter_[i - 1].at,
                   r2 = jitter_[i].cam - jitter_[i].at;
        const Vec3 j = r2 - r1 * 2.0 + r0;
        jerk += j.x * j.x + j.z * j.z;
        const Vec3 vj = jitter_[i].at - jitter_[i - 1].at * 2.0 + jitter_[i - 2].at;
        vjerk += vj.x * vj.x + vj.z * vj.z;
    }
    Real inJerk = 0;   // the camera's jerk in the vehicle's own frame: the shake a rider sees, mm
    for (std::size_t i = 2; i < jitter_.size(); ++i) {
        const Vec3 j = jitter_[i].inVehicle - jitter_[i - 1].inVehicle * 2.0 + jitter_[i - 2].inVehicle;
        inJerk += j.lengthSquared();
    }
    const Real nj = static_cast<Real>(std::max<std::size_t>(1, jitter_.size() - 2));
    inJerk = std::sqrt(inJerk / nj) * 1000.0;
    jerk = std::sqrt(jerk / nj) * 1000.0;
    vjerk = std::sqrt(vjerk / nj) * 1000.0;
    Real dtMean = 0;
    for (const JitterSample& s : jitter_) dtMean += s.dt;
    dtMean /= static_cast<Real>(jitter_.size());
    char b[512];
    std::snprintf(b, sizeof b,
                  "agent %d over %zu frames (%.1f ms/frame, sim tick %.1f ms): vehicle %.2f m/s cv %.2f still %d | "
                  "camera %.2f m/s cv %.2f still %d | camera-vs-vehicle %.3f m/s, jerk %.1f mm (vehicle's own %.1f mm), "
                  "in the vehicle's frame %.2f mm",
                  jitterAgent_, jitter_.size(), dtMean * 1000.0, sim_.tickPeriod() * 1000.0, vm, vcv, vs, cm, ccv, cs, rm,
                  jerk, vjerk, inJerk);
    answers_.set("jitter?", b);
    jitterAgent_ = -1;
    jitter_.clear();
}

void CityRenderSystem::update(engine::FrameContext& ctx) {
    // where the camera is, for the near swap (drivers drawn in the cars nearest what you are looking at)
    swapCentre_ = Vec2(ctx.view.camera.position.x, ctx.view.camera.position.z);
    haveSwapCentre_ = true;
    feedGpuCrowd(ctx);
    // the OPEN signs' staff: a thirtieth of them asked "at work?" each frame (dealOpenSigns counts the flags)
    if (built_ && !signedStaff_.empty()) {
        const std::size_t n = (signedStaff_.size() + 29) / 30;
        for (std::size_t j = 0; j < n; ++j) {
            if (shiftCursor_ >= signedStaff_.size()) shiftCursor_ = 0;
            signedAtWork_[shiftCursor_] = sim_.atWorkNow(sim_.agents()[static_cast<std::size_t>(signedStaff_[shiftCursor_])]) ? 1 : 0;
            ++shiftCursor_;
        }
    }
    // Stage the sun for the bake's car lamps (see solarElevation_).
    solarElevation_ = ctx.view.lighting.solarElevation;
    solarStaged_ = true;
    if (built_ && !busBoardsTried_ && sim_.buses().any()) makeBusBoards(ctx);
    ctx.view.lights.channel(engine::LightChannel::Traffic) = trafficLights_;   // (ADR-0362; picked by LightSystem)
    // (The parked fire engines' ladders went with the fire engines, which were rows of the old driving's vehicle list:
    // ADR-0461.)
    // Per-frame so the key edge is never missed by the fixed-step tick.
    if (ctx.actions.pressed("agent_widgets")) debugWidgets_ = !debugWidgets_;
    if (ctx.actions.pressed("brain_widgets")) showBrain_ = !showBrain_;   // (the brain's markers, plan and names)
    // Semicolon flips the city-plan layer (blocks + lots) — and switches the
    // master on when it was off, so the key works standalone on web (no ImGui
    // panel there).
    if (ctx.actions.pressed("plan_widgets")) {
        showPlan_ = !showPlan_;
        if (showPlan_) debugWidgets_ = true;
    }
    // `overlay <layer>` and the web debug panel (rt_web_city): CityLayerRequests
    // set the same flags the J and ; keys flip, so the page's checkboxes and the
    // keys share them.
    for (const engine::CityLayerRequest& r : layerRequests_) {
        if (r.layer == "master") debugWidgets_ = r.on;
        else if (r.layer == "agents") showAgentWidgets_ = r.on;
        else if (r.layer == "cones") showVisionCones_ = r.on;
        else if (r.layer == "nav") showWalkPoints_ = r.on;
        else if (r.layer == "plan") showPlan_ = r.on;
        else if (r.layer == "brain") showBrain_ = r.on;
    }
    layerRequests_.clear();

    // Ground probe (channel `ground? x z`, the seam-diagnosis tool): answer
    // with the carved field, the lifted groundAt, and the nearest nav link's
    // deck height at the projected point — the numbers that separate "the
    // terrain is wrong" from "the road is wrong" from "the pad is wrong".
    {
        // (the counts below walk every agent on the island: kept only while a probe is asking -- see answers_: any of
        // this system's questions within the last minute. The first question after a quiet spell answers from the last
        // count. `parking?`, the old driving's bays and garage stalls, went with it: ADR-0462.)
        const bool asked = answers_.secondsSinceAsked() < 60.0;
        if (++parkingTick_ % 60 == 0 && asked) {
            const Vec2 cam(ctx.view.camera.position.x, ctx.view.camera.position.z);
            // `traffic?` (the city's next ten: "the streets look empty"): the people within 300 m of the camera -- on
            // foot, indoors, in the full sim -- and the piles. (The old driving's cars, counted here until ADR-0461, are
            // gone; the driving's cars are `driving?`'s.)
            {
                int nearPeds = 0, nearIndoors = 0, nearK = 0;
                const auto& ag = sim_.agents();
                for (std::size_t i = 0; i < ag.size(); ++i) {
                    const Agent& a = ag[i];
                    if ((a.pos - cam).lengthSquared() > 300.0 * 300.0) continue;
                    if (a.moving || !a.indoors) ++nearK;
                    if (a.indoors) ++nearIndoors;
                    else ++nearPeds;
                }
                // PILES (Glenn: "all the agents and vehicles are starting in one place... on top of one another like
                // it's some spawn point"): drawn near K agents by 1.5 m cell -- how many stand in a cell with 3+ others,
                // the biggest pile, and who is in it
                std::unordered_map<int64_t, std::vector<int>> pile;
                for (int nearIdx : sim_.streetAgents()) {
                    const Agent& a = ag[static_cast<std::size_t>(nearIdx)];
                    if (a.released || !sim_.pedVisible(nearIdx)) continue;
                    if ((a.pos - cam).lengthSquared() > 300.0 * 300.0) continue;
                    const int64_t cx = static_cast<int64_t>(std::floor(a.pos.x / 1.5)), cz = static_cast<int64_t>(std::floor(a.pos.y / 1.5));
                    pile[(cx << 32) ^ (cz & 0xffffffff)].push_back(nearIdx);
                }
                int piled = 0;
                const std::vector<int>* worst = nullptr;
                for (const auto& [k, v] : pile) {
                    if (v.size() >= 4) piled += static_cast<int>(v.size());
                    if (!worst || v.size() > worst->size()) worst = &v;
                }
                std::string pileWho;
                if (worst && worst->size() >= 4) {
                    int mov = 0;
                    std::map<int, int> homes, acts;
                    for (int i : *worst) {
                        const Agent& a = ag[static_cast<std::size_t>(i)];
                        mov += a.moving;
                        ++homes[a.home];
                        ++acts[static_cast<int>(a.activity)];
                    }
                    const Agent& a0 = ag[static_cast<std::size_t>(worst->front())];
                    char pb[256];
                    std::snprintf(pb, sizeof(pb), "; piled 4+ to a 1.5 m spot: %d agents, the worst %zu at %.1f,%.1f (%d moving, %zu homes, acts",
                                  piled, worst->size(), a0.pos.x, a0.pos.y, mov, homes.size());
                    pileWho = pb;
                    for (const auto& [k, n] : acts) pileWho += " " + std::to_string(k) + ":" + std::to_string(n);
                    pileWho += ")";
                    if (std::getenv("RT_TRAFFIC_DEBUG"))
                        for (std::size_t q = 0; q < worst->size() && q < 6; ++q) {
                            const int i = (*worst)[q];
                            const Agent& a = ag[static_cast<std::size_t>(i)];
                            const bool on = CitySim::onRoute(a);
                            const int walk = on ? static_cast<int>(a.route.steps[static_cast<std::size_t>(a.leg)].walk.index) : -1;
                            const int next = on && a.leg + 1 < static_cast<int>(a.route.steps.size())
                                                 ? static_cast<int>(a.route.steps[static_cast<std::size_t>(a.leg + 1)].walk.index) : -1;
                            char qb[260];
                            std::snprintf(qb, sizeof(qb), " {%d st %d v %.2f step %d/%zu walk %d len %.1f d %.1f next walk %d why %d gap %.2f/%.2f}",
                                          i, static_cast<int>(a.state), a.speed, a.leg, a.route.steps.size(), walk,
                                          on ? sim_.legLength(a, a.leg) : -1.0, a.distOnLeg, next,
                                          sim_.holdWhyOf(i), std::min(sim_.gapOf(i), Real(99)), sim_.minGapOf(i));
                            pileWho += qb;
                        }
                } else {
                    pileWho = "; piled 4+ to a 1.5 m spot: " + std::to_string(piled);
                }
                char tb[256];
                std::snprintf(tb, sizeof(tb), "within 300 m: %d out of doors, %d indoors, %d out on the street",
                              nearPeds, nearIndoors, nearK);
                // ...and the figures drawn in the seats: riders astride (a bike's) and drivers at the wheel (a car seen into,
                // a bus), each with the nearest one's spot and which way it faces -- a probe aims there
                struct Seated { int n = 0; Vec3 at{0, 0, 0}; Vec2 facing{0, 0}; Real d = 1e30; };
                Seated riders, drivers;
                const auto count = [&](const InstanceGroup* g, Seated& s) {
                    if (!g) return;
                    for (const Mat4& m : g->transforms) {
                        ++s.n;
                        const Vec3 at(m.m[0][3], m.m[1][3], m.m[2][3]);
                        const Real d = (Vec2(at.x, at.z) - cam).length();
                        if (d < s.d) { s.d = d; s.at = at; s.facing = Vec2(m.m[0][2], m.m[2][2]); }
                    }
                };
                for (Entity g : riderLooks_) count(ctx.world.get<InstanceGroup>(g), riders);
                for (Entity g : driverLooks_) count(ctx.world.get<InstanceGroup>(g), drivers);
                char rb[480];
                std::snprintf(rb, sizeof(rb),
                              "; riders astride %d drawn, nearest %.1f %.1f %.1f (%.0f m); drivers seen at the wheel %d (cars seen into "
                              "%zu; %d more at the wheel in reach whose model has no cabin), nearest %.1f %.1f %.1f (%.0f m) facing %.2f %.2f",
                              riders.n, riders.at.x, riders.at.y, riders.at.z, riders.n ? riders.d : -1.0, drivers.n, nearSwap_.size(), nearNoCabin_,
                              drivers.at.x, drivers.at.y, drivers.at.z, drivers.n ? drivers.d : -1.0, drivers.facing.x, drivers.facing.y);
                answers_.set("traffic?", std::string(tb) + pileWho + rb);
            }
        }
        // THE OPEN SIGNS (storefronts stage 3): once a second, every window's sign lit while its place is open and
        // someone who works there is at work; `opensigns?` says how many
        if (built_ && parkingTick_ % 30 == 0) dealOpenSigns(ctx.world, ctx.view.camera.position);
        // `pin <id>` / `unpin <id>` (FOLLOW an agent: in the full sim wherever it goes)
        // `findplace <name>`: the places whose name contains it -- where, what, open now, and who is in (the brain's answer)
        {
            const std::string fq = findPlace_;
            if (!fq.empty()) {
                findPlace_.clear();
                std::string res;
                const Real h = sim_.clockHours();
                std::unordered_map<PlaceId, PlaceInside> insideFresh;
                for (const Place& p : places_.places()) {
                    if (p.name.find(fq) == std::string::npos || res.size() > 1200) continue;
                    if (insideFresh.empty() && sim_.brain()) sim_.brain()->insidePlaces(insideFresh);
                    const std::unordered_map<PlaceId, PlaceInside>::const_iterator q = insideFresh.find(p.id);
                    const int in = q == insideFresh.end() ? 0 : q->second.people;
                    const int staff = q == insideFresh.end() ? 0 : q->second.staff;
                    char b[256];
                    std::snprintf(b, sizeof(b), "%s%u %s \"%s\" site %.1f %.1f door %.1f %.1f %s (%.1f-%.1f h), %d in (%d staff)",
                                  res.empty() ? "" : "; ", static_cast<unsigned>(p.id), placeTypeName(p.type), p.name.c_str(), p.site.x, p.site.y,
                                  p.door.x, p.door.y, p.openAt(h) ? "open" : "closed", p.openHour, p.closeHour, in, staff);
                    res += b;
                }
                answers_.set("findplace?", res.empty() ? "no place named like that" : res);
            }
        }
        {
            std::vector<engine::PinRequest> pins;
            pins.swap(pinRequests_);
            for (const engine::PinRequest& pr : pins) {
                const int id = pr.agent;
                if (id >= 0 && id < static_cast<int>(sim_.agents().size()))   // (every person is simulated: ADR-0499)
                    answers_.set("pin?", "nothing to pin: every person is the brain's, simulated wherever they are (agent " +
                                             std::to_string(id) + ")");
            }
        }
        const std::string q = groundQuery_;
        if (!q.empty()) {
            groundQuery_.clear();
            double qx = 0, qz = 0, qr = 0;
            const int nq = std::sscanf(q.c_str(), "%lf %lf %lf", &qx, &qz, &qr);
            if (nq == 3 && qr > 0) {   // `ground? x z r`: dump the deck spines within r to RT_GROUND_DUMP (JSON)
                const char* path = std::getenv("RT_GROUND_DUMP");
                if (FILE* fp = path ? std::fopen(path, "w") : nullptr) {
                    auto near = [&](engine::Vec2 p) { return (p - engine::Vec2(qx, qz)).length() < qr; };
                    std::fprintf(fp, "{\"spines\":[");
                    bool first = true;
                    for (const engine::RoadDeckField& f : decks_)
                        for (const engine::UnionSpine& sp : f.spines) {
                            bool any = false;
                            for (const engine::Vec2& p : sp.points) any = any || near(p);
                            if (!any) continue;
                            std::fprintf(fp, "%s{\"layer\":%d,\"pts\":[", first ? "" : ",", sp.layer);
                            for (std::size_t i = 0; i < sp.points.size(); ++i)
                                std::fprintf(fp, "%s[%.2f,%.2f,%.2f,%.2f]", i ? "," : "", sp.points[i].x, sp.points[i].y,
                                             i < sp.yAbs.size() ? sp.yAbs[i] : 0.0, i < sp.hw.size() ? sp.hw[i] : sp.halfWidth);
                            std::fprintf(fp, "]}");
                            first = false;
                        }
                    // (the old driving's cars, drawn vs the decks under them, were listed here until ADR-0461; a car
                    // entity's tyres against the road are wheelGaps')
                    std::fprintf(fp, "]}\n");
                    std::fclose(fp);
                    groundResult_ = std::string("dumped ") + path;
                } else {
                    groundResult_ = "err set RT_GROUND_DUMP to a writable path";
                }
            } else if (nq >= 2) {
                const double carved = heightAt_ ? heightAt_(qx, qz) : 0.0;
                char buf[512];
                std::snprintf(buf, sizeof buf, "%.1f %.1f carved=%.2f lifted=%.2f drawn=%.2f", qx, qz, carved,
                              carved + roadLift_, groundAt(qx, qz));
                std::string out = buf;
                // every drawn surface over the point (which deck, at what height)
                for (const engine::RoadDeckField& f : decks_) {
                    double y;
                    if (f.heightAt(qx, qz, 0.5, &y)) { std::snprintf(buf, sizeof buf, " deckAt=%.2f", y); out += buf; }
                }
                {   // the nearest drawn deck spine within 40 m (is this road in the field at all, how wide)
                    std::size_t nSp = 0;
                    double bd = 40.0, by = 0, bhw = 0; int bl = -1;
                    for (const engine::RoadDeckField& f : decks_) {
                        nSp += f.spines.size();
                        for (const engine::UnionSpine& sp : f.spines)
                            for (std::size_t i = 0; i + 1 < sp.points.size(); ++i) {
                                const engine::Vec2 a = sp.points[i], ab = sp.points[i + 1] - a;
                                const double L2 = ab.lengthSquared();
                                double t = L2 < 1e-12 ? 0.0 : dot(engine::Vec2(qx, qz) - a, ab) / L2;
                                t = std::clamp(t, 0.0, 1.0);
                                const double d = (a + ab * t - engine::Vec2(qx, qz)).length();
                                if (d < bd && sp.yAbs.size() == sp.points.size()) {
                                    bd = d; bl = sp.layer;
                                    by = sp.yAbs[i] + (sp.yAbs[i + 1] - sp.yAbs[i]) * t;
                                    bhw = sp.hw.size() == sp.points.size() ? sp.hw[i] : sp.halfWidth;
                                }
                            }
                    }
                    std::snprintf(buf, sizeof buf, " | decks=%zu spines=%zu nearestSpine d=%.2f y=%.2f hw=%.2f layer=%d",
                                  decks_.size(), nSp, bl >= 0 ? bd : -1.0, by, bhw, bl);
                    out += buf;
                }
                groundResult_ = out;
            } else {
                groundResult_ = "err parse: " + q;
            }
        }
    }
}

#ifdef RT_ENABLE_IMGUI
namespace {
// Overlay colour per place type (ADR-0066 labels): home green, shop amber, office
// blue, park teal, civic violet — the same hue keys the marker, connector, dot,
// and text so a place reads as one unit.
ImU32 placeColor(PlaceType t) {
    switch (t) {
        case PlaceType::Home:   return IM_COL32( 90, 200, 110, 255);
        case PlaceType::Shop:   return IM_COL32(240, 170,  60, 255);
        case PlaceType::Office: return IM_COL32( 90, 160, 240, 255);
        case PlaceType::Park:   return IM_COL32( 60, 210, 190, 255);
        case PlaceType::Civic:  return IM_COL32(190, 130, 240, 255);
        case PlaceType::Cafe:        return IM_COL32(200, 140,  90, 255);
        case PlaceType::Restaurant:  return IM_COL32(230,  90,  80, 255);
        case PlaceType::Bar:         return IM_COL32(170,  80, 200, 255);
        case PlaceType::Club:        return IM_COL32(240,  60, 200, 255);
        case PlaceType::Supermarket: return IM_COL32(250, 220,  90, 255);
        default:                return IM_COL32(220, 220, 220, 255);
    }
}
// Short label for an Agent::State (the reactive FSM value the ring colours use).
const char* agentStateName(Agent::State s) {
    switch (s) {
        case Agent::State::Resting:   return "Resting";
        case Agent::State::Walking:   return "Walking";
        case Agent::State::Avoiding:  return "Avoiding";
        case Agent::State::Waiting:   return "Waiting";
        case Agent::State::Cruising:  return "Cruising";
        case Agent::State::Following: return "Following";
        case Agent::State::Yielding:  return "Yielding";
        case Agent::State::Turning:   return "Turning";
        default:                      return "?";
    }
}
}  // namespace
#endif

void CityRenderSystem::render(engine::FrameContext& ctx) {
    measureJitter(ctx);   // (here: after every system's update has placed the camera and the rider)
#ifdef RT_ENABLE_IMGUI
    // No ImGui context (a backend without the debug UI): stay inert — same guard
    // the engine's DebugOverlaySystem uses.
    if (ImGui::GetCurrentContext() == nullptr) return;
    // Only draw the panel when the backtick debug overlay is UP — the shared
    // FrameContext flag every always-registered debug panel gates on, so plain
    // play looks like the shipped game. Without this the city forced the "Debug"
    // window open every frame (device: "the debug panel is always on screen").
    if (!ctx.debugOverlayActive) return;
    // Only when a living city is actually loaded: an engine app that happens to
    // register this system (or a level with no roads) shows no city section.
    if (!built_ || sim_.agents().empty()) return;

    // Append into the SHARED Debug window by matching its title (ImGui merges
    // same-titled Begin() calls in a frame). We do not create a second panel.
    ImGui::Begin(kDebugWindowTitle);
    if (ImGui::CollapsingHeader("Living City")) {
        const auto& agents = sim_.agents();
        int inCars = 0, onFoot = 0;
        for (const Agent& a : agents)
            (a.inCar >= 0 ? inCars : onFoot)++;
        ImGui::Text("Time %05.2f h   Agents %d  (%d in cars, %d on foot)",
                    sim_.timeOfDay(), static_cast<int>(agents.size()), inCars, onFoot);

        // Master toggle (mirrors the J key) + per-layer refinements.
        ImGui::Checkbox("Debug widgets (J)", &debugWidgets_);
        ImGui::BeginDisabled(!debugWidgets_);
        ImGui::Indent();
        ImGui::Checkbox("Agent rings + intent", &showAgentWidgets_);
        ImGui::Checkbox("Vision cones", &showVisionCones_);
        ImGui::Checkbox("Nav graph", &showWalkPoints_);
        ImGui::Checkbox("City plan: blocks + lots (L)", &showPlan_);
        ImGui::Checkbox("Building colliders (prisms)", &showColliders_);
        ImGui::Unindent();
        ImGui::EndDisabled();

        // Render LAYERS (device: "layers for roads, buildings, simulation ...
        // turn them on or off ... so we can visually debug the terrain
        // underneath"). Each unchecked box hides that whole class of world
        // geometry via the renderer's hidden-layer mask; the terrain, sky and
        // props (layer 0) always draw, so unchecking all three bares the ground.
        ImGui::Separator();
        ImGui::TextUnformatted("Render layers");
        auto layerToggle = [&](const char* label, uint32_t bit) {
            bool shown = !(ctx.renderer.hiddenLayers & bit);
            if (ImGui::Checkbox(label, &shown)) {
                if (shown) ctx.renderer.hiddenLayers &= ~bit;
                else       ctx.renderer.hiddenLayers |= bit;
            }
        };
        ImGui::Indent();
        layerToggle("Roads", engine::LayerRoads);
        layerToggle("Buildings", engine::LayerBuildings);
        layerToggle("Simulation (cars, peds, signals)", engine::LayerSim);
        ImGui::Unindent();

        // Rebuild the road graph (device ask): reseed the road recipe and reload
        // the level, so roads, terrain grading, and buildings all regrow from the
        // fresh graph. The host (ArenaState) does the reseed+reload on the poll.
        if (ImGui::Button("Rebuild road graph (new seed)"))
            rebuildRoadsRequested_ = true;

        // Places (ADR-0066): the level-authored destinations + their type counts.
        ImGui::Separator();
        ImGui::Checkbox("Places (labels + markers)", &showPlaces_);
        if (places_.empty()) {
            ImGui::TextDisabled("  (no authored places in this level)");
        } else {
            for (int t = 0; t < static_cast<int>(PlaceType::Count); ++t) {
                const int n = places_.countOfType(static_cast<PlaceType>(t));
                if (n) ImGui::Text("  %-7s %d", placeTypeName(static_cast<PlaceType>(t)), n);
            }
        }

        // Selected-agent inspector: identity (UID) + schedule + live state.
        ImGui::Separator();
        const int count = static_cast<int>(agents.size());
        if (inspectAgent_ >= count) inspectAgent_ = count - 1;
        ImGui::SliderInt("Inspect agent", &inspectAgent_, -1, count - 1);
        if (inspectAgent_ >= 0) {
            const Agent& a = agents[inspectAgent_];
            ImGui::Text("UID %u   %s   %s", a.uid,
                        a.inCar >= 0 ? "In a car" : "On foot",
                        sim_.roles().nameOf(a.role));
            ImGui::Text("State: %s%s", agentStateName(a.state),
                        a.playerControlled ? "  (player)" : "");
            // Where it lives / works (ADR-0066 Phase 3): real place names.
            auto placeLabel = [&](PlaceId id) -> const char* {
                if (id == kNoPlace || id >= static_cast<PlaceId>(places_.size()))
                    return "—";
                const Place& pl = places_[id];
                return pl.name.empty() ? placeTypeName(pl.type) : pl.name.c_str();
            };
            ImGui::Text("Lives: %s", placeLabel(a.homePlace));
            ImGui::Text("Works: %s", placeLabel(a.workPlace));
            // WHO THEY ARE (people.lua): age and life stage; their household, and how each housemate is theirs
            const PeopleCatalog& folk = sim_.people();
            const RelationshipTable& rel = sim_.relationships();
            const char* stageName = a.stage >= 0 && a.stage < static_cast<int>(folk.stages.size())
                                        ? folk.stages[static_cast<std::size_t>(a.stage)].name.c_str() : "—";
            ImGui::Text("Age %d   %s", a.age, stageName);
            const HouseholdPlan& plan = sim_.households();
            if (a.household >= 0 && a.household < static_cast<int>(plan.households.size())) {
                const Household& hh = plan.households[static_cast<std::size_t>(a.household)];
                const char* typeName = hh.type < folk.households.size() ? folk.households[hh.type].name.c_str() : "hall bed";
                ImGui::Text("Household: %s of %u", typeName, hh.count);
                for (const Agent& o : sim_.agents()) {   // (a scan, only while the inspector is open)
                    if (o.household != a.household || o.uid == a.uid) continue;
                    const int t = rel.tieOf(o.uid, a.uid);   // what they are to this agent
                    ImGui::BulletText("%s: UID %u, %d", t >= 0 && t < static_cast<int>(folk.ties.size())
                                                            ? folk.ties[static_cast<std::size_t>(t)].name.c_str() : "housemate",
                                      o.uid, o.age);
                }
            } else {
                ImGui::Text("Household: none (a lodger)");
            }
            // Surface-level social graph: who else this agent knows.
            const auto& knows = rel.relationsOf(a.uid);
            ImGui::Text("Knows %d", static_cast<int>(knows.size()));
            int shown = 0;
            for (std::size_t k = 0; k < knows.size() && shown < 6; ++k) {
                if (knows[k].second == Relationship::Household) continue;
                ImGui::BulletText("UID %u (%s)", knows[k].first, relationshipName(knows[k].second));
                ++shown;
            }
            ImGui::Text("Depart work %.1f h   home %.1f h", a.departWork, a.departHome);
            ImGui::Text("Pos (%.1f, %.1f)   Speed %.1f m/s", a.pos.x, a.pos.y, a.speed);
        }
    }
    ImGui::End();

    // The place overlay (approach A): project each place to the screen and draw a
    // site ring, an entrance dot, a connector, and a type/name label on the
    // foreground draw list (independent of any window, so it reads over the 3D
    // scene). Perspective view only; an orthographic debug camera would need its
    // own projection, which the gameplay camera never uses.
    if (showPlaces_ && !places_.empty()) {
        const engine::CameraState& cam = ctx.view.camera;
        const Mat4 view = Mat4::lookAt(cam.position, cam.target, cam.up);
        const Mat4 proj = Mat4::perspective(cam.fovDegrees * 3.14159265358979 / 180.0,
                                            cam.aspectRatio, cam.nearPlane, cam.farPlane);
        const Mat4 vp = proj * view;
        const ImGuiIO& io = ImGui::GetIO();
        const Real w = io.DisplaySize.x, h = io.DisplaySize.y;
        ImDrawList* dl = ImGui::GetForegroundDrawList();
        // A generated city has hundreds of places; only annotate the ones near the
        // camera so the overlay stays legible (and cheap). Text drops out sooner
        // than the marker so distant places read as dots, nearby ones as labels.
        const Real kMarkerRange = 120.0, kLabelRange = 55.0;
        for (const Place& p : places_.places()) {
            const Real dx = p.site.x - cam.position.x, dz = p.site.y - cam.position.z;
            const Real dist2 = dx * dx + dz * dz;
            if (dist2 > kMarkerRange * kMarkerRange) continue;
            const bool label = dist2 <= kLabelRange * kLabelRange;
            const Vec3 siteW(p.site.x, groundAt(p.site.x, p.site.y) + 0.1, p.site.y);
            const Vec3 entW(p.entrance.x, groundAt(p.entrance.x, p.entrance.y) + 0.1,
                            p.entrance.y);
            Vec2 sp, ep;
            const bool sv = worldToScreen(vp, siteW, w, h, sp);
            const bool ev = worldToScreen(vp, entW, w, h, ep);
            const ImU32 col = placeColor(p.type);
            if (sv && ev)
                dl->AddLine(ImVec2(sp.x, sp.y), ImVec2(ep.x, ep.y), col, 1.5f);
            if (ev) dl->AddCircleFilled(ImVec2(ep.x, ep.y), 4.0f, col);   // entrance
            if (sv) {
                dl->AddCircle(ImVec2(sp.x, sp.y), 6.0f, col, 0, 2.0f);    // site
                if (label) {
                    const char* nm = p.name.empty() ? placeTypeName(p.type)
                                                    : p.name.c_str();
                    dl->AddText(ImVec2(sp.x + 8, sp.y - 6), col, nm);
                }
            }
        }
    }
#else
    (void)ctx;
#endif
}

void CityRenderSystem::adoptWorldClock(engine::FrameContext& ctx) {
    const auto& lit = ctx.view.lighting;
    if (lit.clockHours < 0.0f) return;                       // no cycle staged
    // A jump's re-seed is drawn by this frame's last fixed step (the bake
    // cadence below); nothing to force here.
    setWorldClock(lit.clockHours, lit.clockHoursPerSecond);
}

bool CityRenderSystem::setWorldClock(Real hour, Real hoursPerSecond) {
    if (hour < 0.0) return false;
    worldClockRate_ = hoursPerSecond;
    if (!built_) {                     // build() opens the day at this hour
        worldClockHour_ = hour;
        return false;
    }
    params_.hoursPerSecond = hoursPerSecond;
    // Equal rates never drift (sky and sim advance per fixed step), so a gap
    // beyond a few in-world minutes — or half a second of clock, at silly
    // rates — IS a sky jump.
    Real gap = std::fabs(hour - sim_.clockHours());
    if (gap > 12.0) gap = 24.0 - gap;
    const Real tolerance = std::max(Real(0.05), hoursPerSecond * Real(0.5));
    if (gap <= tolerance) return false;
    LOG_INFO << "[citysim] clock jump: sky " << hour << " h, sim "
             << sim_.clockHours() << " h — re-seeding the population at "
             << hour << " h";
    sim_.setHoursPerSecond(hoursPerSecond);
    sim_.setClock(hour);   // (each person's day reads the new hour at its next event, ADR-0499)
    return true;
}

// WHO IS UNDER COVER (ADR-0616): the rain map's answers for the people asked a frame or two ago, handed to the sim as
// its cover input for the next tick (serially, here, between ticks: like the weather) -- each kept only if it is for
// the same person, still within kCoverStale of where they were asked; then the next questions, the street's people
// nearest the camera first (the cap is the renderer's). While it is dry nothing is asked. The input depends on where
// the camera is, as the near tier does; headless (no answers) nobody is under cover but by the sim's own rules.
void CityRenderSystem::exchangeCover(engine::FrameContext& ctx) {
    constexpr Real kCoverStale = 1.5;   // m: an answer for someone since moved further than this is dropped
    constexpr uint32_t kPlayerCover = 0xFFFFFFFFu;   // (the player's question: not an agent's index)
    const std::vector<engine::Renderer::RainAnswer> back = ctx.renderer.rainCoverAnswers();
    const std::vector<Agent>& agents = sim_.agents();
    // the player (ADR-0616): their Wetness's cover, from the answer at their head (still within kCoverStale of it)
    engine::Entity player;
    Vec3 playerAt;
    ctx.world.each<engine::Transform, engine::CharacterController, engine::ControlledBy>(
        [&](engine::Entity e, engine::Transform& t, engine::CharacterController&, engine::ControlledBy&) {
            if (!player.valid()) { player = e; playerAt = t.position; }
        });
    engine::Wetness* playerWet = player.valid() ? ctx.world.get<engine::Wetness>(player) : nullptr;
    if (!back.empty()) {
        std::vector<AgentId> covered;
        for (const engine::Renderer::RainAnswer& a : back) {
            if (a.id == kPlayerCover) {
                if (playerWet && (Vec2(playerAt.x, playerAt.z) - Vec2(a.x, a.z)).length() <= kCoverStale) playerWet->covered = a.open < 0.5f;
                continue;
            }
            if (a.open >= 0.5f || a.id >= agents.size()) continue;
            const Agent& g = agents[a.id];
            if ((g.pos - Vec2(a.x, a.z)).length() > kCoverStale) continue;
            covered.push_back(g.uid);
        }
        // (every half minute of the city's while it rains: how many came back, how many covered, how many people wet)
        static double lastLog = -1e9;
        if (sim_.seconds() - lastLog > 30.0) {
            lastLog = sim_.seconds();
            int wet = 0, soaked = 0;
            for (const Agent& g : agents) { wet += g.wet > 0.0f; soaked += g.wet > 0.5f; }
            LOG_INFO << "[wet] cover: " << covered.size() << " of " << back.size() << " asked are under cover; people wet "
                     << wet << ", over half soaked " << soaked;
        }
        sim_.setCovered(std::move(covered));
    }
    if (!(ctx.renderer.rainAtCamera > 0.0f || ctx.renderer.wetAtCamera > 0.0f)) {
        if (back.empty()) {   // (dry: nothing asked, nobody held covered)
            sim_.setCovered({});
            if (playerWet) playerWet->covered = false;
        }
        return;
    }
    const Vec2 cam(ctx.view.camera.position.x, ctx.view.camera.position.z);
    constexpr Real kReach = 150.0;   // m: within the rain map's square (160 m each way)
    std::vector<std::pair<Real, int>> near;
    for (int i : sim_.streetAgents()) {
        if (i < 0 || i >= static_cast<int>(agents.size())) continue;
        const Real d2 = (agents[static_cast<std::size_t>(i)].pos - cam).lengthSquared();
        if (d2 < kReach * kReach) near.emplace_back(d2, i);
    }
    std::vector<engine::Renderer::RainQuery> ask;
    // (the player first, always asked -- just ABOVE their head: their own body is drawn into the rain map, as the city's
    //  moving people are not, so a point inside it read as covered by itself)
    if (player.valid())
        ask.push_back(engine::Renderer::RainQuery{static_cast<float>(playerAt.x), static_cast<float>(playerAt.y + 1.3),
                                                  static_cast<float>(playerAt.z), kPlayerCover});
    const std::size_t n = std::min<std::size_t>(near.size(), engine::Renderer::kRainQueriesMax - ask.size());
    std::partial_sort(near.begin(), near.begin() + static_cast<std::ptrdiff_t>(n), near.end());
    ask.reserve(ask.size() + n);
    for (std::size_t k = 0; k < n; ++k) {
        const Agent& g = agents[static_cast<std::size_t>(near[k].second)];
        ask.push_back(engine::Renderer::RainQuery{static_cast<float>(g.pos.x), static_cast<float>(groundAt(g.pos.x, g.pos.y) + 1.6),
                                                  static_cast<float>(g.pos.y), static_cast<uint32_t>(near[k].second)});
    }
    ctx.renderer.queryRainCover(ask);
}

void CityRenderSystem::fixedUpdate(engine::FrameContext& ctx) {
    adoptWorldClock(ctx);   // see worldClockHour_: the sky's clock is the city's
    if (!built_) {
        build(ctx.world, &ctx.assets);   // lazy: retry until the level's roads exist
        return;
    }
    exchangeCover(ctx);   // who is under cover, for this step's tick (ADR-0616)
    // Feed the live player to the sim so AI cars brake for (and hold short of) it,
    // whether the player is on foot or driving. The player is the entity with a
    // CharacterController under host control (PlayerSystem).
    std::vector<Vec2> obstacles;
    ctx.world.each<engine::Transform, engine::CharacterController, engine::ControlledBy>(
        [&](engine::Entity, engine::Transform& t, engine::CharacterController&, engine::ControlledBy&) {
            obstacles.push_back(Vec2(t.position.x, t.position.z));
        });
    // Every REAL physics Vehicle too (the player's car, commandeered/promoted
    // cars — driven OR abandoned): a promoted car has no planner ghost, so
    // without this ambient traffic plans straight through a car parked across
    // the lane and the kinematic proxies bulldoze the dynamic body.
    std::vector<Real> halves(obstacles.size(), Real(0));   // the player on foot: a person
    ctx.world.each<engine::Transform, engine::Vehicle>(
        [&](engine::Entity, engine::Transform& t, engine::Vehicle& v) {
            obstacles.push_back(Vec2(t.position.x, t.position.z));
            halves.push_back(std::max(Real(1.5), v.config.chassisHalfExtent.z));   // a CAR: held short by its length
        });
    // THE SAME, AS THINGS ON THE ROAD for the new driving's drivers (ADR-0451): the player on foot, and every physics
    // car (the player's, one left standing: the driving drives none, ADR-0716)
    {
        std::vector<driving::RoadThing> things;
        ctx.world.each<engine::Transform, engine::CharacterController, engine::ControlledBy>(
            [&](engine::Entity, engine::Transform& t, engine::CharacterController&, engine::ControlledBy&) {
                driving::RoadThing th;
                th.id = kPlayerThing;
                th.at = Vec2(t.position.x, t.position.z);
                th.halfAcross = CitySim::kWalkerHalfAcross;
                th.person = true;
                things.push_back(th);
            });
        uint32_t next = kPlayerThing + 1;
        ctx.world.each<engine::Transform, engine::Vehicle>([&](engine::Entity, engine::Transform& t, engine::Vehicle& v) {
            driving::RoadThing th;
            th.id = next++;
            th.at = Vec2(t.position.x, t.position.z);
            th.halfAcross = v.config.chassisHalfExtent.x;
            things.push_back(th);
        });
        sim_.setExternalThings(std::move(things));
    }
    sim_.setExternalObstacles(std::move(obstacles), std::move(halves));

    // The pose bake exists for the RENDERER. When the clock runs several fixed
    // steps in one frame (catching up), only the last bake is ever drawn — the
    // rest are pure waste, and at piedmont scale that was ~4.5 bakes a frame.
    // ...and the step BEFORE it: the renderer draws a moving instance between its last bake and this one by the
    // frame's interpolation (InstanceGroup::ids), which is a fixed step apart only if the step before was baked too.
    // On a catch-up frame that is one bake more; on most frames (one step) nothing changes. The car entities' bodies
    // (CityCarPose: their boxes, the switch into physics) and the walkers' boxes (walkerBoxPoses) are set every step
    // regardless (ADR-0454); only the old sim's cars still have their boxes from the bake (named for later there).
    bakeThisStep_ = ctx.fixedStepIndex + 2 >= ctx.fixedStepCount;

    // ADAPTIVE DIP. When the clock is behind it runs MORE fixed steps to catch
    // up — and if the sim is what made us late, that deepens the hole (the
    // spiral that pinned piedmont at the 8-step cap). Traffic is the one
    // subsystem where catching up COARSELY is legitimate, so a sustained high
    // step count slows the sim's own rate instead. Quantised and hysteretic
    // (a streak, not a single frame) so the tick pattern doesn't flutter with
    // frame-time noise, and only on the frame's first step.
    if (params_.adaptiveRate && ctx.fixedStepIndex == 0) {
        const int steps = ctx.fixedStepCount;
        if (steps >= 5) loadStreak_ = std::min(loadStreak_ + 1, 30);
        else if (steps <= 2) loadStreak_ = std::max(loadStreak_ - 1, -30);
        if (loadStreak_ >= 8 && loadMul_ < 4) { loadMul_ *= 2; loadStreak_ = 0; }
        else if (loadStreak_ <= -8 && loadMul_ > 1) { loadMul_ /= 2; loadStreak_ = 0; }
    }

    step(ctx.world, ctx.clock.fixedStep());
    bakeThisStep_ = true;   // a direct step() call (tests) always bakes
}

bool CityRenderSystem::carEntitySeatsOf(World& world, Entity car, Mat4* pose, std::vector<Vec3>* seats) const {
    const CityCarBody* body = world.get<CityCarBody>(car);
    const CityCarPose* at = world.get<CityCarPose>(car);
    std::vector<Vec3> found;
    if (!body || !at || !seatsOfVariant(parkedVariant(body->slot, body->type), found)) return false;
    if (pose) *pose = at->body;
    if (seats) *seats = found;
    return true;
}

bool CityRenderSystem::seatsOfVariant(int slot, std::vector<Vec3>& seats) const {
    if (slot < 0 || carDriverSeat_.empty()) return false;
    const std::size_t v = static_cast<std::size_t>(slot % static_cast<int>(carDriverSeat_.size()));
    if (!carHasDriver_[v]) return false;
    const Vec3 d = carDriverSeat_[v];
    seats.clear();
    seats.push_back(d);
    seats.push_back(Vec3(-d.x, d.y, d.z));
    // the back bench, where the model has one (its recipe's rear_hip), a seat each side of its middle
    if (v < carHasRear_.size() && carHasRear_[v]) {
        const Vec3 r = carRearHip_[v];
        seats.push_back(Vec3(d.x, r.y, r.z));
        seats.push_back(Vec3(-d.x, r.y, r.z));
    }
    return true;
}

bool CityRenderSystem::wheelGaps(World& world, Entity car, std::vector<Real>& gaps, Mat4* pose,
                                 std::vector<Vec3>* bottoms) const {
    gaps.clear();
    if (bottoms) bottoms->clear();
    const CityCarBody* body = world.get<CityCarBody>(car);
    const CityCarOnLane* lane = world.get<CityCarOnLane>(car);
    const engine::Transform* t = world.get<engine::Transform>(car);
    const engine::PrevTransform* prev = world.get<engine::PrevTransform>(car);
    if (!body || !lane || !t || !prev) return false;
    const int slot = parkedVariant(body->slot, body->type);
    if (slot < 0 || slot >= static_cast<int>(carWheels_.size())) return false;
    // The four-wheel fit itself (carEntityPose without the tilt filter's memory: a pure read of the fit, not the
    // filtered pose the car's CityCarPose holds), and the surface it stands it on: the deck nearest its lane height.
    Real ref = 0;
    const Mat4 m = sim_.poses().carEntityPose(sim_, lane, *t, prev->value, slot, carGroupHalfExtents(), nullptr, bakeDt_, &ref,
                                                      world.has<CityCarOnDeck>(car));
    if (pose) *pose = m;
    for (const CarWheel& w : carWheels_[static_cast<std::size_t>(slot)]) {
        const Vec3 c = m.transformPoint(Vec3(w.pos.x, w.pos.y - w.radius, w.pos.z));
        const Real road = deckSurfaceNear(c.x, c.z, ref);
        gaps.push_back(c.y - road);
        if (bottoms) bottoms->push_back(c);
    }
    return !gaps.empty();
}

}  // namespace citysim
