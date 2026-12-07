#include "probe_system.h"
#include "../procgen/city/roads/road_model.h"   // the streets the sites stand along
#include "../components.h"
#include "../lights/light_kinds.h"   // lightBook().probes
#include "../procgen/height_pyramid.h"
#include "../procgen/noise.h"
#include "../procgen/terrain.h"
#include "../world.h"
#include "building_interior_system.h"   // storeyOf (the storey the interiors stream)
#include "../lights/room_grids.h"   // the room probes
#include "../model_rooms.h"   // ...and a model's own rooms
#include "../procgen/city/building_records.h"
#include "../../log.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <memory>

namespace engine {

namespace {
bool probesOff() {
    const char* v = std::getenv("RT_PROBES");
    return v && std::strcmp(v, "0") == 0;
}
}  // namespace

// The sites along the level's streets (LevelRoadModel::cities: the road model's streets), again whenever they change (a
// level, a re-plan).
void ProbeSystem::placeSites(FrameContext& ctx) {
    std::size_t roads = 0;
    ctx.world.each<LevelRoadModel>([&](Entity, LevelRoadModel& m) {
        for (const std::shared_ptr<RoadModel>& c : m.cities)
            if (c) roads += c->streets.size() + c->linePoints.size() + 1;
    });
    if (roads == roadsSeen_) return;
    roadsSeen_ = roads;
    const auto t0 = std::chrono::steady_clock::now();
    const TerrainLodConfig* cfg = nullptr;
    ctx.world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) { if (!cfg) cfg = &c; });
    std::unique_ptr<Noise> noise = cfg && !cfg->baked ? std::make_unique<Noise>(cfg->seed) : nullptr;
    const ProbeGroundFn ground = [&](double x, double z) {
        if (!cfg) return 0.0;
        return cfg->baked ? cfg->baked->height(x, z) : terrainHeight(cfg->params, *noise, x, z);
    };
    sites_.clear();
    const ProbeRules& rules = lightBook().probes;
    ctx.world.each<LevelRoadModel>([&](Entity, LevelRoadModel& m) {
        for (const std::shared_ptr<RoadModel>& c : m.cities)
            if (c) placeProbeSites(*c, ground, rules, sites_);
    });
    streetCount_ = sites_.size();
    storeyKey_ = 0;
    storeyRecord_ = nullptr;
    std::fill(resident_.begin(), resident_.end(), -1);
    pending_.clear();
    lastEye_ = Vec3(1e30, 0, 0);
    LOG_INFO << "[probes] " << sites_.size() << " sites along the streets ("
             << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() << " ms)";
}

// THE STOREY THE CAMERA STANDS ON (ADR-0380; Glenn: "probes just need to exist for that floor when you're on it"): its
// sites after the street's, again whenever the building or the storey changes; the slots that held the last storey's
// give them up (the street's keep theirs). Nothing is kept once you leave: a floor is captured as you arrive.
void ProbeSystem::placeStorey(FrameContext& ctx) {
    const Vec3 eye = ctx.view.camera.position;
    const CityBuildings* cb = nullptr;
    ctx.world.each<CityBuildings>([&](Entity, CityBuildings& b) { if (!cb) cb = &b; });
    const BuildingRecord* r = cb ? cb->recordAt(Vec2(eye.x, eye.z), eye.y) : nullptr;
    uint64_t key = 0;
    double floorY = 0, ceilY = 0;
    if (r && r->plan.size() >= 3) {
        if (r != storeyRecord_) {
            storeyPlans_ = storeyPlans(r->plan, r->params);
            storeyRecord_ = r;
        }
        const int f = BuildingInteriorSystem::storeyOf(*r, eye.y);
        if (f >= 0 && f < static_cast<int>(storeyPlans_.size())) {
            const StoreyPlan& sp = storeyPlans_[static_cast<std::size_t>(f)];
            floorY = r->baseY + sp.y0;
            ceilY = floorY + sp.h;
            key = (static_cast<uint64_t>(reinterpret_cast<uintptr_t>(r)) << 8) ^ static_cast<uint64_t>(f + 1);
        }
    } else {
        storeyRecord_ = nullptr;
    }
    if (key == storeyKey_) return;
    storeyKey_ = key;
    sites_.resize(streetCount_);
    for (int& s : resident_)
        if (s >= static_cast<int>(streetCount_)) s = -1;   // (their queued faces are dropped as stale)
    if (key != 0) {
        const OBB2 ob = orientedBoundingBox(r->plan);
        const ProbeRules& rules = lightBook().probes;
        placeStoreyProbeSites(ob.center, ob.axis, ob.half, floorY, ceilY, rules.indoorSpacing, rules.indoorHeight, sites_);
    }
    lastEye_ = Vec3(1e30, 0, 0);   // (the slots are picked again this frame)
}

// THE ROOMS THE CAMERA IS IN (ADR-0649, ADR-0652): the grids of one source of rooms, again whenever it changes, from
// either source -- a building's (the floor planner's rooms of the camera's storey and the storeys above and below) or a
// model's own (model_rooms.h: every room of the copy the camera stands in). Both go into the one table the GPU's lookup
// reads (giRoomGridAt), by the same rules.
void ProbeSystem::placeRoomProbes(FrameContext& ctx) {
    const Vec3 eye = ctx.view.camera.position;
    const CityBuildings* cb = nullptr;
    ctx.world.each<CityBuildings>([&](Entity, CityBuildings& b) { if (!cb) cb = &b; });
    const BuildingRecord* r = cb ? cb->recordAt(Vec2(eye.x, eye.z), eye.y) : nullptr;
    uint64_t key = 0;
    int f = -1;
    if (r && r->enterable && r->plan.size() >= 3) {
        f = BuildingInteriorSystem::storeyOf(*r, eye.y);
        if (f >= 0) key = (static_cast<uint64_t>(reinterpret_cast<uintptr_t>(r)) << 8) ^ static_cast<uint64_t>(f + 1);
    }
    Entity modelCopy;
    if (key == 0) {
        int room = -1;
        // (the copy, not the room: its rooms come together, so walking between two of them gathers nothing again)
        if (modelRoomAt(ctx.world, eye, modelCopy, room)) key = (uint64_t(1) << 63) ^ (static_cast<uint64_t>(modelCopy.generation) << 32) ^ (static_cast<uint64_t>(modelCopy.index) << 1);
    }
    const auto now = std::chrono::steady_clock::now();
    if (key != 0) {
        roomLeaving_ = false;
        if (key == roomKey_) return;
        roomKey_ = key;
        const RoomGridRules& rules = lightBook().roomProbes;
        std::vector<RoomGrid> grids;
        if (r != nullptr && f >= 0) {
            grids = roomGrids(r->plan, r->params, r->baseY, f - 1, f + 2, rules);
        } else {
            const std::vector<ModelRoomBox> boxes = modelRoomsOf(ctx.world, modelCopy);
            for (std::size_t i = 0; i < boxes.size(); ++i) {
                const ModelRoomBox& b = boxes[i];
                grids.push_back(boxRoomGrid(b.centre, b.u, b.halfU, b.halfV, b.floorY, b.ceilY, static_cast<int>(i), rules));
            }
        }
        std::vector<Vec3> positions;
        std::vector<uint8_t> placed;
        std::vector<Renderer::RoomProbeGrid> table;
        std::size_t probes = 0;
        for (const RoomGrid& g : grids) {
            Renderer::RoomProbeGrid t;
            t.centre[0] = static_cast<float>(g.centre.x);
            t.centre[1] = static_cast<float>(g.centre.y);
            t.u[0] = static_cast<float>(g.u.x);
            t.u[1] = static_cast<float>(g.u.y);
            t.halfU = static_cast<float>(g.halfU);
            t.halfV = static_cast<float>(g.halfV);
            t.floorY = static_cast<float>(g.floorY);
            t.ceilY = static_cast<float>(g.ceilY);
            t.inset = static_cast<float>(rules.inset);
            t.ramp = static_cast<float>(rules.ramp);
            for (int a = 0; a < 3; ++a) t.count[a] = g.count[a];
            t.first = static_cast<int>(positions.size());
            table.push_back(t);
            positions.insert(positions.end(), g.grid.begin(), g.grid.end());
            placed.insert(placed.end(), g.placed.begin(), g.placed.end());
            probes += g.probes.size();
        }
        ctx.renderer.setRoomProbes(positions, placed, table, key);
        if (r != nullptr && f >= 0)
            LOG_INFO << "[gi] room probes: " << probes << " (of " << positions.size() << " grid points) in " << grids.size()
                     << " rooms and open spaces, storeys " << std::max(0, f - 1) << ".." << (f + 1);
        else
            LOG_INFO << "[gi] room probes: " << probes << " in " << grids.size() << " rooms of a model ("
                     << (ctx.world.get<ModelInstance>(modelCopy) ? ctx.world.get<ModelInstance>(modelCopy)->prefab : std::string("?")) << ")";
        return;
    }
    if (roomKey_ == 0) return;
    if (!roomLeaving_) {
        roomLeaving_ = true;
        roomLeftAt_ = now;
    } else if (now - roomLeftAt_ > std::chrono::seconds(10)) {   // (out for 10 s: walking straight back in refills nothing)
        ctx.renderer.setRoomProbes({}, {}, {}, 0);
        roomKey_ = 0;
        roomLeaving_ = false;
    }
}

void ProbeSystem::render(FrameContext& ctx) {
    placeRoomProbes(ctx);   // (the light probes' rooms: before the reflection probes' gates, which they do not share)
    ProbeBoard& board = ctx.view.probes;
    board.captures.clear();
    static const bool off = probesOff();
    // (only the physical sky's branch of the scene pass reads a probe: without it, none is captured or relit)
    if (off || !ctx.renderer.supportsProbeCapture() || !ctx.view.lighting.physicalSky.enabled) return;
    placeSites(ctx);
    placeStorey(ctx);
    const Vec3 eye = ctx.view.camera.position;
    // who holds the slots: again once the camera has moved a few metres
    const double mx = eye.x - lastEye_.x, mz = eye.z - lastEye_.z;
    if (mx * mx + mz * mz > 16.0 || board.slots.size() != resident_.size()) {
        lastEye_ = eye;
        const std::vector<int> before = resident_;
        if (pickResidentProbes(sites_, eye, lightBook().probes.hysteresis, resident_) || board.slots.size() != resident_.size()) {
            board.slots.assign(resident_.size(), ReflectionProbe());
            // the new arrivals, nearest first, six faces each
            std::vector<std::pair<double, int>> joined;
            for (std::size_t i = 0; i < resident_.size(); ++i) {
                const int s = resident_[i];
                if (s < 0) {
                    // empty: a box inside out holds nothing
                    board.slots[i] = ReflectionProbe(Vec3(0, -1e6, 0), 0.0f, Vec3(1, 1, 1), Vec3(-1, -1, -1));
                    continue;
                }
                const ProbeSite& site = sites_[static_cast<std::size_t>(s)];
                board.slots[i] = ReflectionProbe(site.position, 0.0f, site.boxMin, site.boxMax);
                board.slots[i].indoor = site.indoor;
                if (s != before[i]) joined.emplace_back((site.position - eye).lengthSquared(), static_cast<int>(i));
            }
            std::sort(joined.begin(), joined.end());
            for (const std::pair<double, int>& j : joined)
                for (int f = 0; f < 6; ++f) pending_.push_back(Pending{j.second, resident_[static_cast<std::size_t>(j.second)], f});
            ++board.revision;
        }
    }
    // this frame's faces (a slot given away since it was queued is skipped)
    while (!pending_.empty() && static_cast<int>(board.captures.size()) < kFacesPerFrame) {
        const Pending p = pending_.front();
        pending_.pop_front();
        if (resident_[static_cast<std::size_t>(p.slot)] != p.site) continue;
        board.captures.push_back(ProbeBoard::Face{static_cast<uint32_t>(p.slot), p.face});
    }
}

}  // namespace engine
