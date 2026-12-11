// A LEVEL WITH A CROWD OF RESIDENTS, LOADED AND BUILT (ADR-0446), and one number over a crowd run's end state: what
// test_city_crowd.cpp's cases share (test_brain_crowd.cpp's too, until brain_crowd went, ADR-0492).
#ifndef RAYTRACER_TESTS_CROWD_TEST_RIG_H
#define RAYTRACER_TESTS_CROWD_TEST_RIG_H

#include "../src/engine/asset_root.h"   // levelFile (ADR-0671)
#include "../src/apps/citysim/city_brain.h"
#include "../src/apps/citysim/city_render.h"
#include "../src/engine/asset_manager.h"
#include "../src/engine/components.h"
#include "../src/engine/level_loader.h"
#include "../src/engine/mesh_uploader.h"
#include "../src/engine/world.h"
#include "../src/hash.h"
#include "../src/renderer/renderer.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>

namespace crowdtest {

// The level `level` (a file under assets/levels) through the real LevelLoader and CityRenderSystem, a NullRenderer
// underneath.
struct LoadedCrowd {
    std::unique_ptr<engine::Renderer> renderer = engine::Renderer::create();
    std::unique_ptr<engine::RendererMeshUploader> uploader;
    std::unique_ptr<engine::AssetManager> assets;
    engine::World world;
    engine::RenderView view;
    citysim::CityRenderSystem city;
    bool ok = false;
    // `edit` (optional) changes the level's city sim settings after the load, before the city is built (a test of the
    // same town another way: no driving).
    explicit LoadedCrowd(const std::string& level, const std::function<void(engine::CitySimConfig&)>& edit = nullptr) {
        uploader = std::make_unique<engine::RendererMeshUploader>(*renderer);
        assets = std::make_unique<engine::AssetManager>(*uploader);
        if (!engine::LevelLoader::load(engine::levelFile(level, RT_SOURCE_DIR), world, *renderer, view,
                                       *assets, false))
            return;
        if (edit) world.each<engine::CitySimConfig>([&](engine::Entity, engine::CitySimConfig& c) { edit(c); });
        ok = city.build(world, assets.get(), nullptr);
    }
};

// One number over the run's end state: the driving's own state hash, then every resident's brain record byte for byte
// and their place to the centimetre, then every household car's place to the centimetre.
inline uint64_t crowdHash(const citysim::CityBrain& b, const citysim::CitySim& sim, engine::World& world) {
    uint64_t h = sim.drivingV2()->stateHash();
    const auto mix = [&](uint32_t v) { h = h * 1099511628211ull ^ engine::hashPair(static_cast<uint32_t>(h >> 32), v); };
    for (int who = 0; who < b.residentCount(); ++who) {
        const citysim::brain::AgentBrain& a = b.machine()->agent(static_cast<citysim::brain::AgentId>(who));
        const unsigned char* bytes = reinterpret_cast<const unsigned char*>(&a);
        for (std::size_t i = 0; i < sizeof(a); i += 4) {
            uint32_t w = 0;
            for (std::size_t k = 0; k < 4 && i + k < sizeof(a); ++k) w |= static_cast<uint32_t>(bytes[i + k]) << (8 * k);
            mix(w);
        }
        const engine::Vec2 p = sim.agents()[static_cast<std::size_t>(b.residentAgent(who))].pos;
        mix(static_cast<uint32_t>(static_cast<int32_t>(std::lround(p.x * 100))));
        mix(static_cast<uint32_t>(static_cast<int32_t>(std::lround(p.y * 100))));
    }
    for (const int car : b.cars()) {
        const engine::Transform* t = world.get<engine::Transform>(b.carEntity(car));
        if (!t) continue;
        mix(static_cast<uint32_t>(static_cast<int32_t>(std::lround(t->position.x * 100))));
        mix(static_cast<uint32_t>(static_cast<int32_t>(std::lround(t->position.z * 100))));
    }
    return h;
}

// One number over what is drawn, bit for bit: every car entity's pose (CityCarPose, or none), and every instance group's
// instances, in the world's order -- the car poses and the drawing's bake (ADR-0561).
inline uint64_t drawnHash(engine::World& world) {
    uint64_t h = 1469598103934665603ull;
    const auto mix = [&](uint64_t v) { h = (h ^ engine::hashPair(static_cast<uint32_t>(v), static_cast<uint32_t>(v >> 32))) * 1099511628211ull; };
    const auto mixMat = [&](const engine::Mat4& m) {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) {
                uint64_t bits = 0;
                std::memcpy(&bits, &m.m[r][c], sizeof(m.m[r][c]) < sizeof(bits) ? sizeof(m.m[r][c]) : sizeof(bits));
                mix(bits);
            }
    };
    world.each<citysim::CityCarBody>([&](engine::Entity e, citysim::CityCarBody& body) {
        mix(body.id);
        const citysim::CityCarPose* pose = world.get<citysim::CityCarPose>(e);
        mix(pose ? 1 : 0);
        if (pose) mixMat(pose->body);
    });
    world.each<engine::InstanceGroup>([&](engine::Entity, engine::InstanceGroup& g) {
        mix(g.transforms.size());
        for (const engine::Mat4& m : g.transforms) mixMat(m);
    });
    return h;
}

}  // namespace crowdtest

#endif
