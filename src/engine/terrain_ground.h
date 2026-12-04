#ifndef RAYTRACER_ENGINE_TERRAIN_GROUND_H
#define RAYTRACER_ENGINE_TERRAIN_GROUND_H

// THE GROUND'S HEIGHT AT A POINT, as the level's terrain stands (ADR-0627: one rule, for every system that asks -- the
// footsteps' slope, the light probes' ground under each probe column): the baked pyramid where the level has one
// (TerrainLodConfig::baked, ADR-0095), else the height field itself (procgen/terrain.h terrainHeight). Keeps the
// field's noise for the asker, made again when the level's seed changes.

#include "components.h"
#include "procgen/noise.h"
#include "procgen/terrain.h"

#include <cstdint>
#include <memory>

namespace engine {

class TerrainGround {
public:
    double at(const TerrainLodConfig& cfg, double x, double z) {
        if (cfg.baked) return cfg.baked->height(x, z);
        if (!noise_ || seed_ != cfg.seed) {
            noise_ = std::make_unique<Noise>(cfg.seed);
            seed_ = cfg.seed;
        }
        return terrainHeight(cfg.params, *noise_, x, z);
    }

private:
    std::unique_ptr<Noise> noise_;
    uint32_t seed_ = 0;
};

}  // namespace engine

#endif
