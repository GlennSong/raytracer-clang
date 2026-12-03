#ifndef RAYTRACER_ENGINE_GRASS_SYSTEM_H
#define RAYTRACER_ENGINE_GRASS_SYSTEM_H

#include "../system.h"
#include "../world.h"

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <tuple>
#include <utility>
#include <vector>

namespace engine {

// Keeps the level's GrassField (components.h) planted around the camera: square tiles of
// instanced clumps, made as they come within the field's radius and dropped as they leave.
// A tile's clumps are a pure function of its coordinates and the field's seed, so a tile
// made again is the same tile -- the field never swims as the camera moves.
//
// Two LAYERS: clumps (layer 0; full density inside nearRadius, the survivors of the thinning
// beyond, shrinking away over the fade band) and, when the field has a card mesh, grass CARDS
// (layer 1; bigger tiles, from the clumps' fade band out to cardRadius) -- the far field.
//
// Tiles are BUILT ON THE JOB SYSTEM, nearest first, and committed on the render thread: a
// tile's placement (ground, slope and density for ~2,800 clumps) cost 10-30 ms, and on the
// render thread that was the hitch in a walk. A tile changing ring keeps its old clumps until
// the new ones arrive, and tiles are built a tile beyond the field's radius so they are ready
// before they are due. The first frame builds everything at once.
class GrassSystem : public System {
public:
    void update(FrameContext& ctx) override;
    void onStop(FrameContext& ctx) override;

    using Key = std::tuple<int, int, int>;   // layer, tile x, tile z
    // One tile's instances, per variant: what a job hands back.
    struct Built {
        Key key;
        int lod = 0;
        uint64_t generation = 0;
        std::vector<std::vector<Mat4>> perVariant;
        Vec3 centre{0, 0, 0};
        double buildMs = 0.0;     // the job's time (RT_GRASS_LOG)
    };

private:
    struct Tile {
        int lod = -1;                 // the committed ring: 0 near, 1 outer clumps, 2 cards (-1: nothing yet)
        int building = -1;            // the ring in flight (-1: none)
        std::vector<Entity> groups;
    };
    struct Inbox {                    // shared with the jobs, so a late one never writes freed memory
        std::mutex m;
        std::vector<Built> done;
    };
    std::map<Key, Tile> tiles_;
    std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
    uint64_t generation_ = 1;        // bumped on stop: results from before are dropped
    int inFlight_ = 0;
    bool first_ = true;
    bool commitAll_ = false;         // the first frame's commit: no budget
    double bareSeconds_ = 0.0, logClock_ = 0.0;   // RT_GRASS_LOG
    struct LogWindow { int built = 0, started = 0; double buildMs = 0.0, maxMs = 0.0, copyMs = 0.0, selfMs = 0.0, selfMax = 0.0, setupMs = 0.0, commitMs = 0.0, dropMs = 0.0, scanMs = 0.0, spanMs = 0.0; int frames = 0, spans = 0; std::vector<int> builtByLayer; };
    LogWindow window_;
    std::map<std::pair<int, int>, std::pair<float, float>> span_;   // the ground's range per coarse cell: tiles' 3D distance
    Vec3 lastCam_{0, 0, 0}, camVel_{0, 0, 0};       // the camera's velocity, for the look-ahead
    bool haveLastCam_ = false;
    // (where the drop and scan last ran, and whether they wanted nothing then: still, they are passed over, ADR-0589)
    bool scanned_ = false, scanWantedNone_ = false;
    Vec3 scannedCam_{0, 0, 0};
    std::size_t scannedFields_ = 0;
    uint64_t scannedGeneration_ = 0;
    void drop(World& world, Tile& t);
};

}  // namespace engine

#endif
