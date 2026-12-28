#pragma once
// THE FAR CITY'S PICTURES (ADR-0801, docs/far-buildings-plan.md step 3): each building's outline (FacadeDetail::Shape)
// wearing pictures taken square on to its own walls and roofs, of the building as it is drawn just nearer
// (FacadeDetail::Flat). Three pictures share one layout: colour, finish (occlusion, roughness, metal: the engine's own
// packed order) and glow (what the lit windows give out at night). They go into the ordinary material's map slots, so
// the far building is lit by the same shader as the near one, and no renderer knows of it.
#include <array>
#include <cstdint>
#include <vector>

#include "../../../renderer/renderer.h"
#include "city_lots.h"

namespace engine {

// Glow is stored against this many times a lit window pane's light at full (lights.lua `window_pane`): over any lit room,
// and white on screen for whatever is brighter, a crown's lit band.
constexpr double kFarGlowRange = 1.5;

// The light of each of the room atlas's 16 rooms through its pane, over the ways it is seen (level_loader bakeRoomAtlas): offices, then flats.
using RoomLights = std::array<Vec3, 16>;

struct FarPictures {
    RenderMesh mesh;                          // white: its colour is in the picture
    int width = 0, height = 0;                // of each picture
    std::vector<uint8_t> colour, finish, glow;   // RGBA8; glow is to be uploaded without smaller copies (Renderer::uploadTextureSharp)
    std::size_t charts = 0;                   // walls and roofs pictured
    double used = 0;                          // the share of the pictures that holds something
    bool empty() const { return mesh.indices.empty(); }
};

// One lot of a square, and how far its walls reach down (appendLotShape's `bottomY`; NaN: to its own foot).
struct FarLot {
    const LotBuilding* lot = nullptr;
    Real bottomY = 0;
};

// The buildings of `lots` in one mesh with one set of pictures, `texel` metres a texel. Growing is done
// here, on the calling thread; the pictures are taken on the shared jobs.
std::vector<FarPictures> takeFarPictures(const std::vector<std::vector<FarLot>>& squares, double texel, const RoomLights& rooms);

}  // namespace engine
