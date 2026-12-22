#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_TREE_ROOM_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_TREE_ROOM_H

// ROOM FOR A TREE BESIDE A BUILDING (ADR-0779, #442: "Street trees grow through building walls into the rooms"). A tree
// is planted by the kerb's rules and knows nothing of the wall behind the pavement. Here it is fitted to it: how far the
// grown model reaches, every way and at every height (TreeReach, measured from its mesh), against how far the walls
// stand off, every way and at every height (setbacks and low roofs included). A tree that does not fit is turned so its
// short side faces the wall, as a real one grows; then planted younger (smaller); and only then left out.

#include "building_records.h"
#include "../../mesh_builder.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace engine {

struct StoreyPlan;

struct TreeReach {
    static constexpr int kSectors = 16;
    static constexpr Real kBand = 1.0;   // metres of height a band
    std::vector<std::array<float, kSectors>> bands;
    void add(const RenderMesh& mesh);    // the tree as grown: its foot at the origin, y up
    Real widest() const;
};

// The size at which a tree reaches no further than `crown` metres from its trunk (0: as asked), its neighbours in a row a
// little different (`draw` 0..1): a big kind on a small street is planted young.
inline Real sizeForCrown(const TreeReach& reach, Real scale, Real crown, Real draw) {
    const Real w = reach.widest();
    return crown > 0 && w > 1e-6 ? std::min(scale, crown * (0.8 + 0.2 * draw) / w) : scale;
}

struct TreeFit {
    Real yaw = 0, scale = 1;
    bool fits = false;     // false: no room for it here
    bool touched = false;  // it stood in a building as it was planted
};

class TreeRoom {
public:
    explicit TreeRoom(const std::vector<BuildingRecord>& records);
    // The tree's turn and size here: as asked if that fits, else turned, else down to `minScale` of the size asked.
    TreeFit fit(const TreeReach& reach, const Vec3& foot, Real yaw, Real scale, Real minScale = 0.6);
    // How far into a building any of it reaches as it stands (0: clear)
    Real into(const TreeReach& reach, const Vec3& foot, Real yaw, Real scale);

private:
    const std::vector<BuildingRecord>& records_;
    std::unordered_map<int64_t, std::vector<uint32_t>> cells_;
    std::unordered_map<uint32_t, std::vector<StoreyPlan>> storeys_;   // worked out for the buildings a tree stands by
    // the free distance from `foot` each way (sector s turned by `yaw`) at each metre of height above it
    std::vector<std::array<Real, TreeReach::kSectors>> freeAt(const Vec3& foot, Real yaw, Real reach, int metres);
};

}  // namespace engine

#endif
