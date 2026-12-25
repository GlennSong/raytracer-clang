#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_ROAD_LEVELS_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_ROAD_LEVELS_H

// WHICH ROADS ARE ONE SURFACE, AND WHICH PASS OVER (ADR-0794). A road's shoulders, sidewalks and barriers are plan
// polygons, and a plan cannot say that a freeway over a street is not the street: whatever joins or outlines them in one
// flat set loses both roads' edges where they cross. So the question is asked here, once, and answered from what the road
// file states before anything is measured:
//   1. the two meet at a stated junction there               -> one surface (ADR-0568);
//   2. the file states a bridge where they cross (CrossingSpec) -> one passes over the other;
//   3. it states neither (a ramp beside its freeway, two roads side by side) -> their designed heights, within the rules'
//      sameLevelDz.
#include "engine/procgen/city/roads/lanes/geom2d.h"
#include "engine/procgen/city/roads/lanes/lanes.h"   // JunctionSpan

#include <utility>
#include <vector>

namespace engine {
namespace roads::lanes {

class RoadLevels {
public:
    RoadLevels(const RoadLabGraph& g, const DeckHeight& H);

    // Edges `a` and `b` of the graph meet at a stated junction at p (within its area along each, or a kerb return's reach
    // past it). A road is one surface with itself; -1 (no road) with none.
    bool meetAtJunction(int a, int b, const Vec2& p) const;
    // The two are one surface at p: the rule above.
    bool oneSurface(int a, int b, const Vec2& p) const;

    // WHERE TWO ROADS THAT OVERLAP IN PLAN ARE ONE SURFACE: `overlap` (what their bands share) sorted, along b's line,
    // into the part where they are and whether any of it is not.
    struct Shared {
        PolySet together;        // one surface: draw it once
        bool apart = false;      // somewhere in the overlap one passes over the other
    };
    Shared sort(int a, int b, const PolySet& overlap) const;

private:
    const RoadLabGraph& g_;
    const DeckHeight& H_;
    std::vector<std::vector<std::pair<int, JunctionSpan>>> spansOn_;   // per road: (junction, its area along it)
    std::vector<std::vector<std::pair<int, Vec2>>> bridgesOn_;         // per road: (the other road, where), both ways
};

// STOREYS: every road put on the lowest storey where it passes over or under none of the roads already there, in the
// graph's order. `apart`: per road, the roads it does. A city whose roads never cross at two levels is one storey.
std::vector<int> sortIntoStoreys(const std::vector<std::vector<int>>& apart);

}  // namespace roads::lanes
}  // namespace engine

#endif
