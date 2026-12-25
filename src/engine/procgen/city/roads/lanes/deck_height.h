#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_DECK_HEIGHT_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_DECK_HEIGHT_H

// Height fields over the plane, one per lane (ADR-0083). own(): the lane's parent profile
// projected onto the spine (continuous, never nearest-station). deck(): the same, except
// within blendLen of a higher-ranked lane sharing its level, where the NEAREST partner's
// blended deck takes over smoothly and exactly at the seam — recursive through the rank
// chain, so a connector, a local lane and an arterial lane agree wherever they touch.

#include "engine/procgen/city/roads/lanes/lane_expand.h"
#include "engine/procgen/city/roads/lanes/polyline_ops.h"
#include "engine/procgen/city/roads/lanes/geom2d.h"
#include <memory>
#include <vector>

namespace engine {
namespace roads::lanes {

class DeckHeight {
public:
    DeckHeight(const RoadLabGraph& g, const LaneSet& L);
    void setPartners(std::vector<std::vector<int>> partners);   // per lane, higher rank first
    // The real footprints (after closing): distances are measured to their boundaries, so a
    // point on a gore fillet or a cap is at distance 0 on both sides of the seam.
    void setFootprints(const std::vector<std::vector<Ring>>& outers, const std::vector<std::vector<Ring>>& holes);
    const std::vector<std::vector<int>>& partners() const { return partners_; }

    double own(int lane, const Vec2& p) const;
    double deck(int lane, const Vec2& p) const;
    // WHERE p IS ALONG A LANE, OR ALONG A ROAD'S LINE: exactly project() (#317), answered by the grid over that line (its
    // nearest cells, not every segment of a road kilometres long) -- the bake's most asked question, millions of times.
    Projection onLane(int lane, const Vec2& p) const;
    Projection onRoad(int edge, const Vec2& p) const;
    // A road's envelope (sidewalks, shoulders) blends like its lanes do: the union of their partners.
    double ownRoad(int edge, const Vec2& p) const;
    double deckRoad(int edge, const Vec2& p) const;
    // Distance from p to the lane's footprint: 0 inside, else the distance to its boundary.
    double distanceToLane(int lane, const Vec2& p, double radius) const;
    // The lane of one of `roads` whose footprint is nearest p (within radius), or -1.
    int nearestLane(const std::vector<int>& roads, const Vec2& p, double radius = 60.0) const;
    // ...with the roads as a per-edge flag (build it once for a loop of queries: the vector form builds one
    // per call, and the surface audit makes millions)
    int nearestLane(const std::vector<char>& wantEdge, const Vec2& p, double radius = 60.0) const;
    // A layer (sidewalk, shoulder, median) follows the PAVEMENT it borders: the nearest lane's deck. The
    // old rule — the nearest road SPINE's profile — gave a corner sidewalk beside a wide arterial the
    // height of the narrow climbing local next to it, a metre proud, kerb faces showing (Glenn's raised
    // slab in the 4-way). Falls back to the nearest spine when no lane is within reach. A lane whose
    // footprint holds the point well inside its edge is at ANOTHER level (the layers were cut at their own
    // level), so it and every lane at its height there are passed over: a deck overhead is not the pavement
    // a sidewalk under it borders.
    double layerHeight(const std::vector<int>& roads, const Vec2& p) const;
    // `band`: the layer's width per edge (pavement.h layerBands). With it, the level is the one of the nearest lane
    // whose road's band of THIS layer reaches p: a sidewalk 30 cm beside a freeway deck overhead is the street's.
    // `storey` (a flag per edge): the layer is these roads' (pavement.h Storey), so the level is always one of theirs; the
    // roads at that level still give the height, whichever storey they are on, so two storeys' layers meet flush.
    double layerHeight(const std::vector<char>& wantEdge, const std::vector<int>& roads, const Vec2& p, const std::vector<double>* band = nullptr,
                       const std::vector<char>* storey = nullptr) const;
    std::vector<char> edgeFlags(const std::vector<int>& roads) const;

private:
    const RoadLabGraph& g_;
    const LaneSet& L_;
    std::vector<std::vector<int>> partners_;
    std::vector<std::vector<int>> roadPartners_;
    std::vector<std::unique_ptr<SegmentGrid>> grids_;                   // centrelines (fallback)
    struct Boundary { std::vector<SegmentGrid> outers, holes; std::vector<Ring> outerRings, holeRings; std::vector<Box2> outerBoxes; };
    std::vector<Boundary> boundaries_;
    // THE SEAMS (#142): per road, per partner lane, the stations along the road's spine (1 m apart) where one of
    // the road's lanes touches that partner. A partner pulls by distance ALONG the road from them, so every point
    // across one cross-section takes the same pull -- the 2-D distance to the partner's footprint tilted a ramp
    // climbing beside its street (its near edge pulled down, its far edge not), a cross-fall the drawn surface's
    // edge-to-edge triangles could not hold, so cars stood on a deck 0.3 m over the road drawn under them.
    std::vector<std::unique_ptr<SegmentGrid>> edgeGrids_;
    std::vector<std::vector<std::pair<int, std::vector<double>>>> seams_;
    std::vector<double> edgeLen_;   // each road's spine length (how far a point is from its ends)
    void buildSeams();
    // The station `s` of p on the road's spine (false: no seams on that road, or p beyond the spine's reach).
    bool spineStation(int edge, const Vec2& p, double& s) const;
    // From that station: -1, no seam known (the 2-D distance stands). `fromEnd`: the distance along the spine to
    // its nearer end.
    double alongSeam(int edge, int partner, double s, double* fromEnd = nullptr) const;
    double blendTo(double z, int edge, const std::vector<int>& partners, const Vec2& p) const;
    bool deepInside(int lane, const Vec2& p, double margin) const;   // inside the footprint, over `margin` from its edge
    // NEAR-LANE INDEX: every lane in the cells its footprint's box, grown by kIndexReach, overlaps -- so a
    // nearestLane within that radius tests the lanes of one cell, in lane order, not all of them
    static constexpr double kIndexReach = 60.0, kIndexCell = 64.0;
    double ix0_ = 0, iy0_ = 0; int inx_ = 0, iny_ = 0;
    std::vector<std::vector<int>> index_;
    const std::vector<int>* candidates(const Vec2& p) const;
};

}  // namespace roads::lanes
}  // namespace engine

#endif
