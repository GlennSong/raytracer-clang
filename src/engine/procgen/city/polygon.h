#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_POLYGON_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_POLYGON_H

#include "../../../rt_math.h"   // Real
#include <cstdint>
#include <vector>

namespace engine {

// 2D geometry in the city ground plane. The whole road/block/parcel pipeline
// (city-generation-plan.md §3, ADR-0038) is planar — terrain height is sampled
// only when geometry is finally placed — so it runs on these types, not Vec3.
// Convention: a Vec2 maps to world XZ (.x = world x, .y = world z), and the
// "up" cross product points along +world-Y, so CCW winding in (x,z) is the
// canonical front-facing/positive-area orientation.

struct Vec2 {
    Real x = 0, y = 0;
    Vec2() = default;
    Vec2(Real x, Real y) : x(x), y(y) {}

    Vec2 operator+(const Vec2& v) const { return {x + v.x, y + v.y}; }
    Vec2 operator-(const Vec2& v) const { return {x - v.x, y - v.y}; }
    Vec2 operator*(Real t) const { return {x * t, y * t}; }
    Vec2 operator/(Real t) const { return {x / t, y / t}; }
    Vec2 operator-() const { return {-x, -y}; }
    Vec2& operator+=(const Vec2& v) { x += v.x; y += v.y; return *this; }

    Real length() const { return std::sqrt(x * x + y * y); }
    Real lengthSquared() const { return x * x + y * y; }
};

inline Vec2 operator*(Real t, const Vec2& v) { return v * t; }
inline Real dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
// 2D scalar cross (z-component of the 3D cross): >0 when b is CCW from a.
inline Real cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline Vec2 normalize(const Vec2& v) {
    Real len = v.length();
    return len > 0 ? v / len : v;
}
// Left normal (rotate +90°): for a CCW polygon edge this points INWARD (the
// right normal (e.y, -e.x) is the outward one — what every skirt/step emitter
// uses); see inset(), which wants the inward direction explicitly.
inline Vec2 perp(const Vec2& v) { return {-v.y, v.x}; }
// The KERB side of travel along `dir`. Named for the maths, not the road: in world x/z (y up) (dir.y, -dir.x)
// points to the driver's LEFT -- traffic keeps left, UK/Japan style (Glenn, 2026-10-02: "I want to keep it that
// way"). Lanes fill this half of a two-way road, and a bus stop's kerb is on this side.
inline Vec2 rightOf(const Vec2& dir) { return {dir.y, -dir.x}; }
inline Real distance(const Vec2& a, const Vec2& b) { return (a - b).length(); }
inline Vec2 lerp(const Vec2& a, const Vec2& b, Real t) { return a + (b - a) * t; }
// Two plan points are the same place within the tolerance: the DISTANCE between them is no more than `eps` (a circle,
// as every same-point check in the road code measures it -- `distance(a, b) < tolerance` -- so moving one of those to
// this changes nothing but the name). NOT each coordinate on its own, which is what the Vec3 approxEqual in rt_math.h
// asks. Pass a named tolerance (rt_math.h kSamePoint, kWrittenStation). The same point is always the same (infinite
// coordinates too); a NaN coordinate: false.
inline bool approxEqual(const Vec2& a, const Vec2& b, Real eps) {
    const Real dx = comparedDifference(a.x, b.x), dy = comparedDifference(a.y, b.y);
    return std::sqrt(dx * dx + dy * dy) <= eps;
}

using Poly2 = std::vector<Vec2>;

// Signed area: positive when the ring is wound counter-clockwise in (x,y).
Real signedArea(const Poly2& poly);
inline Real area(const Poly2& poly) { return std::abs(signedArea(poly)); }
inline bool isCCW(const Poly2& poly) { return signedArea(poly) > 0; }
void ensureCCW(Poly2& poly);           // reverse in place if wound CW
// AN OUTLINE'S OWN NUMBER (#317 step 6, ADR-0503): a hash of the ring itself, its corners rounded to the centimetre, read
// counter-clockwise from its lowest corner (least x, then least y). The same ring gives the same number wherever it sits
// in a list, whichever corner it starts at and whichever way it is wound; move any corner a centimetre and it changes.
// It is what a block's and a lot's dice are seeded from, so an edit elsewhere leaves them alone.
uint32_t outlineKey(const Poly2& poly);
// ...and the ring turned (not reversed) to start at that same lowest corner, so whatever walks it from its first corner
// (the parcel walk) walks every copy of it the same way.
void startAtLowestCorner(Poly2& poly);

Vec2 centroid(const Poly2& poly);      // area centroid (falls back to vertex mean)
Real perimeter(const Poly2& poly);
void bounds(const Poly2& poly, Vec2& lo, Vec2& hi);
bool pointInPolygon(const Poly2& poly, const Vec2& p);   // ray-cast, edge-inclusive-ish
// A point inside `poly` (by pointInPolygon): its centroid when that is inside, else the middle of the widest stretch
// inside along the horizontal line through the centroid (a C- or L-shaped ring's centroid can lie outside it).
Vec2 interiorPoint(const Poly2& poly);

// Oriented minimum-area bounding box, aligned to a convex-hull edge (the optimal
// rectangle is always edge-aligned). axis[0]/axis[1] are unit and perpendicular;
// half[i] is the half-extent along axis[i]. The parcel subdivision splits along
// the longer axis (city-generation-plan.md §3.3).
struct OBB2 {
    Vec2 center;
    Vec2 axis[2] = {{1, 0}, {0, 1}};
    Real half[2] = {0, 0};
    int longAxis() const { return half[0] >= half[1] ? 0 : 1; }
};
OBB2 orientedBoundingBox(const Poly2& poly);

// Andrew's monotone-chain convex hull (CCW, no collinear duplicates).
Poly2 convexHull(const Poly2& points);

// Sutherland–Hodgman clip of `poly` against the half-plane { p : dot(n,p) <= c }.
// Returns the kept (possibly empty) piece. Robust for convex and mildly concave
// blocks; the road→block faces this consumes are simple polygons.
Poly2 clipHalfPlane(const Poly2& poly, const Vec2& n, Real c);

// Split `poly` by the infinite line through `p` with direction `dir` into the two
// half-plane pieces (`left` = the dot(normal,·) <= side). Either piece may be empty.
void splitByLine(const Poly2& poly, const Vec2& p, const Vec2& dir,
                 Poly2& left, Poly2& right);

// Inset (offset inward) a polygon by `d` along each edge's inward normal,
// re-intersecting consecutive offset edges. Correct for convex polygons and good
// for the convex-ish blocks the pipeline produces; returns empty if the inset
// collapses or self-intersects (a sliver block, dropped by the caller).
Poly2 inset(const Poly2& poly, Real d);

// THE LARGEST PART OF `box` THAT LIES INSIDE `poly`, `margin` clear of its edge: a box on the same axes (to a
// twenty-fourth of the box each way). The box itself when all of it does. The bounding box of a ring with a slanted or
// cut corner reaches past the ring there; this is the box to use when something is going to stand in it. Half extents
// of zero when no part fits.
OBB2 boxInside(const Poly2& poly, const OBB2& box, Real margin);

}  // namespace engine

#endif
