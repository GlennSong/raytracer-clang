#include "balance.h"

#include "../procgen/city/polyline.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

Balance balanceOf(const std::vector<Vec3>& touching, Real floor, const Vec3& weight, const Vec3& goes, Real gravity) {
    Balance out;
    out.weight = weight;
    out.goes = goes;
    out.floor = floor;
    Poly2 soles;
    Real high = 0;
    for (const Vec3& p : touching) {
        soles.push_back(Vec2(p.x, p.z));
        high += p.y / static_cast<Real>(touching.size());
    }
    if (!touching.empty()) out.floor = high;
    out.footprint = convexHull(soles);
    const Real topples = out.topples(gravity);
    out.heads = Vec2(weight.x + goes.x * topples, weight.z + goes.z * topples);
    return out;
}

Real Balance::topples(Real gravity) const {
    constexpr Real kLow = 0.1;   // (m: lower than that nobody is balancing)
    return std::sqrt(std::max(weight.y - floor, kLow) / gravity);
}

Real insideBy(const Poly2& outline, const Vec2& p) {
    if (outline.empty()) return -1e9;
    // (one point or two make no area to be inside of)
    if (outline.size() == 1) return -(p - outline.front()).length();
    const Real edge = nearestOnPolyline(p, outline, true).dist;
    return outline.size() > 2 && pointInPolygon(outline, p) ? edge : -edge;
}

Vec2 keptWithin(const Poly2& outline, const Vec2& p, Real part) {
    if (outline.empty()) return p;
    Vec2 middle;
    for (const Vec2& c : outline) middle = middle + c * (1 / static_cast<Real>(outline.size()));
    Poly2 inner;
    for (const Vec2& c : outline) inner.push_back(middle + (c - middle) * part);
    return inner.size() < 2 ? middle : insideBy(inner, p) >= 0 ? p : nearestOnPolyline(p, inner, true).foot;
}

}  // namespace anim
}  // namespace engine
