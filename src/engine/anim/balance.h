#ifndef RAYTRACER_ENGINE_ANIM_BALANCE_H
#define RAYTRACER_ENGINE_ANIM_BALANCE_H

#include "../../rt_math.h"
#include "../procgen/city/polygon.h"

#include <vector>

namespace engine {
namespace anim {

// A BODY'S BALANCE (ADR-0832): what of the floor it stands on, and where on it its weight is heading. While that is within the
// first, pressing with its feet can bring it back. Everything here is in the world; a Vec2 is its (x, z).
struct Balance {
    Vec3 weight;                      // the middle of its weight...
    Vec3 goes;                        // ...and how that moves (m/s)
    Poly2 footprint;                  // the outline round all of its soles that touches the ground; empty: none does
    Real floor = 0;                   // how high that ground is
    Vec2 heads;                       // where on it the weight is heading

    bool stands() const { return !footprint.empty(); }
    Real topples(Real gravity) const; // how long weight as high as that takes to topple 2.7 times as far as it leans (s)
};

// `touching`: where its soles touch the ground. `floor`: how high the ground is if they do not. Weight that moves goes on for its
// speed times the time a body as high as that takes to topple (the "capture point" of walking robots).
Balance balanceOf(const std::vector<Vec3>& touching, Real floor, const Vec3& weight, const Vec3& goes, Real gravity);

// How far inside the outline that is (m; below 0: outside of it)
Real insideBy(const Poly2& outline, const Vec2& p);
// The nearest place to `p` in the outline drawn in to `part` of its size about its middle
Vec2 keptWithin(const Poly2& outline, const Vec2& p, Real part);

}  // namespace anim
}  // namespace engine

#endif
