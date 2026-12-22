// NOTHING IS SEEN FROM BEHIND (Glenn, 2026-12-22: "There are walls in the buildings (stairwells) that have flipped
// normals so you can see through them ... There's the watertower that has no bottom"). The viewer culls back faces, so
// a surface met from behind is a hole. mesh_audit says every triangle agrees with its own normal; it cannot say that a
// surface faces where people stand. This does: an eye is put where a person can be -- on every flight and landing, both
// sides of every doorway, on the roof beside what stands there, on the pavement -- and rays go out all round it. The
// first thing each meets must show its front.
#include "test_framework.h"

#include "../src/engine/procgen/city/architect.h"
#include "../src/engine/procgen/city/core_plan.h"
#include "../src/engine/procgen/city/polygon.h"
#include "../src/engine/procgen/city/shape_grammar.h"
#include "../src/engine/mesh_builder.h"
#include "../src/triangle_bvh.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

using namespace engine;

namespace {
struct Eye { Vec3 at; const char* where; };

// Drawn from both sides: met from behind it is still there.
bool drawnTwoSided(int part) {
    return part == static_cast<int>(PartId::GlassClear) || part == static_cast<int>(PartId::BeaconGlow) ||
           part == static_cast<int>(PartId::BeaconHaze);
}

// The triangles in two halves by which way they face, so a sheet drawn as two coincident faces (an inner wall: one for
// the room, one for the street) has one in each, and the ray that meets its back meets its front at the same place.
struct Half {
    std::vector<Triangle> tris;
    std::vector<int> part;
    std::vector<Vec3> normal;   // the face's front, by its winding
    TriangleBVH bvh;
};
struct World {
    Half half[2];
    struct Hit { Real t = 1e30; int part = -1; Vec3 normal; };
    Hit cast(int i, const Vec3& o, const Vec3& d) const {
        HitRecord h;
        Hit out;
        if (half[i].tris.empty() || !half[i].bvh.intersect(half[i].tris, Ray(o, d), 1e-4, 200, h)) return out;
        const std::size_t k = static_cast<std::size_t>(h.materialIndex);
        out.t = h.t; out.part = half[i].part[k]; out.normal = half[i].normal[k];
        return out;
    }
    // The first surface met, when it is met from BEHIND.
    bool hole(const Vec3& o, const Vec3& d, Hit& out) const {
        Hit a = cast(0, o, d), b = cast(1, o, d);
        if (b.t < a.t) std::swap(a, b);
        if (a.part < 0 || drawnTwoSided(a.part) || dot(a.normal, d) <= 1e-3) return false;
        if (b.t - a.t < 0.003 && dot(b.normal, d) < 0) return false;   // (its twin faces the eye)
        out = a;
        return true;
    }
    void add(const RenderMesh& m) {
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            const Vec3 a = m.vertices[m.indices[i]].position, b = m.vertices[m.indices[i + 1]].position, c = m.vertices[m.indices[i + 2]].position;
            const Vec3 n = cross(c - a, b - a);   // (front faces wind clockwise)
            if (n.length() < 1e-10) continue;
            const Vec3 u = normalize(n);
            const Real key = std::fabs(u.x) > 1e-3 ? u.x : std::fabs(u.y) > 1e-3 ? u.y : u.z;
            Half& hf = half[key > 0 ? 1 : 0];
            hf.tris.emplace_back(a, b, c, static_cast<int>(hf.tris.size()));
            hf.part.push_back(m.materialIndex);
            hf.normal.push_back(u);
        }
    }
};

std::vector<Eye> eyesOf(const Poly2& plan, const BuildingParams& p, const BuildingMesh& in, const BuildingMesh& ex) {
    std::vector<Eye> eyes;
    const Real eye = 1.6;
    const std::size_t entrance = entranceEdgeFor(plan, p);
    const std::vector<StoreyPlan> st = storeyPlans(plan, p);
    for (const StairRun& r : stairRuns(plan, p, entrance, st)) {
        if (!r.il.hasStair) continue;
        for (int k = r.k0; k < r.k1 && k + 1 < static_cast<int>(st.size()); ++k)
            for (Real t : {-0.12, 0.2, 0.5, 0.8, 1.1}) {
                const Vec2 q = r.il.stairFoot + r.il.stairDir * (r.il.run * t);
                // (clear of the outside wall: a flight that ends by it has no landing out there)
                const Poly2 room = offsetPlanPublic(st[static_cast<std::size_t>(k) + (t > 1)].plan, interiorWallInset(p) + 0.1);
                if (!pointInPolygon(room, q)) continue;
                const Real y0 = st[static_cast<std::size_t>(k)].y0, y1 = st[static_cast<std::size_t>(k) + 1].y0;
                eyes.push_back({Vec3(q.x, y0 + (y1 - y0) * std::clamp(t, Real(0), Real(1)) + eye, q.y), "stair"});
            }
    }
    const CorePlan core = coreFor(plan, p, entrance);
    if (core.valid)
        for (const CoreStair& s : core.stairs)
            for (std::size_t k = 0; k < st.size(); ++k) {
                const Real y = st[k].y0 + 0.05, h = st[k].h, L = s.landing, run = halfFlightRun(h, s.tread), w = s.flightWidth;
                eyes.push_back({s.shaft.at(s.shaft.width * 0.5, L * 0.5, y + eye), "core landing"});
                if (k + 1 == st.size()) continue;
                eyes.push_back({s.shaft.at(w * 0.5, L + run * 0.5, y + h * 0.25 + eye), "core flight"});
                eyes.push_back({s.shaft.at(s.shaft.width * 0.5, (L + run + s.shaft.depth) * 0.5, y + h * 0.5 + eye), "core half landing"});
                eyes.push_back({s.shaft.at(s.shaft.width - w * 0.5, L + run * 0.5, y + h * 0.75 + eye), "core flight"});
            }
    for (const Doorway& d : in.doorways) {
        const Vec3 n(-d.along.y, 0, d.along.x);
        for (Real s : {-0.7, 0.7}) eyes.push_back({d.at + n * s + Vec3(0, eye, 0), "doorway"});
    }
    auto standable = [&](const Vec2& q) {
        if (!pointInPolygon(st.back().plan, q)) return false;
        for (const RoofItem& r : ex.roof) if (pointInPolygon(offsetPlanPublic(r.footprint, -0.2), q)) return false;
        for (const Poly2& b : coreBulkheads(core, 0.3)) if (pointInPolygon(b, q)) return false;
        return true;
    };
    for (const RoofItem& r : ex.roof) {
        const Vec2 c = centroid(r.footprint);
        for (int i = 0; i < 6; ++i) {
            const Real a = i * M_PI / 3, d = std::sqrt(area(r.footprint)) * 0.75 + 0.8;
            const Vec2 q(c.x + d * std::cos(a), c.y + d * std::sin(a));
            if (standable(q)) eyes.push_back({Vec3(q.x, r.y0 + eye, q.y), "roof"});
        }
        if (r.kind == RoofItem::Kind::Tank) eyes.push_back({Vec3(c.x + 0.35, r.y0 + 0.4, c.y + 0.2), "under a water tower"});
    }
    const Vec2 c = centroid(plan);
    Real R = 0;
    for (const Vec2& q : plan) R = std::max(R, (q - c).length());
    for (int i = 0; i < 12; ++i) {
        const Real a = i * M_PI / 6;
        for (Real y : {Real(1.6), ex.height * 0.6, ex.height + 6.0})
            eyes.push_back({Vec3(c.x + (R + 5) * std::cos(a), y, c.y + (R + 5) * std::sin(a)), "outside"});
    }
    return eyes;
}
}  // namespace

TEST_CASE(no_surface_of_a_building_is_seen_from_behind) {
    const Poly2 rect = {{-9, -8}, {9, -8}, {9, 8}, {-9, 8}};
    const Poly2 big = {{-14, -13}, {14, -13}, {14, 13}, {-14, 13}};
    struct Seen { long n = 0; Vec3 eye, hit, normal; std::string recipe; };
    std::map<std::string, Seen> seen;
    long rays = 0, bad = 0;
    const char* only = std::getenv("RT_SEE_THROUGH");   // one recipe, while looking for a hole
    for (int i = 0; i < architectRecipeCount(); ++i) {
        const std::string name = architectRecipeName(i);
        if (only && name != only) continue;
        for (const Poly2& plan : {rect, big}) {
            BuildingRecipe r;
            if (!architectRecipeByName(name, 7u + static_cast<uint32_t>(i), 0.6, 2 * plan[1].x > 20 ? 26 : 16, area(plan), r)) continue;
            if (r.massing == BuildingRecipe::Massing::Park || r.massing == BuildingRecipe::Massing::Plaza ||
                r.massing == BuildingRecipe::Massing::Pagoda) continue;
            BuildingParams p = r.params;
            p.floors = std::min(p.floors, 7);   // (the storeys repeat)
            p.walkableGround = p.openDoorway = true;
            const BuildingMesh ex = growPlanBuilding(plan, p, 0.0), in = growInterior(plan, p, 0.0);
            World w;
            for (const RenderMesh& m : ex.parts) w.add(m);
            for (const RenderMesh& m : in.parts) w.add(m);
            for (const BalconyDoor& d : balconyDoors(plan, p, 0.0)) {   // (a door stands in every one, shut or swung)
                RenderMesh leaf;
                leaf.materialIndex = static_cast<int>(PartId::Door);
                const Vec2 a = d.a - d.n * p.windowInset, b = d.b - d.n * p.windowInset;
                const Vec3 A(a.x, d.y0, a.y), B(b.x, d.y0, b.y), up(0, d.h, 0), n(d.n.x, 0, d.n.y);
                for (const Vec3& to : {n, n * -1.0}) MeshBuilder::emitQuad(leaf, A, B, B + up, A + up, to, Vec3(1, 1, 1));
                w.add(leaf);
            }
            for (Half& hf : w.half) hf.bvh.build(hf.tris);
            std::vector<Eye> eyes = eyesOf(plan, p, in, ex);
            const std::size_t step = std::max<std::size_t>(1, eyes.size() / 90);
            for (std::size_t e = i % step; e < eyes.size(); e += step) {
                const int N = 220;
                for (int k = 0; k < N; ++k) {   // a Fibonacci sphere
                    const Real y = 1 - 2 * (k + 0.5) / N, rr = std::sqrt(1 - y * y), a = k * 2.399963 + e;
                    const Vec3 d(rr * std::cos(a), y, rr * std::sin(a));
                    World::Hit h;
                    ++rays;
                    if (!w.hole(eyes[e].at, d, h)) continue;
                    ++bad;
                    const Vec3 n = h.normal;
                    Seen& s = seen[std::string(eyes[e].where) + " / part " + std::to_string(h.part) +
                                   (n.y > 0.5 ? " / a top" : n.y < -0.5 ? " / an underside" : " / a side")];
                    if (s.n++ == 0 || s.recipe.find(name) == std::string::npos) s.recipe += " " + name;
                    if (s.n == 1) { s.eye = eyes[e].at; s.hit = eyes[e].at + d * h.t; s.normal = n; }
                }
            }
        }
    }
    for (const auto& [k, s] : seen)
        std::printf("    %-46s %6ld  eye %.2f %.2f %.2f hit %.2f %.2f %.2f n %.2f %.2f %.2f |%s\n", k.c_str(), s.n, s.eye.x, s.eye.y, s.eye.z,
                    s.hit.x, s.hit.y, s.hit.z, s.normal.x, s.normal.y, s.normal.z, s.recipe.substr(0, 150).c_str());
    std::printf("    %ld of %ld rays met a surface from behind\n", bad, rays);
    CHECK(rays > 100000);
    // (a ray in fifteen thousand slips along a joint where two pieces meet at an edge, most of them on the twisted towers
    // and the parking garage: a pixel, not a hole)
    CHECK(bad * 15000 < rays);
}
