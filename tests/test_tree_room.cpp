// A tree beside a building is turned, then planted smaller, then left out, until none of it goes through the wall
// (ADR-0779, #442). Checked against the grown models themselves, vertex by vertex, not against the reach they are fitted by.
#include "test_framework.h"

#include "../src/engine/procgen/city/shape_grammar.h"
#include "../src/engine/procgen/city/tree_room.h"
#include "../src/engine/procgen/real_tree.h"

#include <cmath>

using namespace engine;

namespace {

BuildingRecord block(Real x0, Real z0, Real x1, Real z1, int floors, Real setback = 0) {
    BuildingRecord r;
    r.plan = {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};
    r.params.floors = floors;
    if (setback > 0) { r.params.setbackEvery = setback; r.params.setbackFloors = 1; }
    r.height = r.params.groundHeight + floors * r.params.floorHeight;
    return r;
}

// The deepest any vertex of the planted tree stands inside the building, by its own storeys
Real deepest(const RealTree& t, const Vec3& foot, const TreeFit& f, const BuildingRecord& b) {
    const Mat4 m = Mat4::trs(foot, Quat::fromAxisAngle(Vec3(0, 1, 0), f.yaw), Vec3(f.scale, f.scale, f.scale));
    const std::vector<StoreyPlan> storeys = storeyPlans(b.plan, b.params);
    Real worst = 0;
    for (const RenderMesh* mesh : {&t.bark, &t.foliage})
        for (const Vertex& v : mesh->vertices) {
            const Vec3 p = m.transformPoint(v.position);
            for (const StoreyPlan& s : storeys) {
                if (p.y < b.baseY + s.y0 || p.y > b.baseY + s.y0 + s.h || !pointInPolygon(s.plan, Vec2(p.x, p.z))) continue;
                Real d = 1e9;
                for (std::size_t i = 0; i < s.plan.size(); ++i) {
                    const Vec2 a = s.plan[i], e = s.plan[(i + 1) % s.plan.size()] - a;
                    const Real u = std::clamp(dot(Vec2(p.x, p.z) - a, e) / e.lengthSquared(), Real(0), Real(1));
                    d = std::min(d, (a + e * u - Vec2(p.x, p.z)).length());
                }
                worst = std::max(worst, d);
            }
        }
    return worst;
}

}  // namespace

TEST_CASE(no_tree_goes_through_a_wall) {
    int planted = 0, touched = 0, turned = 0, smaller = 0, out = 0;
    Real worst = 0, before = 0;
    for (const RealSpecies sp : {RealSpecies::Maple, RealSpecies::Oak, RealSpecies::RoyalPalm, RealSpecies::CoconutPalm, RealSpecies::Monkeypod,
                                 RealSpecies::Poinciana, RealSpecies::Jacaranda, RealSpecies::Plumeria})
        for (const uint32_t seed : {1u, 7u, 40u}) {
            const RealTree t = realTree(sp, seed, 9.0);
            TreeReach reach;
            reach.add(t.bark);
            reach.add(t.foliage);
            for (const Real gap : {1.5, 2.5, 3.5, 5.0, 8.0})
                for (const bool corner : {false, true}) {
                    std::vector<BuildingRecord> one = {block(corner ? gap * 0.7 : -20, corner ? gap * 0.7 : gap, 20, 30, 5)};
                    TreeRoom room(one);
                    const Vec3 foot(0, 0, 0);
                    const TreeFit f = room.fit(reach, foot, seed * 0.7, 1.0);
                    before = std::max(before, deepest(t, foot, TreeFit{seed * 0.7, 1.0, true, false}, one[0]));
                    touched += f.touched;
                    if (!f.fits) { ++out; continue; }
                    ++planted;
                    smaller += f.scale < 0.999;
                    turned += f.touched && f.scale > 0.999;
                    const Real d = deepest(t, foot, f, one[0]);
                    if (d > 0.4) std::printf("    [trees] %s seed %u, wall at %.1f%s: %.2f m into it\n", realSpeciesName(sp), seed, gap, corner ? " (corner)" : "", d);
                    worst = std::max(worst, d);
                }
        }
    std::printf("    [trees] %d planted, %d would have touched: %d turned, %d smaller, %d left out; deepest %.2f m before, %.2f m after\n", planted, touched,
                turned, smaller, out, before, worst);
    CHECK(before > 1.0);
    CHECK(worst <= 0.4);
    CHECK(turned > 0 && smaller > 0);
}

TEST_CASE(a_tree_may_spread_over_a_low_roof_and_stays_as_planted_in_the_open) {
    TreeReach reach;   // a crown 4 m wide from 5 m up, on a bare trunk
    reach.bands.resize(9);
    for (std::size_t b = 0; b < 9; ++b) reach.bands[b].fill(b < 5 ? 0.2f : 4.0f);
    std::vector<BuildingRecord> low = {block(-10, 2, 10, 12, 0)}, tall = {block(-10, 2, 10, 12, 4)};
    CHECK(low[0].params.groundHeight < 5.0);
    TreeRoom overLow(low), byTall(tall);
    const TreeFit a = overLow.fit(reach, Vec3(0, 0, 0), 0.3, 1.0), b = byTall.fit(reach, Vec3(0, 0, 0), 0.3, 1.0);
    CHECK(a.fits && !a.touched && a.scale == 1.0 && a.yaw == 0.3);
    CHECK(b.touched && !b.fits);   // (a round crown cannot turn aside, and 0.6 of it still reaches in)
    const TreeFit away = byTall.fit(reach, Vec3(0, 0, -6), 0.3, 1.0);
    CHECK(away.fits && !away.touched);
}
