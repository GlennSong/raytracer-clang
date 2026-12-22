// THE FAR CROWD PLACED ON THE CPU (src/apps/citysim/far_traveller.h, crowd.comp's rule): along its route by the clock,
// up its walk's slope, to its side of the walk, facing its way, and gone when it has arrived or is not live.
#include "test_framework.h"

#include "../src/apps/citysim/far_traveller.h"
#include "../src/engine/systems/render_system.h"

#include <cmath>
#include <cstring>

using namespace engine;

namespace {
// 10 m along +x, climbing 2 m; then 10 m along +z on the level
const std::vector<float> kLinks = {0, 0, 0, 10, 2, 0, 10, 2, 0, 10, 2, 10};
std::vector<uint32_t> routeOf(uint32_t offset) {
    std::vector<uint32_t> r(offset * 2, 0);
    const float runs[2] = {0.0f, 10.0f};
    for (uint32_t k = 0; k < 2; ++k) {
        uint32_t bits;
        std::memcpy(&bits, &runs[k], sizeof bits);
        r.push_back(k);
        r.push_back(bits);
    }
    return r;
}
Renderer::CrowdAgent walker(uint32_t offset) {
    Renderer::CrowdAgent a;
    a.routeOff = offset;
    a.routeLen = 2;
    a.dist0 = 1.0f;
    a.t0 = 100.0f;
    a.speed = 2.0f;
    a.live = 1u | (200u << 8);
    return a;
}
bool isAt(const Mat4& m, double x, double y, double z) {
    return std::fabs(m.m[0][3] - x) < 1e-4 && std::fabs(m.m[1][3] - y) < 1e-4 && std::fabs(m.m[2][3] - z) < 1e-4;
}
}  // namespace

TEST_CASE(far_traveller_walks_its_route_by_the_clock) {
    const std::vector<uint32_t> routes = routeOf(3);
    const Renderer::CrowdAgent a = walker(3);
    Mat4 m;
    CHECK(citysim::farTravellerModel(a, kLinks, routes, 102.0f, 0.9f, m));   // 5 m along: half way up the first link
    CHECK(isAt(m, 5.0, 1.9, 0.0));
    CHECK(citysim::farTravellerModel(a, kLinks, routes, 90.0f, 0.9f, m));    // before its start: where it began
    CHECK(isAt(m, 1.0, 1.1, 0.0));
    CHECK(citysim::farTravellerModel(a, kLinks, routes, 107.0f, 0.9f, m));   // 15 m: half way along the second
    CHECK(isAt(m, 10.0, 2.9, 5.0));
}

TEST_CASE(far_traveller_faces_its_way_and_keeps_its_side) {
    const std::vector<uint32_t> routes = routeOf(0);
    Renderer::CrowdAgent a = walker(0);
    a.side = 1.5f;
    Mat4 m;
    CHECK(citysim::farTravellerModel(a, kLinks, routes, 102.0f, 0.0f, m));
    CHECK(isAt(m, 5.0, 1.0, -1.5));   // (x = dir.y, z = -dir.x)
    const Vec3 ahead = m.transformPoint(Vec3(0, 0, 1)) - m.transformPoint(Vec3(0, 0, 0));
    CHECK(std::fabs(ahead.x - 1.0) < 1e-4 && std::fabs(ahead.z) < 1e-4);
    const Vec3 side = m.transformPoint(Vec3(1, 0, 0)) - m.transformPoint(Vec3(0, 0, 0));
    CHECK(std::fabs(cross(Vec3(0, 1, 0), ahead).z - side.z) < 1e-4);   // a turn, not a mirror
}

TEST_CASE(far_traveller_is_not_drawn_once_arrived_or_not_live) {
    const std::vector<uint32_t> routes = routeOf(0);
    Renderer::CrowdAgent a = walker(0);
    Mat4 m;
    CHECK(!citysim::farTravellerModel(a, kLinks, routes, 109.6f, 0.0f, m));   // 20.2 m of 20
    a.live = 0;
    CHECK(!citysim::farTravellerModel(a, kLinks, routes, 102.0f, 0.0f, m));
    a.live = 1;
    a.routeLen = 0;
    CHECK(!citysim::farTravellerModel(a, kLinks, routes, 102.0f, 0.0f, m));
}

TEST_CASE(far_traveller_material_can_opt_out_of_shadows) {
    RenderMaterial m;
    CHECK(castsShadow(m));
    m.noShadow = true;
    CHECK(!castsShadow(m));
}
