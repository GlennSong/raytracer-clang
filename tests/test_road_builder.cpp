// ONE ROAD MODULE, SEVERAL BUILDERS (Glenn, 2026-09-20: "I'd like to take what's
// in lanelab and make it a new road building module and allow us to switch
// between using the old one and the new one ... call one or the other up via lua
// or some common C++ interface").
//
// The interface is here, and since the lattice retired (2026-10-14) one builder sits
// behind it: lanes. Selection stays DATA -- the road block's "builder" -- so a new
// builder can join without a rebuild of every level.
#include "test_framework.h"

#include "../src/engine/procgen/city/roads/kerb_coords.h"
#include "../src/engine/procgen/city/roads/road_builder.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace engine;

TEST_CASE(road_builders_are_chosen_by_data_not_by_a_build_flag) {
    const std::vector<std::string> names = roads::roadBuilderNames();
    // ONE BUILDER: the lattice retired (2026-10-14); lanes is the default and the only one.
    CHECK(names.size() == 1u);
    CHECK(std::find(names.begin(), names.end(), "lanes") != names.end());
    CHECK(roads::roadBuilderName(nlohmann::json::object()) == "lanes");
    CHECK(roads::roadBuilderName(nlohmann::json{{"builder", "lanes"}}) == "lanes");
    CHECK(roads::roadBuilder("lanes") != nullptr);
    CHECK(roads::roadBuilder("lattice") == nullptr);
    // A name this build does not have is a miss, not a crash...
    CHECK(roads::roadBuilder("no-such-builder") == nullptr);
    // ...and a level that asks for one still gets the builder there is.
    CHECK(std::string(roads::roadBuilderFor(nlohmann::json{{"builder", "no-such-builder"}}).name()) == "lanes");
}


// A SIDEWALK KNOWS ITS KERB (ADR-0793): u the metres in from the kerb, v along it, right inside every triangle and not
// only at its corners, with the surface where it was and no crack between the pieces.
namespace {
RenderMesh flatMesh(const std::vector<Vec3>& at, const std::vector<uint32_t>& tris) {
    RenderMesh m;
    for (const Vec3& p : at) m.vertices.push_back(Vertex(p, Vec3(0, 1, 0), Vec3(1, 0, 0), 0, 0));
    m.indices = tris;
    return m;
}
double planArea(const RenderMesh& m) {
    double sum = 0;
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        const Vec3 a = m.vertices[m.indices[t]].position, b = m.vertices[m.indices[t + 1]].position, c = m.vertices[m.indices[t + 2]].position;
        sum += 0.5 * std::fabs((b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x));
    }
    return sum;
}
}  // namespace

TEST_CASE(kerb_coords_on_a_straight_sidewalk_need_no_cuts) {
    const std::vector<Poly2> kerb{{Vec2(0, 0), Vec2(130, 0), Vec2(130, 130), Vec2(0, 130)}};
    RenderMesh m = flatMesh({Vec3(20, 1, 0), Vec3(60, 1, 0), Vec3(60, 1, 4), Vec3(20, 1, 4)}, {0, 1, 2, 0, 2, 3});
    roads::layKerbCoords(m, kerb, 6.0);
    CHECK(m.indices.size() == 6u);
    CHECK(m.vertices.size() == 4u);
    for (const Vertex& v : m.vertices) {
        CHECK(std::fabs(v.u - v.position.z) < 1e-4);
        CHECK(std::fabs(v.v - v.position.x) < 1e-3);   // (520 m of kerb is 400 whole slabs: nothing to stretch)
    }
}

TEST_CASE(kerb_coords_turn_a_round_corner_without_cracks) {
    // a kerb rounding a corner at 8 m, and the 4 m of sidewalk inside it as a few long triangles
    Poly2 kerb;
    std::vector<Vec3> at;
    std::vector<uint32_t> tris;
    const int n = 4;
    for (int i = 0; i <= n; ++i) {
        const double a = 1.5707963267948966 * i / n;
        at.push_back(Vec3(static_cast<Real>(8 * std::cos(a)), 0, static_cast<Real>(8 * std::sin(a))));
        at.push_back(Vec3(static_cast<Real>(4 * std::cos(a)), 0, static_cast<Real>(4 * std::sin(a))));
        kerb.push_back(Vec2(at[at.size() - 2].x, at[at.size() - 2].z));
    }
    kerb.push_back(Vec2(-60, 8)); kerb.push_back(Vec2(-60, -60)); kerb.push_back(Vec2(8, -60));
    for (uint32_t i = 0; i < 2u * n; i += 2) tris.insert(tris.end(), {i, i + 1, i + 2, i + 1, i + 3, i + 2});
    RenderMesh m = flatMesh(at, tris);
    const double before = planArea(m);
    roads::layKerbCoords(m, {kerb}, 6.0);
    CHECK(m.indices.size() > tris.size());
    CHECK(m.indices.size() < 3u * 2000u);
    CHECK(std::fabs(planArea(m) - before) < 1e-3 * before);

    auto toKerb = [&](double x, double z) {
        double best = 1e9;
        for (std::size_t i = 0; i < kerb.size(); ++i) {
            const Vec2 a = kerb[i], d = kerb[(i + 1) % kerb.size()] - a, q(x - a.x, z - a.y);
            const double t = std::min(1.0, std::max(0.0, (q.x * d.x + q.y * d.y) / (d.x * d.x + d.y * d.y)));
            best = std::min(best, std::hypot(q.x - d.x * t, q.y - d.y * t));
        }
        return best;
    };
    using Edge = std::pair<std::pair<long, long>, std::pair<long, long>>;
    std::map<Edge, int> edges;
    double worst = 0;
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        double u = 0, x = 0, z = 0;
        for (int k = 0; k < 3; ++k) {
            const Vertex& a = m.vertices[m.indices[t + k]];
            const Vertex& b = m.vertices[m.indices[t + (k + 1) % 3]];
            u += a.u / 3; x += a.position.x / 3; z += a.position.z / 3;
            auto key = [](const Vertex& v) { return std::make_pair(std::lround(v.position.x * 1e4), std::lround(v.position.z * 1e4)); };
            ++edges[std::minmax(key(a), key(b))];
        }
        worst = std::max(worst, std::fabs(u - toKerb(x, z)));
    }
    CHECK(worst < 0.06);
    // an edge drawn once is on the outline: the two ends, the kerb and the back -- never inside, where it is a crack
    int inside = 0;
    for (const auto& [e, count] : edges) {
        if (count != 1) { CHECK(count == 2); continue; }
        const double x = (e.first.first + e.second.first) * 0.5e-4, z = (e.first.second + e.second.second) * 0.5e-4;
        const double r = std::hypot(x, z);
        if (x > 0.01 && z > 0.01 && r > 4.02 && r < 7.6) ++inside;
    }
    CHECK(inside == 0);
}

TEST_CASE(kerb_coords_leave_a_footpath_and_a_far_square_without_a_kerbstone) {
    const std::vector<Poly2> kerb{{Vec2(0, 0), Vec2(130, 0), Vec2(130, 130), Vec2(0, 130)}};
    RenderMesh path = flatMesh({Vec3(20, 5, 0), Vec3(60, 5, 0), Vec3(60, 5, 2)}, {0, 1, 2});
    for (Vertex& v : path.vertices) { v.u = static_cast<float>(v.position.z - 1); v.v = static_cast<float>(v.position.x); }
    roads::layKerbCoords(path, kerb, 6.0);
    for (const Vertex& v : path.vertices) CHECK(v.u > 11.0f && v.u < 15.0f);
    RenderMesh far = flatMesh({Vec3(-90, 0, -90), Vec3(-80, 0, -90), Vec3(-80, 0, -80)}, {0, 1, 2});
    roads::layKerbCoords(far, kerb, 6.0);
    CHECK(far.indices.size() == 3u);
    for (const Vertex& v : far.vertices) CHECK(v.u > 12.0f);
}

// A STREET WEARS AS ONE ROAD (ADR-0793, 0805): its asphalt reads the metres from the nearest kerb off a map, kMidStreet at
// most, right to a few centimetres beside a kerb -- where the gutter's dirt is drawn from it -- and below 0 behind one.
TEST_CASE(street_kerb_map_gives_the_distance_from_the_nearest_kerb) {
    // a street 20 m wide between two blocks, no kerb on a whole metre; each kerb runs with the street on its left
    const std::vector<Poly2> kerb{{Vec2(-50, 0.3), Vec2(150, 0.3), Vec2(150, -60), Vec2(-50, -60)}, {Vec2(-50, 80), Vec2(150, 80), Vec2(150, 20.3), Vec2(-50, 20.3)}};
    const RenderMesh m = flatMesh({Vec3(0, 0, Real(0.3)), Vec3(100, 0, Real(0.3)), Vec3(100, 0, Real(20.3)), Vec3(0, 0, Real(20.3))}, {0, 1, 2, 0, 2, 3});
    const roads::KerbMap map = roads::streetKerbMap(m, kerb);
    CHECK(map.nx >= 101 && map.nz >= 21 && map.grey.size() == static_cast<std::size_t>(map.nx * map.nz));
    double worst = 0, worstNear = 0;
    for (double x = 0.2; x < 100; x += 3.7)
        for (double z = 0.31; z < 20.3; z += 0.13) {
            const double in = std::min(z - 0.3, 20.3 - z), off = std::fabs(map.at(Vec2(x, z)) - std::min(roads::kMidStreet, in));
            worst = std::max(worst, off);
            if (in < 2.0) worstNear = std::max(worstNear, off);
        }
    CHECK(worst < 0.3);
    CHECK(worstNear < 0.03);
    CHECK(map.at(Vec2(50, 0)) < 0.0);
}
