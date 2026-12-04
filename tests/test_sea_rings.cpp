// THE SEA'S RINGS AND ITS MAP (ADR-0620, procgen/city/water_mesh.h): the rings cover their square whole -- no gap, no
// overlap, no T-junction -- at rest and wherever the camera moves them, each vertex on its own ring's world grid; the
// sea map is the one bake the grid mesh, the cells and the rings' texture all read.
#include "test_framework.h"
#include "../src/engine/procgen/city/water_mesh.h"

#include <cmath>
#include <map>
#include <utility>
#include <vector>

using namespace engine;

namespace {
// twice the signed area in plan of triangle t at positions `xz`: + for the grid's own winding (gridCell's
// (0,0) (1,0) (1,1), clockwise seen from above)
double area2(const std::vector<std::pair<double, double>>& xz, const RenderMesh& m, std::size_t t) {
    const std::pair<double, double>& a = xz[m.indices[t]];
    const std::pair<double, double>& b = xz[m.indices[t + 1]];
    const std::pair<double, double>& c = xz[m.indices[t + 2]];
    return (b.first - a.first) * (c.second - a.second) - (b.second - a.second) * (c.first - a.first);
}
std::vector<std::pair<double, double>> moved(const RenderMesh& m, const SeaRingParams& r, double camX, double camZ) {
    std::vector<std::pair<double, double>> out;
    for (const Vertex& v : m.vertices) {
        const double s = seaRingSnap(r, v.position.x, v.position.z);
        out.push_back({v.position.x + std::floor(camX / s) * s, v.position.z + std::floor(camZ / s) * s});
    }
    return out;
}
}  // namespace

TEST_CASE(sea_rings_cover_their_square_with_no_gap_overlap_or_t_junction) {
    SeaRingParams r;   // 8 m, 16 half-width cells, 120 km (the first default; it is 2 m since ADR-0632)
    r.cell = 8.0;
    CHECK(r.levels() == 11);
    CHECK_APPROX(r.halfWidth(r.levels() - 1), 131072.0, 1e-6);
    const RenderMesh m = seaRings(r, 0.0, nullptr);
    // ring 0: 32 x 32 cells; each further ring 32^2 - 16^2 cells, its 64 along the finer ring fanned to 3 triangles
    CHECK(m.indices.size() / 3 == 2048u + 10u * (768u * 2u + 64u));
    const std::vector<std::pair<double, double>> xz = moved(m, r, 0.0, 0.0);
    double sum = 0.0;
    int flipped = 0;
    std::map<std::pair<uint32_t, uint32_t>, int> edges;   // directed edge -> uses
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        const double a = area2(xz, m, t);
        if (a <= 0.0) ++flipped;
        sum += 0.5 * a;
        for (int k = 0; k < 3; ++k) ++edges[{m.indices[t + k], m.indices[t + (k + 1) % 3]}];
    }
    CHECK(flipped == 0);
    const double H = r.halfWidth(r.levels() - 1);
    CHECK_APPROX(sum, 4.0 * H * H, 1.0);   // the whole square, nothing twice
    // every edge is met by its twin the other way (a T-junction leaves a long edge alone), but the outer square's
    double open = 0.0;
    int twice = 0;
    for (const auto& e : edges) {
        if (e.second > 1) ++twice;
        if (edges.count({e.first.second, e.first.first})) continue;
        const Vec3& a = m.vertices[e.first.first].position;
        const Vec3& b = m.vertices[e.first.second].position;
        CHECK(std::fabs(std::max(std::fabs(a.x), std::fabs(a.z)) - H) < 1e-6);
        CHECK(std::fabs(std::max(std::fabs(b.x), std::fabs(b.z)) - H) < 1e-6);
        open += (b - a).length();
    }
    CHECK(twice == 0);
    CHECK_APPROX(open, 8.0 * H, 1e-3);
    for (const Vertex& v : m.vertices) CHECK(v.position.y == 0.0);
}

TEST_CASE(sea_rings_stay_whole_and_on_their_grids_as_the_camera_moves) {
    SeaRingParams r;
    r.cell = 4.0;
    r.cells = 8;
    r.reach = 5000.0;
    const RenderMesh m = seaRings(r, 0.0, nullptr);
    const double H = r.halfWidth(r.levels() - 1), top = r.cell * std::ldexp(1.0, r.levels() - 1);
    const double cams[][2] = {{0.0, 0.0}, {3.9, -0.1}, {-1234.5, 777.25}, {9999.0, -9999.0}, {130.0, 2.0}, {-0.001, 4.0}};
    for (const auto& cam : cams) {
        const std::vector<std::pair<double, double>> xz = moved(m, r, cam[0], cam[1]);
        double sum = 0.0;
        int flipped = 0;
        for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            const double a = area2(xz, m, t);
            if (a < -1e-9) ++flipped;   // (a fine ring's outer row may close to nothing; never turn over)
            sum += 0.5 * a;
        }
        CHECK(flipped == 0);
        CHECK_APPROX(sum, 4.0 * H * H, 1e-3);   // still the whole square (the outermost one, moved by its own cell)
        // each vertex moves only in whole steps of its own (so it keeps to one fixed world grid: its ring's corners
        // on the ring's, a finer ring's midpoints on the finer one's), and the rings stay about the camera
        for (std::size_t i = 0; i < m.vertices.size(); ++i) {
            const Vec3& p = m.vertices[i].position;
            const double s = seaRingSnap(r, p.x, p.z);
            CHECK(std::fabs(std::remainder(xz[i].first - p.x, s)) < 1e-9);
            CHECK(std::fabs(std::remainder(xz[i].second - p.z, s)) < 1e-9);
        }
        const double cx = std::floor(cam[0] / top) * top, cz = std::floor(cam[1] / top) * top;
        CHECK(cam[0] - cx >= 0.0 && cam[0] - cx < top && cam[1] - cz >= 0.0 && cam[1] - cz < top);
    }
    // within one of ring 0's cells nothing moves at all; one cell on, ring 0 moves by exactly a cell
    const std::vector<std::pair<double, double>> a = moved(m, r, 0.5, 0.5), b = moved(m, r, 3.5, 3.9), c = moved(m, r, 4.5, 0.5);
    CHECK(a == b);
    int stepped = 0;
    for (std::size_t i = 0; i < m.vertices.size(); ++i)
        if (seaRingSnap(r, m.vertices[i].position.x, m.vertices[i].position.z) == r.cell) {
            CHECK_APPROX(c[i].first - a[i].first, r.cell, 1e-12);
            ++stepped;
        }
    CHECK(stepped > 0);
}

TEST_CASE(the_sea_map_is_the_one_bake_of_cells_mesh_and_texture) {
    WaterMeshParams wp;
    wp.lo = Vec2(-200, -200);
    wp.hi = Vec2(200, 200);
    wp.cell = 10.0;
    const HeightField floor = [](double x, double z) { return 0.02 * x - 2.0 + 0.01 * z; };
    const SeaMap map = buildSeaMap(floor, wp);
    CHECK(map.nx == 40 && map.nz == 40);
    int wet = 0;
    for (int j = 0; j < map.nz; ++j)
        for (int i = 0; i < map.nx; ++i) {
            const double x0 = wp.lo.x + i * wp.cell, z0 = wp.lo.y + j * wp.cell;
            const bool any = floor(x0, z0) < 0 || floor(x0 + 10, z0) < 0 || floor(x0, z0 + 10) < 0 || floor(x0 + 10, z0 + 10) < 0;
            CHECK(map.wetAt(i, j) == any);
            wet += any;
        }
    CHECK(wet > 100 && wet < 1500);
    CHECK(seaMapCells(map).size() == static_cast<std::size_t>(wet));
    CHECK(buildWaterMesh(floor, wp).indices.size() == static_cast<std::size_t>(wet) * 6);
    // depth at a corner is the corner's; between, the bilinear blend (exact on this plane); past the edge, the edge's
    CHECK_APPROX(map.depthAt(-200.0, -200.0), 0.0 - floor(-200, -200), 1e-4);
    CHECK_APPROX(map.depthAt(-55.0, 33.0), 0.0 - floor(-55, 33), 1e-4);
    CHECK_APPROX(map.depthAt(-900.0, 33.0), map.depthAt(-200.0, 33.0), 1e-6);
    // the texture: r g the corners', b the cell's
    const std::vector<float> tx = seaMapTexels(map);
    CHECK(tx.size() == 41u * 41u * 4u);
    CHECK_APPROX(tx[(3 * 41 + 5) * 4 + 0], map.depthAt(5, 3), 1e-6);
    CHECK_APPROX(tx[(3 * 41 + 5) * 4 + 1], map.shoreAt(5, 3), 1e-6);
    CHECK((tx[(3 * 41 + 5) * 4 + 2] > 0.5f) == map.wetAt(5, 3));
    // the rings' rest u/v come from the map
    SeaRingParams r;
    r.cell = 10.0;
    r.cells = 4;
    r.reach = 300.0;
    const RenderMesh rings = seaRings(r, 0.0, &map);
    for (const Vertex& v : rings.vertices) CHECK_APPROX(v.u, map.depthAt(v.position.x, v.position.z), 1e-5);
}
