#include "water_mesh.h"
#include "../../mesh_builder.h"
#include "../texture_field.h"   // chamferSweepGrid, boxBlurGrid

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace engine {

namespace {
// A cell is sea when any of its corners is below sea level (on the extent's ground).
bool seaCell(const HeightField& ground, const WaterMeshParams& p, double x0, double z0) {
    const double x1 = x0 + p.cell, z1 = z0 + p.cell;
    return ground(x0, z0) < p.seaLevel || ground(x1, z0) < p.seaLevel || ground(x0, z1) < p.seaLevel ||
           ground(x1, z1) < p.seaLevel;
}

// bilinear over a corner grid, clamped to its edge
float cornerLerp(const SeaMap& m, const std::vector<float>& v, double x, double z) {
    if (m.empty()) return 0.0f;
    const double fx = std::clamp((x - m.lo.x) / m.cell, 0.0, static_cast<double>(m.nx));
    const double fz = std::clamp((z - m.lo.y) / m.cell, 0.0, static_cast<double>(m.nz));
    const int i = std::min(static_cast<int>(fx), m.nx - 1), j = std::min(static_cast<int>(fz), m.nz - 1);
    const float tx = static_cast<float>(fx - i), tz = static_cast<float>(fz - j);
    const std::size_t w = static_cast<std::size_t>(m.nx) + 1;
    const float a = v[static_cast<std::size_t>(j) * w + i], b = v[static_cast<std::size_t>(j) * w + i + 1];
    const float c = v[static_cast<std::size_t>(j + 1) * w + i], d = v[static_cast<std::size_t>(j + 1) * w + i + 1];
    return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * tz;
}
}  // namespace

float SeaMap::depthAt(double x, double z) const {
    return outer && !covers(x, z) ? outer->depthAt(x, z) : cornerLerp(*this, depth, x, z);
}
float SeaMap::shoreAt(double x, double z) const {
    return outer && !covers(x, z) ? outer->shoreAt(x, z) : cornerLerp(*this, shore, x, z);
}

SeaMap buildSeaMap(const HeightField& floor, const WaterMeshParams& p) {
    SeaMap m;
    if (!floor || p.seaLevel <= -1e29 || p.cell <= 0.0) return m;
    m.level = p.seaLevel;
    m.lo = p.lo;
    m.cell = p.cell;
    const int nx = std::max(1, static_cast<int>(std::ceil((p.hi.x - p.lo.x) / p.cell)));
    const int nz = std::max(1, static_cast<int>(std::ceil((p.hi.y - p.lo.y) / p.cell)));
    m.nx = nx;
    m.nz = nz;
    // THE SHORE DISTANCE, SIGNED (ADR-0330): metres from the WATERLINE at every corner, + offshore and - inland,
    // so the interpolated value crosses 0 where the interpolated depth does. Seeded on each edge that crosses the
    // waterline (the crossing's own distance from either end) and spread by the chamfer sweep, capped at the wider
    // of the foam and surf bands.
    const int n = std::max(nx, nz) + 1;   // (the sweep's square grid)
    const float cap = static_cast<float>(std::max(p.foamBand, p.surfBand));
    std::vector<float> depth(static_cast<std::size_t>(n) * n, -1.0f);
    for (int j = 0; j <= nz; ++j)
        for (int i = 0; i <= nx; ++i)
            depth[static_cast<std::size_t>(j) * n + i] = static_cast<float>(p.seaLevel - floor(p.lo.x + i * p.cell, p.lo.y + j * p.cell));
    const float far = 1e9f;
    std::vector<float> off(depth.size(), far), in(depth.size(), far);
    for (int j = 0; j <= nz; ++j)
        for (int i = 0; i <= nx; ++i) {
            const std::size_t a = static_cast<std::size_t>(j) * n + i;
            const int nb[4][2] = {{i + 1, j}, {i - 1, j}, {i, j + 1}, {i, j - 1}};
            for (const auto& b : nb) {
                if (b[0] < 0 || b[1] < 0 || b[0] > nx || b[1] > nz) continue;
                const float da = depth[a], db = depth[static_cast<std::size_t>(b[1]) * n + b[0]];
                if ((da > 0.0f) == (db > 0.0f)) continue;
                const float t = da / (da - db);   // the crossing, from this corner (0..1 of the edge)
                (da > 0.0f ? off[a] : in[a]) = std::min(da > 0.0f ? off[a] : in[a], t * static_cast<float>(p.cell));
            }
        }
    const float c = static_cast<float>(p.cell);
    chamferSweepGrid(off, n, c, c * 1.41421356f);
    chamferSweepGrid(in, n, c, c * 1.41421356f);
    // the chamfer's eight directions draw its contours as polygons -- the surf's crests zigzagged at the cell's
    // scale -- so the distance is blurred, all but within a cell or two of the waterline (which stays put)
    std::vector<float> sd(depth.size());
    for (std::size_t a = 0; a < sd.size(); ++a) sd[a] = depth[a] > 0.0f ? std::min(off[a], cap) : -std::min(in[a], cap);
    const std::vector<float> soft = boxBlurGrid(sd, n, 2, 2);
    const std::size_t corners = static_cast<std::size_t>(nx + 1) * (nz + 1);
    m.depth.resize(corners);
    m.shore.resize(corners);
    m.offshore.resize(corners);
    for (int j = 0; j <= nz; ++j)
        for (int i = 0; i <= nx; ++i) {
            const std::size_t a = static_cast<std::size_t>(j) * n + i, o = static_cast<std::size_t>(j) * (nx + 1) + i;
            const float k = std::clamp((std::fabs(sd[a]) - c) / c, 0.0f, 1.0f);
            m.depth[o] = depth[a];   // (signed: the shader clamps it, and it crosses 0 with the shore distance)
            m.shore[o] = sd[a] + (soft[a] - sd[a]) * k;
            m.offshore[o] = depth[a] > 0.0f ? std::min(off[a], SeaMap::kOffshoreCap) : 0.0f;
        }
    const HeightField& ground = p.extent ? p.extent : floor;
    m.wet.assign(static_cast<std::size_t>(nx) * nz, 0);
    for (int j = 0; j < nz; ++j)
        for (int i = 0; i < nx; ++i)
            m.wet[static_cast<std::size_t>(j) * nx + i] = seaCell(ground, p, p.lo.x + i * p.cell, p.lo.y + j * p.cell) ? 1 : 0;
    return m;
}

std::vector<float> seaMapTexels(const SeaMap& m) {
    std::vector<float> t;
    if (m.empty()) return t;
    const int w = m.nx + 1, h = m.nz + 1;
    t.resize(static_cast<std::size_t>(w) * h * 4);
    for (int j = 0; j < h; ++j)
        for (int i = 0; i < w; ++i) {
            float* px = &t[(static_cast<std::size_t>(j) * w + i) * 4];
            px[0] = m.depthAt(i, j);
            px[1] = m.shoreAt(i, j);
            px[2] = m.wetAt(std::min(i, m.nx - 1), std::min(j, m.nz - 1)) ? 1.0f : 0.0f;
            px[3] = m.offshore.empty() ? 0.0f : m.offshore[static_cast<std::size_t>(j) * w + i];
        }
    return t;
}

std::vector<std::vector<Vec2>> seaMapCells(const SeaMap& m) {
    std::vector<std::vector<Vec2>> out;
    for (int j = 0; j < m.nz; ++j)
        for (int i = 0; i < m.nx; ++i) {
            if (!m.wetAt(i, j)) continue;
            const double x0 = m.lo.x + i * m.cell, z0 = m.lo.y + j * m.cell;
            out.push_back({Vec2(x0, z0), Vec2(x0 + m.cell, z0), Vec2(x0 + m.cell, z0 + m.cell), Vec2(x0, z0 + m.cell)});
        }
    return out;
}

RenderMesh buildWaterMesh(const SeaMap& m) {
    RenderMesh mesh;
    if (m.empty()) return mesh;
    const Vec3 up(0, 1, 0);
    const Vec3 col(0.09, 0.22, 0.34);   // fallback tint; the shader grades by depth
    // An INDEXED grid (ADR-0096): a corner is shared by the cells that meet it -- its depth and shore distance are
    // the corner's own, so the shading is the same either side.
    std::vector<int32_t> vid(static_cast<std::size_t>(m.nx + 1) * (m.nz + 1), -1);
    auto corner = [&](int i, int j) -> uint32_t {
        int32_t& id = vid[static_cast<std::size_t>(j) * (m.nx + 1) + i];
        if (id < 0) {
            Vertex v(Vec3(m.lo.x + i * m.cell, m.level, m.lo.y + j * m.cell), up, Vec3(1, 0, 0), m.depthAt(i, j), m.shoreAt(i, j));
            v.color = col;
            id = static_cast<int32_t>(mesh.vertices.size());
            mesh.vertices.push_back(v);
        }
        return static_cast<uint32_t>(id);
    };
    for (int j = 0; j < m.nz; ++j)
        for (int i = 0; i < m.nx; ++i) {
            if (!m.wetAt(i, j)) continue;   // all land: skip
            MeshBuilder::gridCell(mesh, corner(i, j), corner(i + 1, j), corner(i + 1, j + 1), corner(i, j + 1));
        }
    return mesh;
}

RenderMesh buildWaterMesh(const HeightField& floor, const WaterMeshParams& p) { return buildWaterMesh(buildSeaMap(floor, p)); }

int SeaRingParams::levels() const {
    if (cell <= 0.0) return 1;
    int k = 1;
    while (k < 24 && halfWidth(k - 1) < reach) ++k;
    return k;
}

int SeaRingParams::ringCells() const { return std::max(4, cells & ~1); }   // (even: a ring's inner edge falls on its own grid)

double SeaRingParams::halfWidth(int ring) const { return ringCells() * cell * std::ldexp(1.0, ring); }

double seaRingSnap(const SeaRingParams& r, double x, double z) {
    const double d = std::max(std::fabs(x), std::fabs(z)) + 0.5 * r.cell;   // (exact multiples of the cell: half a cell of slack)
    const int levels = r.levels();
    for (int k = 0; k < levels; ++k)
        if (d < r.halfWidth(k)) return r.cell * std::ldexp(1.0, k);
    return r.cell * std::ldexp(1.0, levels - 1);
}

RenderMesh seaRings(const SeaRingParams& r, double seaLevel, const SeaMap* map) {
    RenderMesh mesh;
    const int n = r.ringCells();
    const int levels = r.levels();
    const Vec3 up(0, 1, 0);
    const Vec3 col(0.09, 0.22, 0.34);   // the tint the sea's grid has always carried; the shader grades by depth
    // vertices shared by key: the position in ring 0's cells
    std::unordered_map<int64_t, uint32_t> ids;
    auto vert = [&](int64_t X, int64_t Z) -> uint32_t {
        const int64_t key = static_cast<int64_t>((static_cast<uint64_t>(X) << 32) ^ (static_cast<uint64_t>(Z) & 0xffffffffu));
        const auto it = ids.find(key);
        if (it != ids.end()) return it->second;
        const double x = static_cast<double>(X) * r.cell, z = static_cast<double>(Z) * r.cell;
        Vertex v(Vec3(x, seaLevel, z), up, Vec3(1, 0, 0), map ? map->depthAt(x, z) : 100.0f, map ? map->shoreAt(x, z) : 1e3f);
        v.color = col;
        const uint32_t id = static_cast<uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back(v);
        ids.emplace(key, id);
        return id;
    };
    for (int L = 0; L < levels; ++L) {
        const int64_t k = int64_t(1) << L;   // this ring's cell, in ring 0's
        const int h = n / 2;
        for (int j = -n; j < n; ++j)
            for (int i = -n; i < n; ++i) {
                const bool insideI = i >= -h && i < h, insideJ = j >= -h && j < h;
                if (L > 0 && insideI && insideJ) continue;   // the finer rings' square
                const int64_t x0 = i * k, z0 = j * k, x1 = x0 + k, z1 = z0 + k;
                // a cell along the finer ring's edge: that edge's midpoint is a vertex of the finer ring, so fan to it
                int side = -1;   // which edge is on the finer ring: 0 low z, 1 high z, 2 low x, 3 high x
                if (L > 0) {
                    if (insideI && j == h) side = 0;
                    else if (insideI && j == -h - 1) side = 1;
                    else if (insideJ && i == h) side = 2;
                    else if (insideJ && i == -h - 1) side = 3;
                }
                if (side < 0) {
                    MeshBuilder::quadFacing(mesh, vert(x0, z0), vert(x1, z0), vert(x1, z1), vert(x0, z1), up);
                    continue;
                }
                // p0-p1 the edge on the finer ring, m its midpoint, p2 and p3 across from p1 and p0
                int64_t p[4][2];
                const int64_t c[4][2] = {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};
                const int order[4][4] = {{0, 1, 2, 3}, {2, 3, 0, 1}, {3, 0, 1, 2}, {1, 2, 3, 0}};
                for (int q = 0; q < 4; ++q) { p[q][0] = c[order[side][q]][0]; p[q][1] = c[order[side][q]][1]; }
                const uint32_t a = vert(p[0][0], p[0][1]), b = vert(p[1][0], p[1][1]);
                const uint32_t cc = vert(p[2][0], p[2][1]), d = vert(p[3][0], p[3][1]);
                const uint32_t m = vert((p[0][0] + p[1][0]) / 2, (p[0][1] + p[1][1]) / 2);
                MeshBuilder::triFacing(mesh, a, m, d, up);
                MeshBuilder::triFacing(mesh, m, cc, d, up);
                MeshBuilder::triFacing(mesh, m, b, cc, up);
            }
    }
    return mesh;
}

}  // namespace engine
