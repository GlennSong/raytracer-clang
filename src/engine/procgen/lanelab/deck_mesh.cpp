#include "engine/procgen/lanelab/deck_mesh.h"
#include "engine/mesh_builder.h"
#include "engine/procgen/lanelab/polyline_ops.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace lanelab {

namespace {

Vec3 world(const Vec2& p, double h) { return Vec3(static_cast<Real>(p.x), static_cast<Real>(h), static_cast<Real>(p.y)); }

const Vec3 kAsphalt(0.045f, 0.045f, 0.05f), kConcrete(0.55f, 0.55f, 0.52f), kSidewalk(0.62f, 0.60f, 0.55f), kShoulder(0.10f, 0.10f, 0.10f),
           kMedian(0.22f, 0.34f, 0.14f), kPaintWhite(0.9f, 0.9f, 0.85f), kPaintYellow(0.95f, 0.75f, 0.15f), kGrass(0.20f, 0.30f, 0.13f);

void slab(RenderMesh& top, RenderMesh& side, const std::vector<DeckVertex>& verts, const std::vector<std::array<int, 3>>& tris,
          const std::vector<std::pair<int, int>>& boundary, double thick, double lift, const Vec3& color, const Vec3& sideColor,
          const std::vector<std::array<float, 6>>* uv) {
    for (size_t ti = 0; ti < tris.size(); ++ti) {
        const auto& t = tris[ti]; const DeckVertex& a = verts[static_cast<size_t>(t[0])]; const DeckVertex& b = verts[static_cast<size_t>(t[1])]; const DeckVertex& c = verts[static_cast<size_t>(t[2])];
        Vec3 A = world(a.xy, a.z + lift), B = world(b.xy, b.z + lift), C = world(c.xy, c.z + lift);
        if (uv) { const auto& u = (*uv)[ti]; MeshBuilder::emitTriUV(top, A, B, C, Vec3(0, 1, 0), color, u[0], u[1], u[2], u[3], u[4], u[5]); }
        else MeshBuilder::emitTri(top, A, B, C, Vec3(0, 1, 0), color);
        MeshBuilder::emitTri(top, world(a.xy, a.z + lift - thick), world(b.xy, b.z + lift - thick), world(c.xy, c.z + lift - thick), Vec3(0, -1, 0), color);
    }
    for (const auto& e : boundary) {
        const DeckVertex& a = verts[static_cast<size_t>(e.first)]; const DeckVertex& b = verts[static_cast<size_t>(e.second)];
        Vec2 d = b.xy - a.xy; if (d.length() < 1e-9) continue; Vec2 out = Vec2(d.y, -d.x) / d.length();   // interior on the left => outward is the right normal
        MeshBuilder::emitQuad(side, world(a.xy, a.z + lift), world(b.xy, b.z + lift), world(b.xy, b.z + lift - thick), world(a.xy, a.z + lift - thick),
                              Vec3(static_cast<Real>(out.x), 0, static_cast<Real>(out.y)), sideColor);
    }
}

void strip(RenderMesh& mesh, const std::vector<Vec2>& pts, const std::vector<double>& z, double halfWidth, double dash, double gap, const Vec3& color) {
    double acc = 0;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        Vec2 d = pts[i+1] - pts[i]; double L = d.length(); if (L < 1e-9) continue; Vec2 n = perp(d / L) * halfWidth;
        if (dash <= 0 || std::fmod(acc, dash + gap) < dash)
            MeshBuilder::emitQuad(mesh, world(pts[i] - n, z[i]), world(pts[i+1] - n, z[i+1]), world(pts[i+1] + n, z[i+1]), world(pts[i] + n, z[i]), Vec3(0, 1, 0), color);
        acc += L;
    }
}

}  // namespace

std::vector<NamedMesh> buildMeshes(const Result& r) {
    const RoadLabGraph& g = r.graph; const LaneSet& L = r.lanes; const DeckHeight& H = *r.heights;
    RenderMesh asphalt, concrete, sidewalk, shoulder, median, paintW, paintY, terrain;
    // decks with lane-local UVs
    for (const Surface& s : r.pavement.decks) {
        std::vector<std::array<float, 6>> uv(s.tris.size());
        for (size_t ti = 0; ti < s.tris.size(); ++ti) {
            const Lane& owner = L.lanes[static_cast<size_t>(s.triOwner[ti])];
            for (int k = 0; k < 3; ++k) {
                const DeckVertex& v = s.verts[static_cast<size_t>(s.tris[ti][static_cast<size_t>(k)])]; Projection pr = project(owner.xy, owner.s, v.xy);
                Vec2 q = pointAt(owner.xy, owner.s, pr.station); Vec2 t = tangentAtStation(owner.xy, owner.s, pr.station);
                double lateral = cross(t, v.xy - q);
                uv[ti][static_cast<size_t>(2 * k)] = static_cast<float>(lateral); uv[ti][static_cast<size_t>(2 * k + 1)] = static_cast<float>(pr.station);
            }
        }
        slab(asphalt, concrete, s.verts, s.tris, s.boundary, s.thick, 0.0, kAsphalt, kConcrete, &uv);
    }
    // layers
    auto layer = [&](const PolySet& poly, RenderMesh& top, const Vec3& color, double lift, double thick, bool anyRoad) {
        std::vector<int> roads; for (size_t i = 0; i < g.edges.size(); ++i) { const RoadClassSpec& c = g.cls(g.edges[i]); if (g.edges[i].laneCount() > 0 && (anyRoad || c.sidewalk > 0 || c.shoulder > 0 || c.median > 0)) roads.push_back(static_cast<int>(i)); }
        for (const FlatMesh& m : layerMeshes(g, H, poly, roads)) slab(top, concrete, m.verts, m.tris, m.boundary, thick, lift, color, kConcrete, nullptr);
    };
    layer(r.pavement.sidewalk, sidewalk, kSidewalk, 0.12, 0.42, false); layer(r.pavement.shoulder, shoulder, kShoulder, 0.0, 0.3, false); layer(r.pavement.median, median, kMedian, 0.10, 0.40, true);
    // piers
    for (const Pier& p : r.piers) {
        double h = p.z1 - p.z0; if (h <= 0) continue; RenderMesh box = MeshBuilder::box(Vec3(2.6f, static_cast<float>(h), 2.6f));
        MeshBuilder::appendTransformed(concrete, box, Mat4::translate(static_cast<Real>(p.xy.x), static_cast<Real>(p.z0 + h / 2), static_cast<Real>(p.xy.y)));
    }
    // markings: each lane edge classified by what lies just outside it
    for (size_t li = 0; li < L.lanes.size(); ++li) {
        const Lane& l = L.lanes[li];
        for (int side = 0; side < 2; ++side) {
            const std::vector<Vec2>& E = side == 0 ? l.left : l.right; std::vector<Vec2> pts; std::vector<double> z; std::vector<int> style;   // 0 edge, 1 lane, 2 centre
            std::vector<double> Es = stations(E); int n = std::max(2, static_cast<int>(Es.back() / 4.0) + 1);
            for (int k = 0; k < n; ++k) {
                double st = Es.back() * k / (n - 1); Vec2 p = pointAt(E, Es, st); Vec2 t = tangentAtStation(E, Es, st); Vec2 nrm = perp(t) * (side == 0 ? 1.0 : -1.0); Vec2 q = p + nrm * 0.3;
                int sty = 0;
                for (size_t oj = 0; oj < L.lanes.size() && sty == 0; ++oj) {
                    if (oj == li || r.pavement.footprints[oj].empty()) continue; Box2 b = bounds(r.pavement.footprints[oj][0]);
                    if (q.x < b.minX || q.x > b.maxX || q.y < b.minY || q.y > b.maxY || !contains(r.pavement.footprints[oj], q)) continue;
                    const Lane& o = L.lanes[oj]; Projection pr = project(o.xy, o.s, q);
                    double same = dot(t * static_cast<double>(l.dir), tangentAtStation(o.xy, o.s, pr.station) * static_cast<double>(o.dir)); sty = same > 0 ? 1 : 2;
                }
                pts.push_back(p); z.push_back(H.deck(static_cast<int>(li), p) + 0.02); style.push_back(sty);
            }
            size_t i = 0;
            while (i < pts.size()) {
                size_t j = i; while (j + 1 < pts.size() && style[j + 1] == style[i]) ++j;
                if (j > i) {
                    std::vector<Vec2> seg(pts.begin() + static_cast<long>(i), pts.begin() + static_cast<long>(j) + 1); std::vector<double> sz(z.begin() + static_cast<long>(i), z.begin() + static_cast<long>(j) + 1);
                    if (style[i] == 1) strip(paintW, seg, sz, 0.06, 3.0, 6.0, kPaintWhite); else if (style[i] == 2) strip(paintY, seg, sz, 0.07, 0, 0, kPaintYellow); else strip(paintW, seg, sz, 0.08, 0, 0, kPaintWhite);
                }
                i = j + 1;
            }
        }
    }
    // terrain
    if (r.hasTerrain) {
        const HeightGrid& G = r.terrain;
        for (int j = 0; j < G.ny; ++j) for (int i = 0; i < G.nx; ++i) {
            Vertex v; v.position = world(Vec2(G.x0 + i * G.res, G.y0 + j * G.res), G.at(i, j)); v.normal = Vec3(0, 1, 0); v.color = kGrass; v.u = static_cast<float>(i); v.v = static_cast<float>(j); terrain.vertices.push_back(v);
        }
        MeshBuilder::gridIndices(terrain, G.nx, G.ny, 0); MeshBuilder::recomputeNormals(terrain);
    }
    std::vector<NamedMesh> out;
    auto add = [&](const char* n, RenderMesh& m, const Vec3& c) { if (!m.indices.empty()) out.push_back({n, std::move(m), c}); };
    add("asphalt", asphalt, kAsphalt); add("concrete", concrete, kConcrete); add("sidewalk", sidewalk, kSidewalk); add("shoulder", shoulder, kShoulder); add("median", median, kMedian);
    add("paint_white", paintW, kPaintWhite); add("paint_yellow", paintY, kPaintYellow); add("terrain", terrain, kGrass);
    return out;
}

}  // namespace lanelab
}  // namespace engine
