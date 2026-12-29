#include "engine/procgen/city/roads/lanes/road_sheet.h"

#include "meshoptimizer.h"

#include <utility>
#include <set>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>

namespace engine::roads::lanes {

namespace {

struct Corner { std::size_t part; uint32_t vertex; };
using Place = std::tuple<Real, Real, Real>;
Place placeOf(const Vec3& p) { return {p.x, p.y, p.z}; }

// One square's triangles, three corners each, merged and appended to `out`. `held`: the corners other squares use too.
void mergeTile(const std::vector<RenderMesh*>& parts, const std::vector<Corner>& tile, const std::set<Place>& held, const SheetMerge& how,
               std::vector<RenderMesh>& out) {
    // One list of corners, a corner shared by the triangles that agree about it. Where two parts meet, or two lanes'
    // coordinates, the same point is there twice: the simplifier sees a seam and keeps its two sides together.
    std::vector<float> at, uv;            // three and two floats a corner
    std::vector<Corner> from;
    std::vector<unsigned char> lock;
    std::vector<unsigned int> tris;
    std::map<std::tuple<Place, std::size_t, float, float>, unsigned int> shared;
    const auto vertexAt = [&](const Corner& c) -> const Vertex& { return parts[c.part]->vertices[c.vertex]; };
    const Vec3 origin = vertexAt(tile.front()).position;   // (floats keep their millimetres near it)
    for (const Corner& c : tile) {
        const Vertex& v = vertexAt(c);
        const auto [it, fresh] = shared.try_emplace(std::make_tuple(placeOf(v.position), c.part, v.u, v.v), static_cast<unsigned int>(from.size()));
        if (fresh) {
            const Vec3 p = v.position - origin;
            at.insert(at.end(), {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)});
            uv.insert(uv.end(), {v.u, v.v});
            from.push_back(c);
            lock.push_back(held.count(placeOf(v.position)) ? 1 : 0);
        }
        tris.push_back(it->second);
    }

    // (an error in a coordinate counts as this many metres of height: at its limit it weighs as much as `flat`)
    const float weight[2] = {static_cast<float>(how.flat / kSheetAcross), static_cast<float>(how.flat / kSheetAlong)};
    std::vector<unsigned int> merged(tris.size());
    merged.resize(meshopt_simplifyWithAttributes(merged.data(), tris.data(), tris.size(), at.data(), from.size(), 3 * sizeof(float),
                                                 uv.data(), 2 * sizeof(float), weight, 2, lock.data(), 0, static_cast<float>(how.flat),
                                                 (how.keepOutline ? meshopt_SimplifyLockBorder : 0u) | meshopt_SimplifyErrorAbsolute));

    constexpr uint32_t kUnused = ~0u;
    std::vector<uint32_t> now(from.size(), kUnused);
    // A road's top faces up, clockwise seen from above, and its underside down. Of corners all but on one line the simplifier can leave a hair that
    // faces the other way, folded under its neighbours: they cover its ground, so it goes.
    constexpr double kHair = 1e-3;   // metres across
    for (std::size_t t = 0; t + 2 < merged.size(); t += 3) {
        const Vec3 &a = vertexAt(from[merged[t]]).position, &b = vertexAt(from[merged[t + 1]]).position, &c = vertexAt(from[merged[t + 2]]).position;
        const double facing = (how.facesUp ? 1 : -1) * ((c.z - a.z) * (b.x - a.x) - (c.x - a.x) * (b.z - a.z));   // twice its ground, > 0 facing as it should
        const double longest = std::max({(b - a).length(), (c - b).length(), (a - c).length()});
        if (facing <= 0 && -facing <= kHair * longest) continue;
        RenderMesh& m = out[from[merged[t]].part];
        for (std::size_t k = 0; k < 3; ++k) {
            const unsigned int i = merged[t + k];
            if (now[i] == kUnused) {
                now[i] = static_cast<uint32_t>(m.vertices.size());
                m.vertices.push_back(vertexAt(from[i]));
            }
            m.indices.push_back(now[i]);
        }
    }
}

}  // namespace

void mergeRoadSheet(const std::vector<RenderMesh*>& parts, const SheetMerge& how) {
    // each triangle to the square its middle lies in
    std::map<std::pair<int, int>, std::vector<Corner>> tiles;
    for (std::size_t p = 0; p < parts.size(); ++p) {
        const RenderMesh& m = *parts[p];
        for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            const Vec3 mid = (m.vertices[m.indices[t]].position + m.vertices[m.indices[t + 1]].position + m.vertices[m.indices[t + 2]].position) / Real(3);
            std::vector<Corner>& to = tiles[{static_cast<int>(std::floor(mid.x / how.tile)), static_cast<int>(std::floor(mid.z / how.tile))}];
            for (std::size_t k = 0; k < 3; ++k) to.push_back({p, m.indices[t + k]});
        }
    }
    // the corners two squares share
    std::map<Place, const std::vector<Corner>*> first;
    std::set<Place> held;
    for (const auto& [where, corners] : tiles)
        for (const Corner& c : corners) {
            const Place at = placeOf(parts[c.part]->vertices[c.vertex].position);
            const auto [it, fresh] = first.try_emplace(at, &corners);
            if (!fresh && it->second != &corners) held.insert(at);
        }
    std::vector<RenderMesh> out(parts.size());
    for (const auto& [where, corners] : tiles) mergeTile(parts, corners, held, how, out);
    for (std::size_t p = 0; p < parts.size(); ++p) {
        parts[p]->vertices = std::move(out[p].vertices);
        parts[p]->indices = std::move(out[p].indices);
    }
}

}  // namespace engine::roads::lanes
