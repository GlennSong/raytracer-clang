#include "engine/procgen/city/roads/lanes/road_levels.h"

#include "engine/procgen/city/roads/lanes/deck_mesh.h"   // junctionAreas
#include "engine/procgen/city/roads/lanes/polyline_ops.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace roads::lanes {

namespace {

constexpr double kStretch = 2.0;       // metres of road judged at a time where two run side by side
constexpr double kPastTheBand = 1.0;   // a stretch is cut this much wider than the road, so it holds all of its band

}  // namespace

RoadLevels::RoadLevels(const RoadLabGraph& g, const DeckHeight& H) : g_(g), H_(H), spansOn_(g.edges.size()), bridgesOn_(g.edges.size()) {
    const std::vector<JunctionArea> areas = junctionAreas(g);
    for (std::size_t j = 0; j < areas.size(); ++j)
        for (const JunctionSpan& sp : areas[j].spans)
            if (sp.edge >= 0 && static_cast<std::size_t>(sp.edge) < spansOn_.size()) spansOn_[static_cast<std::size_t>(sp.edge)].emplace_back(static_cast<int>(j), sp);
    for (const CrossingSpec& c : g.crossings) {
        if (c.kind != "bridge") continue;
        const auto a = g.index.find(c.a), b = g.index.find(c.b);
        if (a == g.index.end() || b == g.index.end()) continue;
        bridgesOn_[static_cast<std::size_t>(a->second)].emplace_back(b->second, c.at);
        bridgesOn_[static_cast<std::size_t>(b->second)].emplace_back(a->second, c.at);
    }
}

bool RoadLevels::meetAtJunction(int a, int b, const Vec2& p) const {
    if (a < 0 || b < 0) return false;
    if (a == b) return true;
    // within the corner rounding's own reach past the area (2 r: a kerb return of radius r runs on from where the kerbs
    // cross by at most r tan(turn/2), r for a square corner)
    const double reach = 2 * g_.rules.closing;
    const double sa = H_.onRoad(a, p).station, sb = H_.onRoad(b, p).station;
    for (const std::pair<int, JunctionSpan>& pa : spansOn_[static_cast<std::size_t>(a)]) {
        if (sa < pa.second.s0 - reach || sa > pa.second.s1 + reach) continue;
        for (const std::pair<int, JunctionSpan>& pb : spansOn_[static_cast<std::size_t>(b)])
            if (pb.first == pa.first && sb >= pb.second.s0 - reach && sb <= pb.second.s1 + reach) return true;
    }
    return false;
}

bool RoadLevels::oneSurface(int a, int b, const Vec2& p) const {
    if (a < 0 || b < 0) return false;
    if (meetAtJunction(a, b, p)) return true;
    // a stated bridge holds over the ground both roads cover there: as far from it as the two are wide
    const double wide = g_.carriagewayHalfWidth(g_.edges[static_cast<std::size_t>(a)]) + g_.carriagewayHalfWidth(g_.edges[static_cast<std::size_t>(b)]);
    for (const std::pair<int, Vec2>& br : bridgesOn_[static_cast<std::size_t>(a)])
        if (br.first == b && distance(br.second, p) <= wide) return false;
    return std::fabs(H_.ownRoad(a, p) - H_.ownRoad(b, p)) < g_.rules.sameLevelDz;
}

RoadLevels::Shared RoadLevels::sort(int a, int b, const PolySet& overlap) const {
    Shared out;
    const EdgeSpec& road = g_.edges[static_cast<std::size_t>(b)];
    const double half = std::max(g_.carriagewayHalfWidth(road), g_.sidewalkOuterHalfWidth(road)) + kPastTheBand;
    for (const Polygon2& piece : overlap) {
        if (piece.outer.size() < 3) continue;
        double s0 = road.s.back(), s1 = 0;
        for (const Vec2& q : piece.outer) {
            const double s = H_.onRoad(b, q).station;
            s0 = std::min(s0, s); s1 = std::max(s1, s);
        }
        // judged a stretch at a time, at the point of the piece's outline nearest the stretch's middle (on both roads)
        const int n = std::max(1, static_cast<int>(std::ceil((s1 - s0) / kStretch)));
        std::vector<char> one(static_cast<std::size_t>(n), 0);
        for (int k = 0; k < n; ++k) {
            const Vec2 mid = pointAt(road.xy, road.s, s0 + (s1 - s0) * (k + 0.5) / n);
            Vec2 at = piece.outer.front(); double nearest = distance(at, mid);
            for (std::size_t i = 0; i < piece.outer.size(); ++i) {
                const Vec2 p = piece.outer[i], d = piece.outer[(i + 1) % piece.outer.size()] - p;
                const double len2 = dot(d, d);
                const Vec2 q = len2 > 0 ? p + d * std::clamp(dot(mid - p, d) / len2, 0.0, 1.0) : p;
                if (distance(q, mid) < nearest) { nearest = distance(q, mid); at = q; }
            }
            one[static_cast<std::size_t>(k)] = oneSurface(a, b, at);
        }
        const std::size_t together = static_cast<std::size_t>(std::count(one.begin(), one.end(), char(1)));
        if (together < one.size()) out.apart = true;
        if (together == one.size()) { out.together.push_back(piece); continue; }
        for (int k = 0; k < n;) {
            if (!one[static_cast<std::size_t>(k)]) { ++k; continue; }
            int e = k; while (e < n && one[static_cast<std::size_t>(e)]) ++e;
            const std::vector<Vec2> line = sliceAtStations(road.xy, road.s, s0 + (s1 - s0) * k / n, s0 + (s1 - s0) * e / n);
            if (line.size() >= 2) {
                std::vector<Vec2> tan, nrm; frames(line, tan, nrm);
                Ring band;
                for (std::size_t i = 0; i < line.size(); ++i) band.push_back(line[i] + nrm[i] * half);
                for (std::size_t i = line.size(); i-- > 0;) band.push_back(line[i] - nrm[i] * half);
                for (Polygon2& p : intersectSets(PolySet{piece}, unionRings({band}))) out.together.push_back(std::move(p));
            }
            k = e;
        }
    }
    return out;
}

std::vector<int> sortIntoStoreys(const std::vector<std::vector<int>>& apart) {
    std::vector<int> storey(apart.size(), -1);
    for (std::size_t road = 0; road < apart.size(); ++road) {
        std::vector<char> taken(apart[road].size() + 1, 0);
        for (const int other : apart[road]) {
            const int s = storey[static_cast<std::size_t>(other)];
            if (s >= 0 && static_cast<std::size_t>(s) < taken.size()) taken[static_cast<std::size_t>(s)] = 1;
        }
        storey[road] = static_cast<int>(std::find(taken.begin(), taken.end(), char(0)) - taken.begin());
    }
    return storey;
}

}  // namespace roads::lanes
}  // namespace engine
