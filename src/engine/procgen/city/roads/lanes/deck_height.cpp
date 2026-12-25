#include "engine/procgen/city/roads/lanes/deck_height.h"
#include "engine/procgen/city/roads/lanes/vertical_profile.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace engine {
namespace roads::lanes {

DeckHeight::DeckHeight(const RoadLabGraph& g, const LaneSet& L) : g_(g), L_(L) {
    partners_.assign(L.lanes.size(), {}); roadPartners_.assign(g.edges.size(), {});
    grids_.reserve(L.lanes.size());
    for (const Lane& l : L.lanes) grids_.push_back(std::make_unique<SegmentGrid>(l.xy(), 8.0));
    // the near-lane index: each lane's centreline box, grown by its half-width and 15 m of caps and fillets
    // (the footprint's reach past the centreline) and by the index's search reach
    std::vector<Box2> box(L.lanes.size());
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (size_t li = 0; li < L.lanes.size(); ++li) {
        Box2 b{1e300, 1e300, -1e300, -1e300};
        for (const Vec2& q : L.lanes[li].xy()) { b.minX = std::min(b.minX, q.x); b.minY = std::min(b.minY, q.y); b.maxX = std::max(b.maxX, q.x); b.maxY = std::max(b.maxY, q.y); }
        const double grow = L.lanes[li].width / 2 + 15.0 + kIndexReach;
        b.minX -= grow; b.minY -= grow; b.maxX += grow; b.maxY += grow;
        box[li] = b;
        if (L.lanes[li].xy().empty()) continue;
        x0 = std::min(x0, b.minX); y0 = std::min(y0, b.minY); x1 = std::max(x1, b.maxX); y1 = std::max(y1, b.maxY);
    }
    if (x0 < x1) {
        ix0_ = x0; iy0_ = y0;
        inx_ = std::max(1, static_cast<int>(std::ceil((x1 - x0) / kIndexCell)));
        iny_ = std::max(1, static_cast<int>(std::ceil((y1 - y0) / kIndexCell)));
        index_.assign(static_cast<size_t>(inx_) * static_cast<size_t>(iny_), {});
        for (size_t li = 0; li < L.lanes.size(); ++li) {
            if (L.lanes[li].xy().empty()) continue;
            const int i0 = std::clamp(static_cast<int>((box[li].minX - ix0_) / kIndexCell), 0, inx_ - 1), i1 = std::clamp(static_cast<int>((box[li].maxX - ix0_) / kIndexCell), 0, inx_ - 1);
            const int j0 = std::clamp(static_cast<int>((box[li].minY - iy0_) / kIndexCell), 0, iny_ - 1), j1 = std::clamp(static_cast<int>((box[li].maxY - iy0_) / kIndexCell), 0, iny_ - 1);
            for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) index_[static_cast<size_t>(j) * static_cast<size_t>(inx_) + static_cast<size_t>(i)].push_back(static_cast<int>(li));
        }
    }
}

const std::vector<int>* DeckHeight::candidates(const Vec2& p) const {
    static const std::vector<int> none;
    if (index_.empty()) return nullptr;
    const int i = static_cast<int>(std::floor((p.x - ix0_) / kIndexCell)), j = static_cast<int>(std::floor((p.y - iy0_) / kIndexCell));
    if (i < 0 || j < 0 || i >= inx_ || j >= iny_) return &none;   // beyond every lane's reach
    return &index_[static_cast<size_t>(j) * static_cast<size_t>(inx_) + static_cast<size_t>(i)];
}

void DeckHeight::setPartners(std::vector<std::vector<int>> partners) {
    partners_ = std::move(partners);
    for (auto& v : roadPartners_) v.clear();
    for (size_t li = 0; li < L_.lanes.size(); ++li) {
        int e = L_.lanes[li].road(); if (e < 0) continue;
        for (int q : partners_[li]) roadPartners_[static_cast<size_t>(e)].push_back(q);
    }
    for (auto& v : roadPartners_) {
        std::set<int> u(v.begin(), v.end()); v.assign(u.begin(), u.end());
        std::sort(v.begin(), v.end(), [&](int a, int b) { return L_.rank(a, g_) > L_.rank(b, g_); });
    }
    buildSeams();
}

void DeckHeight::buildSeams() {
    constexpr double kStep = 1.0, kTouch = 0.5;   // m: the sampling along each lane, and how near counts as touching
    edgeGrids_.clear(); edgeGrids_.reserve(g_.edges.size());
    for (const EdgeSpec& E : g_.edges) edgeGrids_.push_back(E.xy.size() >= 2 ? std::make_unique<SegmentGrid>(E.xy, 8.0) : nullptr);
    seams_.assign(g_.edges.size(), {});
    edgeLen_.assign(g_.edges.size(), 0.0);
    for (size_t e = 0; e < g_.edges.size(); ++e)
        for (size_t i = 1; i < g_.edges[e].xy.size(); ++i) edgeLen_[e] += (g_.edges[e].xy[i] - g_.edges[e].xy[i - 1]).length();
    // each road's own lanes, once: not a walk over every lane in the city per (road, partner)
    std::vector<std::vector<int>> roadLanes(g_.edges.size());
    for (size_t li = 0; li < L_.lanes.size(); ++li) {
        const Lane& l = L_.lanes[li];
        if (l.road() < 0 || static_cast<size_t>(l.road()) >= g_.edges.size() || l.isConnector() || l.xy().size() < 2) continue;
        roadLanes[static_cast<size_t>(l.road())].push_back(static_cast<int>(li));
    }
    for (size_t e = 0; e < g_.edges.size(); ++e) {
        if (!edgeGrids_[e] || roadPartners_[e].empty()) continue;
        for (int q : roadPartners_[e]) {
            std::vector<double> st;
            for (int li : roadLanes[e]) {
                const Lane& l = L_.lanes[static_cast<size_t>(li)];
                const double reach = l.width / 2 + kTouch;
                const Span<Vec2> xy = l.xy();
                const Span<double> along = l.s();
                size_t k = 0;
                for (double s = 0; s <= along.back() + 1e-9; s += kStep) {
                    while (k + 2 < along.size() && along[k + 1] < s) ++k;
                    const double span = along[k + 1] - along[k], t = span > 1e-9 ? std::clamp((s - along[k]) / span, 0.0, 1.0) : 0.0;
                    const Vec2 P(xy[k].x + (xy[k + 1].x - xy[k].x) * t, xy[k].y + (xy[k + 1].y - xy[k].y) * t);
                    if (!(distanceToLane(q, P, reach) <= reach)) continue;
                    double es = 0;
                    if (std::isfinite(edgeGrids_[e]->distanceWithin(P, kIndexReach, &es))) st.push_back(es);
                }
            }
            if (st.empty()) continue;
            std::sort(st.begin(), st.end());
            seams_[e].emplace_back(q, std::move(st));
        }
    }
}

bool DeckHeight::spineStation(int edge, const Vec2& p, double& s) const {
    if (edge < 0 || static_cast<size_t>(edge) >= seams_.size() || !edgeGrids_[static_cast<size_t>(edge)] ||
        seams_[static_cast<size_t>(edge)].empty())
        return false;
    return std::isfinite(edgeGrids_[static_cast<size_t>(edge)]->distanceWithin(p, kIndexReach, &s));
}

double DeckHeight::alongSeam(int edge, int partner, double s, double* fromEnd) const {
    for (const auto& [q, st] : seams_[static_cast<size_t>(edge)]) {
        if (q != partner) continue;
        if (fromEnd) *fromEnd = std::max(0.0, std::min(s, edgeLen_[static_cast<size_t>(edge)] - s));
        const std::vector<double>::const_iterator it = std::lower_bound(st.begin(), st.end(), s);
        double d = std::numeric_limits<double>::infinity();
        if (it != st.end()) d = *it - s;
        if (it != st.begin()) d = std::min(d, s - *(it - 1));
        return std::max(0.0, d - 0.5);   // (half the 1 m sampling: a point between two touching samples is on the seam)
    }
    return -1.0;
}

double DeckHeight::own(int lane, const Vec2& p) const {
    const Lane& l = L_.lanes[static_cast<size_t>(lane)];
    return laneHeightFrom(l, g_, l.isConnector() ? onLane(lane, p) : onRoad(l.road(), p));   // (laneHeightAt, by the grids)
}
double DeckHeight::ownRoad(int edge, const Vec2& p) const {
    const EdgeSpec& e = g_.edges[static_cast<size_t>(edge)];
    return interp(e.s, e.z, onRoad(edge, p).station);   // (projectZ, by the road's grid)
}

Projection DeckHeight::onLane(int lane, const Vec2& p) const {
    const Lane& l = L_.lanes[static_cast<size_t>(lane)];
    const SegmentGrid* grid = static_cast<size_t>(lane) < grids_.size() ? grids_[static_cast<size_t>(lane)].get() : nullptr;
    return grid ? grid->project(l.xy(), l.s(), p) : project(l.xy(), l.s(), p);
}

Projection DeckHeight::onRoad(int edge, const Vec2& p) const {
    const EdgeSpec& e = g_.edges[static_cast<size_t>(edge)];
    const SegmentGrid* grid = static_cast<size_t>(edge) < edgeGrids_.size() ? edgeGrids_[static_cast<size_t>(edge)].get() : nullptr;
    return grid ? grid->project(e.xy, e.s, p) : project(e.xy, e.s, p);
}

void DeckHeight::setFootprints(const std::vector<std::vector<Ring>>& outers, const std::vector<std::vector<Ring>>& holes) {
    boundaries_.assign(L_.lanes.size(), {});
    auto closed = [](const Ring& r) { std::vector<Vec2> p(r.begin(), r.end()); if (!r.empty()) p.push_back(r.front()); return p; };
    for (size_t li = 0; li < L_.lanes.size(); ++li) {
        Boundary& b = boundaries_[li];
        for (const Ring& r : outers[li]) { b.outers.emplace_back(closed(r), 8.0); b.outerRings.push_back(r); Polygon2 pg; pg.outer = r; b.outerBoxes.push_back(bounds(pg)); }
        for (const Ring& r : holes[li]) { b.holes.emplace_back(closed(r), 8.0); b.holeRings.push_back(r); }
    }
}

std::vector<char> DeckHeight::edgeFlags(const std::vector<int>& roads) const {
    std::vector<char> want(g_.edges.size(), 0); for (int e : roads) if (e >= 0 && e < static_cast<int>(want.size())) want[static_cast<size_t>(e)] = 1;
    return want;
}

int DeckHeight::nearestLane(const std::vector<int>& roads, const Vec2& p, double radius) const {
    return nearestLane(edgeFlags(roads), p, radius);
}

int DeckHeight::nearestLane(const std::vector<char>& want, const Vec2& p, double radius) const {
    int best = -1; double bd = radius;
    auto test = [&](size_t li) {
        const Lane& l = L_.lanes[li]; if (l.isConnector() || l.road() < 0 || !want[static_cast<size_t>(l.road())]) return;
        const double d = distanceToLane(static_cast<int>(li), p, radius); if (d < bd) { bd = d; best = static_cast<int>(li); }
    };
    const std::vector<int>* cand = radius <= kIndexReach ? candidates(p) : nullptr;
    if (cand) for (int li : *cand) test(static_cast<size_t>(li));   // ascending lane order: the full scan's answer
    else for (size_t li = 0; li < L_.lanes.size(); ++li) test(li);
    return best;
}

double DeckHeight::layerHeight(const std::vector<int>& roads, const Vec2& p) const {
    return layerHeight(edgeFlags(roads), roads, p);
}

double DeckHeight::layerHeight(const std::vector<char>& want, const std::vector<int>& roads, const Vec2& p, const std::vector<double>* band, const std::vector<char>* storey) const {
    // THE LAYER'S OWN LEVEL (Glenn, 2026-10-15: "there's a cut in the sidewalk because of the lane above it"): the
    // sidewalk outline ran on under a deck, but its vertices there took the deck's height -- the nearest lane in plan
    // -- and the triangles spanning the two levels were dropped as too steep. A lane deep around p is at another
    // level; skip it and every lane at its height there.
    constexpr double kEdge = 0.05;
    const std::vector<int>* cand = candidates(p);
    auto usable = [&](int c) { const Lane& l = L_.lanes[static_cast<size_t>(c)]; return !l.isConnector() && l.road() >= 0 && want[static_cast<size_t>(l.road())]; };
    auto ofStorey = [&](int c) { return !storey || (*storey)[static_cast<size_t>(L_.lanes[static_cast<size_t>(c)].road())]; };
    auto nearestAtLevel = [&](double ref) {
        int best = -1; double bd = kIndexReach;
        for (int c : *cand) {
            if (!usable(c) || std::fabs(deck(c, p) - ref) >= g_.rules.sameLevelDz) continue;
            const double d = distanceToLane(c, p, bd); if (d < bd) { bd = d; best = c; }
        }
        return best;
    };
    if (band && cand) {   // the layer's own road: the nearest lane whose road has this layer's band reaching p
        int own = -1; double od = std::numeric_limits<double>::infinity();
        for (int c : *cand) {
            if (!usable(c) || !ofStorey(c)) continue; const double w = (*band)[static_cast<size_t>(L_.lanes[static_cast<size_t>(c)].road())]; if (w <= 0) continue;
            const double d = distanceToLane(c, p, w + 2 * kEdge);
            if (!(d <= w + kEdge) || d >= od || deepInside(c, p, kEdge)) continue;
            od = d; own = c;
        }
        if (own >= 0) { const int best = nearestAtLevel(deck(own, p)); return deck(best >= 0 ? best : own, p); }
    }
    if (storey) {   // past every band's reach (a mitre's point): the nearest of the storey's own lanes
        const int own = nearestLane(*storey, p);
        if (own >= 0) { const double ref = deck(own, p); const int best = cand ? nearestAtLevel(ref) : -1; return best >= 0 ? deck(best, p) : ref; }
    }
    std::vector<double> otherLevels;
    if (cand) for (int c : *cand) if (usable(c) && deepInside(c, p, kEdge)) otherLevels.push_back(deck(c, p));
    if (!otherLevels.empty()) {
        int best = -1; double bd = kIndexReach;
        for (int c : *cand) {
            if (!usable(c)) continue;
            const double z = deck(c, p); bool other = false;
            for (double o : otherLevels) other = other || std::fabs(z - o) < g_.rules.sameLevelDz;
            if (other) continue;
            const double d = distanceToLane(c, p, bd); if (d < bd) { bd = d; best = c; }
        }
        if (best >= 0) return deck(best, p);
    }
    const int li = nearestLane(want, p); if (li >= 0) return deck(li, p);
    int best = roads.empty() ? -1 : roads[0]; double bd = 1e300;
    for (int e : roads) { const double d = onRoad(e, p).distance; if (d < bd) { bd = d; best = e; } }
    return best >= 0 ? ownRoad(best, p) : 0.0;
}

double DeckHeight::distanceToLane(int lane, const Vec2& p, double radius) const {
    const Lane& l = L_.lanes[static_cast<size_t>(lane)];
    if (boundaries_.empty() || boundaries_[static_cast<size_t>(lane)].outers.empty()) {
        double d = grids_[static_cast<size_t>(lane)]->distanceWithin(p, radius + l.width / 2 + 0.02);
        return std::isfinite(d) ? std::max(0.0, d - l.width / 2 - 0.01) : std::numeric_limits<double>::infinity();
    }
    // nearest boundary within the radius; inside (outer ring minus holes) means distance 0
    const Boundary& b = boundaries_[static_cast<size_t>(lane)]; double best = std::numeric_limits<double>::infinity();
    for (const SegmentGrid& g : b.outers) best = std::min(best, g.distanceWithin(p, radius));
    if (!std::isfinite(best)) return best;
    bool inside = false;
    for (size_t k = 0; k < b.outerRings.size() && !inside; ++k) {
        const Box2& bx = b.outerBoxes[k]; if (p.x < bx.minX || p.x > bx.maxX || p.y < bx.minY || p.y > bx.maxY) continue;
        inside = pointInPolygon(b.outerRings[k], p);
    }
    if (!inside) return best;
    double inHole = std::numeric_limits<double>::infinity();
    for (size_t k = 0; k < b.holeRings.size(); ++k) if (pointInPolygon(b.holeRings[k], p)) inHole = std::min(inHole, b.holes[k].distanceWithin(p, radius));
    return std::isfinite(inHole) ? inHole : 0.0;
}

bool DeckHeight::deepInside(int lane, const Vec2& p, double margin) const {
    const Lane& l = L_.lanes[static_cast<size_t>(lane)];
    if (boundaries_.empty() || boundaries_[static_cast<size_t>(lane)].outers.empty())
        return grids_[static_cast<size_t>(lane)]->distanceWithin(p, l.width / 2) < l.width / 2 - margin;
    const Boundary& b = boundaries_[static_cast<size_t>(lane)];
    for (const SegmentGrid& g : b.outers) if (std::isfinite(g.distanceWithin(p, margin))) return false;   // on the edge
    for (const SegmentGrid& g : b.holes) if (std::isfinite(g.distanceWithin(p, margin))) return false;
    bool inside = false;
    for (size_t k = 0; k < b.outerRings.size() && !inside; ++k) {
        const Box2& bx = b.outerBoxes[k]; if (p.x < bx.minX || p.x > bx.maxX || p.y < bx.minY || p.y > bx.maxY) continue;
        inside = pointInPolygon(b.outerRings[k], p);
    }
    for (size_t k = 0; k < b.holeRings.size() && inside; ++k) if (pointInPolygon(b.holeRings[k], p)) inside = false;
    return inside;
}

double DeckHeight::blendTo(double z, int edge, const std::vector<int>& partners, const Vec2& p) const {
    static thread_local int depth = 0; struct Guard { int& d; explicit Guard(int& x) : d(x) { ++d; } ~Guard() { --d; } } guard(depth);
    if (depth > 12) throw std::runtime_error("lanelab: partner chain too deep — the partner relation is not a strict order");
    // The NEAREST partner within blendLen pulls with a smoothstep of distance and takes over exactly at
    // the seam (d = 0), using the partner's DECK height so chains agree. Nearest only: a weighted mix of
    // several partners is smoother inside a lane but is no longer exact where two surfaces meet.
    // The distance is ALONG the road from where it meets the partner (alongSeam, #142) where that is known, so a
    // cross-section takes one pull; the 2-D distance to the footprint stands for a partner the road never touches.
    // AT A SPINE'S END (a junction mouth) the 2-D distance stands too, handing over to the along-road one over blendLen
    // from the end: there the seam stations ARE the mouth, the along-road pull was full right across it, and river_town's
    // streets stepped 74 % where the 2-D rule had them at 51 % (the spine-end samples off by 25 cm went 199 -> 337).
    double Lb = g_.rules.blendLen; int best = -1; double bd = std::numeric_limits<double>::infinity(), bw = bd;
    double station = 0;   // p's station on the road's spine: the same for every partner, so found once
    const bool onSpine = spineStation(edge, p, station);
    for (int q : partners) {
        const double d = distanceToLane(q, p, Lb); if (!(d < Lb)) continue;
        double fromEnd = 0;
        const double a = onSpine ? alongSeam(edge, q, station, &fromEnd) : -1.0;
        double t = std::min(1.0, fromEnd / Lb); t = t * t * (3 - 2 * t);
        const double use = a >= 0 ? t * a + (1 - t) * d : d;
        if (use < bw) { bw = use; bd = d; best = q; }
    }
    if (best < 0 || !(bw < Lb)) return z;
    double w = bw / Lb; w = w * w * (3 - 2 * w);
    // A partner pulls only where the two are at the same level. Partnership is per ROAD pair (a ramp and
    // the street it lands on), but the blend radius is 2D, so a ramp 20 m from that street and 4 m above
    // it was dragged down to it — a 3.8 m dip in the deck with the pier, placed from the profile, standing
    // 2.8 m proud of the surface (Glenn's cube at the end of the on-ramp). Fade the pull to nothing between
    // same_level_dz and bridge_h of vertical separation.
    // At the seam itself the two surfaces must meet exactly whatever their profiles say (a slip lane two
    // metres off its cross street on a hill still lands on it), so the fade only applies away from the
    // partner: full pull within kSeam of it, the level fade beyond.
    const double zp = deck(best, p), gap = std::fabs(zp - z), lo = g_.rules.sameLevelDz, hi = std::max(lo + 0.5, g_.rules.bridgeH);
    double f = gap <= lo ? 1.0 : gap >= hi ? 0.0 : 1.0 - (gap - lo) / (hi - lo); f = f * f * (3 - 2 * f);
    // ...but only a seam the two can actually share: a road BRIDGING its partner (Glenn, 2026-10-02, Third and
    // Dogwood: pass8 partners the street where they meet at grade, then crosses 8 m over it -- and within 3 m of
    // the street in plan the seam rule dragged the bridge down to it, a vertical wall of asphalt) is
    // grade-separated there, not a seam. Past bridge_h of separation the seam rule stands down.
    constexpr double kSeam = 3.0; const double nearSeam = bd >= kSeam || gap >= hi ? 0.0 : 1.0 - bd / kSeam;
    const double pull = (1 - w) * std::max(f, nearSeam);
    return pull * zp + (1 - pull) * z;
}

double DeckHeight::deck(int lane, const Vec2& p) const {
    const Lane& l = L_.lanes[static_cast<size_t>(lane)];
    return blendTo(own(lane, p), l.isConnector() ? -1 : l.road(), partners_[static_cast<size_t>(lane)], p);
}
double DeckHeight::deckRoad(int edge, const Vec2& p) const { return blendTo(ownRoad(edge, p), edge, roadPartners_[static_cast<size_t>(edge)], p); }

}  // namespace roads::lanes
}  // namespace engine
