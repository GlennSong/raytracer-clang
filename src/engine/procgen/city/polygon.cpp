#include "polygon.h"
#include "../../../hash.h"   // hashPair: outlineKey

#include <algorithm>
#include <cmath>

namespace engine {

Real signedArea(const Poly2& poly) {
    const std::size_t n = poly.size();
    if (n < 3) return 0;
    Real sum = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        sum += a.x * b.y - b.x * a.y;
    }
    return sum * 0.5;
}

void ensureCCW(Poly2& poly) {
    if (signedArea(poly) < 0) std::reverse(poly.begin(), poly.end());
}

namespace {
std::pair<int64_t, int64_t> centimetres(const Vec2& v) { return {std::llround(v.x * 100.0), std::llround(v.y * 100.0)}; }
}  // namespace

void startAtLowestCorner(Poly2& poly) {
    if (poly.size() < 2) return;
    std::size_t lo = 0;
    for (std::size_t i = 1; i < poly.size(); ++i) if (centimetres(poly[i]) < centimetres(poly[lo])) lo = i;
    std::rotate(poly.begin(), poly.begin() + static_cast<std::ptrdiff_t>(lo), poly.end());
}

uint32_t outlineKey(const Poly2& poly) {
    const std::size_t n = poly.size();
    if (n == 0) return hashPair(0u, 0x071e5u);
    std::vector<std::pair<int64_t, int64_t>> q(n);
    for (std::size_t i = 0; i < n; ++i) q[i] = centimetres(poly[i]);
    if (signedArea(poly) < 0) std::reverse(q.begin(), q.end());   // read counter-clockwise
    const std::size_t start = static_cast<std::size_t>(std::min_element(q.begin(), q.end()) - q.begin());
    uint32_t h = hashPair(static_cast<uint32_t>(n), 0x071e5u);
    for (std::size_t k = 0; k < n; ++k) {
        const std::pair<int64_t, int64_t>& c = q[(start + k) % n];
        h = hashPair(h, static_cast<uint32_t>(static_cast<uint64_t>(c.first)));
        h = hashPair(h, static_cast<uint32_t>(static_cast<uint64_t>(c.first) >> 32));
        h = hashPair(h, static_cast<uint32_t>(static_cast<uint64_t>(c.second)));
        h = hashPair(h, static_cast<uint32_t>(static_cast<uint64_t>(c.second) >> 32));
    }
    return h;
}

Vec2 centroid(const Poly2& poly) {
    const std::size_t n = poly.size();
    if (n == 0) return {};
    Real a2 = signedArea(poly) * 2.0;     // 2*area
    if (std::abs(a2) < 1e-12) {           // degenerate: vertex mean
        Vec2 m;
        for (const Vec2& p : poly) m += p;
        return m / static_cast<Real>(n);
    }
    Vec2 c;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % n];
        Real w = a.x * b.y - b.x * a.y;
        c += (a + b) * w;
    }
    return c / (3.0 * a2);
}

Real perimeter(const Poly2& poly) {
    const std::size_t n = poly.size();
    if (n < 2) return 0;
    Real sum = 0;
    for (std::size_t i = 0; i < n; ++i)
        sum += distance(poly[i], poly[(i + 1) % n]);
    return sum;
}

void bounds(const Poly2& poly, Vec2& lo, Vec2& hi) {
    if (poly.empty()) { lo = hi = {}; return; }
    lo = hi = poly[0];
    for (const Vec2& p : poly) {
        lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.y);
        hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.y);
    }
}

bool pointInPolygon(const Poly2& poly, const Vec2& p) {
    const std::size_t n = poly.size();
    if (n < 3) return false;
    bool inside = false;
    for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[j];
        bool crosses = ((a.y > p.y) != (b.y > p.y));
        if (crosses) {
            Real xCross = (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x;
            if (p.x < xCross) inside = !inside;
        }
    }
    return inside;
}

Vec2 interiorPoint(const Poly2& poly) {
    const Vec2 c = centroid(poly);
    if (poly.size() < 3 || pointInPolygon(poly, c)) return c;
    // where the boundary crosses the line y = c.y, in order along it: the stretches between pairs are inside
    std::vector<Real> xs;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[j];
        if ((a.y > c.y) != (b.y > c.y)) xs.push_back((b.x - a.x) * (c.y - a.y) / (b.y - a.y) + a.x);
    }
    std::sort(xs.begin(), xs.end());
    Vec2 best = c;
    Real widest = -1;
    for (std::size_t k = 0; k + 1 < xs.size(); k += 2)
        if (xs[k + 1] - xs[k] > widest) {
            widest = xs[k + 1] - xs[k];
            best = Vec2((xs[k] + xs[k + 1]) * 0.5, c.y);
        }
    return best;
}

Poly2 convexHull(const Poly2& points) {
    Poly2 pts = points;
    std::sort(pts.begin(), pts.end(), [](const Vec2& a, const Vec2& b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    pts.erase(std::unique(pts.begin(), pts.end(), [](const Vec2& a, const Vec2& b) {
                  return a.x == b.x && a.y == b.y;
              }),
              pts.end());
    const std::size_t n = pts.size();
    if (n < 3) return pts;

    Poly2 hull(2 * n);
    std::size_t k = 0;
    // Lower hull.
    for (std::size_t i = 0; i < n; ++i) {
        while (k >= 2 && cross(hull[k - 1] - hull[k - 2], pts[i] - hull[k - 2]) <= 0) --k;
        hull[k++] = pts[i];
    }
    // Upper hull.
    const std::size_t lower = k + 1;
    for (std::size_t i = n - 1; i-- > 0;) {
        while (k >= lower && cross(hull[k - 1] - hull[k - 2], pts[i] - hull[k - 2]) <= 0) --k;
        hull[k++] = pts[i];
    }
    hull.resize(k - 1);
    return hull;   // CCW
}

OBB2 orientedBoundingBox(const Poly2& poly) {
    OBB2 obb;
    if (poly.size() < 2) {
        if (!poly.empty()) obb.center = poly[0];
        return obb;
    }
    Poly2 hull = convexHull(poly);
    if (hull.size() < 2) hull = poly;

    Real bestArea = -1;
    const std::size_t n = hull.size();
    for (std::size_t i = 0; i < n; ++i) {
        Vec2 edge = normalize(hull[(i + 1) % n] - hull[i]);
        if (edge.lengthSquared() < 1e-18) continue;
        Vec2 e0 = edge, e1 = perp(edge);
        Real minU = 1e30, maxU = -1e30, minV = 1e30, maxV = -1e30;
        for (const Vec2& p : hull) {
            Real u = dot(p, e0), v = dot(p, e1);
            minU = std::min(minU, u); maxU = std::max(maxU, u);
            minV = std::min(minV, v); maxV = std::max(maxV, v);
        }
        Real a = (maxU - minU) * (maxV - minV);
        if (bestArea < 0 || a < bestArea) {
            bestArea = a;
            Real cu = (minU + maxU) * 0.5, cv = (minV + maxV) * 0.5;
            obb.center = e0 * cu + e1 * cv;
            obb.axis[0] = e0; obb.axis[1] = e1;
            obb.half[0] = (maxU - minU) * 0.5;
            obb.half[1] = (maxV - minV) * 0.5;
        }
    }
    return obb;
}

Poly2 clipHalfPlane(const Poly2& poly, const Vec2& n, Real c) {
    // Keep the side where dot(n, p) <= c (inside).
    Poly2 out;
    const std::size_t count = poly.size();
    if (count == 0) return out;
    auto inside = [&](const Vec2& p) { return dot(n, p) <= c + 1e-12; };
    for (std::size_t i = 0; i < count; ++i) {
        const Vec2& cur = poly[i];
        const Vec2& prv = poly[(i + count - 1) % count];
        bool curIn = inside(cur), prvIn = inside(prv);
        if (curIn != prvIn) {
            Real dPrv = dot(n, prv) - c;
            Real dCur = dot(n, cur) - c;
            Real t = dPrv / (dPrv - dCur);
            out.push_back(lerp(prv, cur, t));
        }
        if (curIn) out.push_back(cur);
    }
    return out;
}

void splitByLine(const Poly2& poly, const Vec2& p, const Vec2& dir,
                 Poly2& left, Poly2& right) {
    Vec2 n = normalize(perp(dir));          // separating-plane normal
    Real c = dot(n, p);
    left = clipHalfPlane(poly, n, c);       // dot(n,·) <= c
    right = clipHalfPlane(poly, -n, -c);    // dot(n,·) >= c
}

Poly2 inset(const Poly2& poly, Real d) {
    const std::size_t n = poly.size();
    if (n < 3 || d <= 0) return poly;
    Poly2 p = poly;
    ensureCCW(p);

    // Each edge i: from p[i] to p[i+1]. For CCW winding the inward normal is the
    // right-hand perpendicular (rotate edge dir by -90°). Offset every edge line
    // inward by d, then intersect consecutive offset lines for the new vertices.
    struct Line { Vec2 pt, dir; };
    std::vector<Line> lines(n);
    for (std::size_t i = 0; i < n; ++i) {
        Vec2 a = p[i], b = p[(i + 1) % n];
        Vec2 dir = normalize(b - a);
        Vec2 inward = {-dir.y, dir.x};      // +90° (left) of edge dir = interior (CCW)
        lines[i] = {a + inward * d, dir};
    }

    Poly2 out(n);
    for (std::size_t i = 0; i < n; ++i) {
        const Line& l0 = lines[(i + n - 1) % n];
        const Line& l1 = lines[i];
        Real denom = cross(l0.dir, l1.dir);
        if (std::abs(denom) < 1e-9) {       // parallel edges: fall back to point
            out[i] = l1.pt;
        } else {
            Real t = cross(l1.pt - l0.pt, l1.dir) / denom;
            out[i] = l0.pt + l0.dir * t;
        }
    }

    // Reject a degenerate inset: collapsed area, flipped winding, or any edge
    // whose direction reversed relative to the original (over-inset past the
    // medial axis — for a square the inner crossover stays CCW, so the area test
    // alone misses it). The caller drops such slivers.
    if (area(out) < 1e-6 || signedArea(out) <= 0) return {};
    for (std::size_t i = 0; i < n; ++i) {
        Vec2 oldDir = p[(i + 1) % n] - p[i];
        Vec2 newDir = out[(i + 1) % n] - out[i];
        if (dot(oldDir, newDir) < 0) return {};
    }
    return out;
}

OBB2 boxInside(const Poly2& poly, const OBB2& box, Real margin) {
    constexpr int N = 24;   // (cells each way)
    const auto at = [&](int i, int j) {
        return box.center + box.axis[0] * (box.half[0] * (Real(2 * i) / N - 1)) + box.axis[1] * (box.half[1] * (Real(2 * j) / N - 1));
    };
    const auto clear = [&](const Vec2& p) {
        if (!pointInPolygon(poly, p)) return false;
        for (std::size_t k = 0; k < poly.size(); ++k) {
            const Vec2 a = poly[k], ab = poly[(k + 1) % poly.size()] - a;
            const Real l2 = ab.lengthSquared();
            const Real t = l2 > 1e-12 ? std::clamp(dot(p - a, ab) / l2, Real(0), Real(1)) : Real(0);
            if ((a + ab * t - p).lengthSquared() < margin * margin) return false;
        }
        return true;
    };
    bool in[N + 1][N + 1];
    bool all = true;
    for (int i = 0; i <= N; ++i)
        for (int j = 0; j <= N; ++j) all = (in[i][j] = clear(at(i, j))) && all;
    if (all) return box;
    // the largest rectangle of cells with all four corners in: for each row, how many good cells run back from it
    int run[N] = {};
    int best = 0, i0 = 0, i1 = 0, j0 = 0, j1 = 0;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) run[j] = in[i][j] && in[i + 1][j] && in[i][j + 1] && in[i + 1][j + 1] ? run[j] + 1 : 0;
        for (int j = 0; j < N; ++j)
            for (int k = j, deep = N; k < N && run[k] > 0; ++k) {
                deep = std::min(deep, run[k]);
                if (deep * (k - j + 1) <= best) continue;
                best = deep * (k - j + 1);
                i0 = i + 1 - deep; i1 = i + 1; j0 = j; j1 = k + 1;
            }
    }
    OBB2 out = box;
    out.center = (at(i0, j0) + at(i1, j1)) * Real(0.5);
    out.half[0] = best > 0 ? box.half[0] * Real(i1 - i0) / N : Real(0);
    out.half[1] = best > 0 ? box.half[1] * Real(j1 - j0) / N : Real(0);
    return out;
}

}  // namespace engine
