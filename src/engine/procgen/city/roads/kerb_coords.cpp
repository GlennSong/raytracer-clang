#include "engine/procgen/city/roads/kerb_coords.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>
#include <unordered_map>

namespace engine::roads {

namespace {

constexpr double kNoLength = 1e-6;   // metres: a loop or a piece of kerb this short has no direction

struct OnKerb {
    double in = 0, along = 0;   // metres from the kerb, and along its loop (stretched: whole slabs)
    double length = 0;          // the loop's own length, so stretched
    int loop = -1;              // -1: no kerb within reach
    Vec2 dir;                   // the kerb's heading there, `along` metres a metre
};

// `a` as the turn of its loop nearest `near`
double unwrapped(double a, double near, double length) {
    return length > 0 ? a + length * std::round((near - a) / length) : a;
}

class KerbLines {
public:
    KerbLines(const std::vector<Poly2>& loops, double reach, const Vec2& lo, const Vec2& hi) : reach_(reach) {
        for (std::size_t li = 0; li < loops.size(); ++li) {
            const Poly2& p = loops[li];
            double length = 0;
            for (std::size_t i = 0; i < p.size(); ++i) length += (p[(i + 1) % p.size()] - p[i]).length();
            if (length < kNoLength) continue;
            const double stretch = std::max(1.0, std::round(length / kWalkSlab)) * kWalkSlab / length;
            double s = 0;
            for (std::size_t i = 0; i < p.size(); ++i) {
                const Vec2 a = p[i], b = p[(i + 1) % p.size()];
                const double len = (b - a).length();
                if (len < kNoLength) continue;
                const double x0 = std::min(a.x, b.x) - reach, x1 = std::max(a.x, b.x) + reach;
                const double y0 = std::min(a.y, b.y) - reach, y1 = std::max(a.y, b.y) + reach;
                if (x1 >= lo.x && x0 <= hi.x && y1 >= lo.y && y0 <= hi.y) {
                    const uint32_t id = static_cast<uint32_t>(pieces_.size());
                    pieces_.push_back({a, b, s, stretch, length * stretch, static_cast<int>(li)});
                    for (int cx = cell(std::max(x0, lo.x)); cx <= cell(std::min(x1, hi.x)); ++cx)
                        for (int cy = cell(std::max(y0, lo.y)); cy <= cell(std::min(y1, hi.y)); ++cy) grid_[key(cx, cy)].push_back(id);
                }
                s += len * stretch;
            }
        }
    }

    OnKerb at(const Vec2& q) const {
        OnKerb best;
        const auto it = grid_.find(key(cell(q.x), cell(q.y)));
        if (it == grid_.end()) return best;
        double best2 = reach_ * reach_;
        for (const uint32_t id : it->second) {
            const Piece& p = pieces_[id];
            const Vec2 d = p.b - p.a;
            const double len2 = d.x * d.x + d.y * d.y;
            const double t = std::clamp(((q.x - p.a.x) * d.x + (q.y - p.a.y) * d.y) / len2, 0.0, 1.0);
            const Vec2 off = q - (p.a + d * t);
            const double off2 = off.x * off.x + off.y * off.y;
            if (off2 >= best2) continue;
            best2 = off2;
            const double len = std::sqrt(len2);
            best.in = std::sqrt(off2);
            best.along = p.s + t * len * p.stretch;
            best.length = p.length;
            best.loop = p.loop;
            best.dir = d * (p.stretch / len);
        }
        return best;
    }

private:
    struct Piece { Vec2 a, b; double s, stretch, length; int loop; };
    static int cell(double x) { return static_cast<int>(std::floor(x / 8.0)); }
    static int64_t key(int x, int y) { return (static_cast<int64_t>(x) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(y)); }
    double reach_;
    std::vector<Piece> pieces_;
    std::unordered_map<int64_t, std::vector<uint32_t>> grid_;
};

Vec2 plan(const Vec3& p) { return Vec2(p.x, p.z); }

Vertex middle(const Vertex& a, const Vertex& b) {
    Vertex m = a;
    m.position = (a.position + b.position) * Real(0.5);
    m.color = (a.color + b.color) * Real(0.5);
    return m;
}

class Layer {
public:
    Layer(const KerbLines& kerbs, RenderMesh& out, bool street) : kerbs_(kerbs), out_(out), street_(street) {}

    void triangle(const Vertex& a, const Vertex& b, const Vertex& c, int depth) {
        // which edges bend: asked of the edge alone, so the triangle on its other side answers the same (no cracks)
        const bool ab = depth < kMaxCuts && bends(a, b), bc = depth < kMaxCuts && bends(b, c), ca = depth < kMaxCuts && bends(c, a);
        const int n = int(ab) + int(bc) + int(ca);
        if (n == 0) { emit(a, b, c); return; }
        const Vertex mab = middle(a, b), mbc = middle(b, c), mca = middle(c, a);
        ++depth;
        if (n == 3) {
            triangle(a, mab, mca, depth); triangle(mab, b, mbc, depth); triangle(mca, mbc, c, depth); triangle(mab, mbc, mca, depth);
        } else if (n == 1) {
            if (ab) { triangle(a, mab, c, depth); triangle(mab, b, c, depth); }
            else if (bc) { triangle(b, mbc, a, depth); triangle(mbc, c, a, depth); }
            else { triangle(c, mca, b, depth); triangle(mca, a, b, depth); }
        } else if (!ab) {
            triangle(c, mca, mbc, depth); triangle(mca, a, mbc, depth); triangle(a, b, mbc, depth);
        } else if (!bc) {
            triangle(a, mab, mca, depth); triangle(mab, b, mca, depth); triangle(b, c, mca, depth);
        } else {
            triangle(b, mbc, mab, depth); triangle(mbc, c, mab, depth); triangle(c, a, mab, depth);
        }
    }

    // a corner whose coordinates are given: the triangle has no kerb
    void plain(const Vertex& v, float u, float along) { out_.indices.push_back(vertex(v, u, along)); }

private:
    static constexpr int kMaxCuts = 9;
    static double midStreet(const OnKerb& k) { return k.loop < 0 ? kMidStreet : k.in; }

    bool bends(const Vertex& a, const Vertex& b) const {
        const Vec2 pa = plan(a.position), pb = plan(b.position);
        if ((pb - pa).length() < (street_ ? 2.0 : 0.5)) return false;
        if (street_) {   // (the wear is broad: its distance alone, to a quarter metre)
            const double ua = midStreet(kerbs_.at(pa)), ub = midStreet(kerbs_.at(pb));
            for (const double t : {0.25, 0.5, 0.75})
                if (std::fabs(ua + (ub - ua) * t - midStreet(kerbs_.at(pa + (pb - pa) * t))) > 0.25) return true;
            return false;
        }
        const OnKerb ka = kerbs_.at(pa), kb = kerbs_.at(pb);
        // asked at the quarters too: an edge from one bend to the next can be right at its middle by chance
        for (const double t : {0.25, 0.5, 0.75}) {
            const OnKerb km = kerbs_.at(pa + (pb - pa) * t);
            if (ka.loop != km.loop || kb.loop != km.loop) return true;
            if (km.loop < 0) continue;
            if (std::fabs(ka.in + (kb.in - ka.in) * t - km.in) > 0.02) return true;
            const double sa = unwrapped(ka.along, km.along, km.length), sb = unwrapped(kb.along, km.along, km.length);
            if (std::fabs(sa + (sb - sa) * t - km.along) > 0.04) return true;
        }
        return false;
    }

    void emit(const Vertex& a, const Vertex& b, const Vertex& c) {
        const Vec2 mid = (plan(a.position) + plan(b.position) + plan(c.position)) / 3.0;
        const OnKerb km = kerbs_.at(mid);
        for (const Vertex* v : {&a, &b, &c}) {
            const Vec2 p = plan(v->position);
            if (km.loop < 0 && street_) { plain(*v, static_cast<float>(midStreet(kerbs_.at(p))), 0.0f); continue; }
            if (km.loop < 0) { plain(*v, static_cast<float>(1000 * kNoKerb + p.x), static_cast<float>(p.y)); continue; }
            // a corner that belongs to another stretch of kerb (across a sharp corner's diagonal) carries on this one's line
            const OnKerb kv = kerbs_.at(p);
            const Vec2 off = p - mid;
            double along = kv.loop == km.loop ? unwrapped(kv.along, km.along, km.length) : 1e30;
            if (std::fabs(along - km.along) > 1.5 * off.length() + 0.3) along = km.along + off.x * km.dir.x + off.y * km.dir.y;
            plain(*v, static_cast<float>(street_ ? midStreet(kv) : kv.loop < 0 ? km.in : kv.in), static_cast<float>(along));
        }
    }

    uint32_t vertex(const Vertex& v, float u, float along) {
        const auto key = std::make_tuple(v.position.x, v.position.y, v.position.z, v.normal.y, u, along);
        const auto [it, fresh] = shared_.try_emplace(key, static_cast<uint32_t>(out_.vertices.size()));
        if (fresh) {
            out_.vertices.push_back(v);
            out_.vertices.back().u = u;
            out_.vertices.back().v = along;
        }
        return it->second;
    }

    const KerbLines& kerbs_;
    RenderMesh& out_;
    const bool street_;
    std::map<std::tuple<Real, Real, Real, Real, float, float>, uint32_t> shared_;
};

}  // namespace

static void lay(RenderMesh& mesh, const std::vector<Poly2>& kerbs, double reach, bool street) {
    if (mesh.vertices.empty()) return;
    Vec2 lo = plan(mesh.vertices[0].position), hi = lo;
    for (const Vertex& v : mesh.vertices) {
        const Vec2 p = plan(v.position);
        lo = Vec2(std::min(lo.x, p.x), std::min(lo.y, p.y));
        hi = Vec2(std::max(hi.x, p.x), std::max(hi.y, p.y));
    }
    const KerbLines lines(kerbs, reach, lo, hi);
    const std::vector<Vertex> from = std::move(mesh.vertices);
    const std::vector<uint32_t> tris = std::move(mesh.indices);
    mesh.vertices.clear();
    mesh.indices.clear();
    Layer layer(lines, mesh, street);
    for (std::size_t t = 0; t + 2 < tris.size(); t += 3) {
        const std::array<const Vertex*, 3> v{&from[tris[t]], &from[tris[t + 1]], &from[tris[t + 2]]};
        if (street) { layer.triangle(*v[0], *v[1], *v[2], 0); continue; }
        const bool flat = v[0]->normal.y > 0.9 && v[1]->normal.y > 0.9 && v[2]->normal.y > 0.9;
        // a footpath's deck came with its own lane's coordinates (deck_mesh.cpp): it keeps them, past any kerb's reach
        bool own = false;
        for (const Vertex* p : v) own = own || p->u != 0.0f || p->v != 0.0f;
        if (!flat) for (const Vertex* p : v) layer.plain(*p, static_cast<float>(kNoKerb + 0.5 * kWalkSlab), static_cast<float>(0.5 * kWalkSlab));
        else if (own) for (const Vertex* p : v) layer.plain(*p, static_cast<float>(kNoKerb + p->u), p->v);
        else layer.triangle(*v[0], *v[1], *v[2], 0);
    }
}

void layKerbCoords(RenderMesh& sidewalk, const std::vector<Poly2>& kerbs, double reach) { lay(sidewalk, kerbs, reach, false); }
void layStreetCoords(RenderMesh& asphalt, const std::vector<Poly2>& kerbs) { lay(asphalt, kerbs, kMidStreet, true); }

}  // namespace engine::roads
