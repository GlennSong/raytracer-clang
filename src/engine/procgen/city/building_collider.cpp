#include "building_collider.h"

#include "road_mesh.h"
#include "../../mesh_builder.h"   // triangulate
#include "shape_grammar.h"   // colliderTiers
#include <algorithm>
#include <cmath>

namespace engine {

namespace {
// A flat CAP over a plan (and its holes) at height y, sharing its corners: a roof, a floor, a deck, a roof item's top.
// One-sided as wound; mirrorTriangles makes a collider two-sided.
void planCap(std::vector<Vec3>& V, std::vector<uint32_t>& I, const Poly2& plan, const std::vector<Poly2>& holes, Real y) {
    const uint32_t s = static_cast<uint32_t>(V.size());
    for (const Vec2& q : plan) V.push_back(Vec3(q.x, y, q.y));
    for (const Poly2& hole : holes) for (const Vec2& q : hole) V.push_back(Vec3(q.x, y, q.y));
    for (const std::array<int, 3>& tri : MeshBuilder::triangulate(plan, holes))
        I.insert(I.end(), {s + static_cast<uint32_t>(tri[0]), s + static_cast<uint32_t>(tri[1]), s + static_cast<uint32_t>(tri[2])});
}
// A wall from `a` along `u` for `len`, `y0` to `y1`, with holes in it, any of them above another.
struct WallHole { Real t0, t1, y0, y1; };
template <class Quad>
void wallRound(const Quad& quad, const Vec2& a, const Vec2& u, Real len, Real y0, Real y1, const std::vector<WallHole>& holes) {
    std::vector<Real> ts{0, len};
    for (const WallHole& h : holes)
        for (const Real t : {h.t0, h.t1})
            if (t > 0 && t < len) ts.push_back(t);
    std::sort(ts.begin(), ts.end());
    for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
        if (ts[i + 1] - ts[i] < 1e-6) continue;
        const Real mid = (ts[i] + ts[i + 1]) * 0.5;
        std::vector<std::pair<Real, Real>> open;
        for (const WallHole& h : holes) if (h.t0 < mid && h.t1 > mid) open.push_back({h.y0, h.y1});
        std::sort(open.begin(), open.end());
        Real y = y0;
        for (const std::pair<Real, Real>& o : open) {
            quad(a + u * ts[i], a + u * ts[i + 1], y, std::min(y1, o.first));
            y = std::max(y, o.second);
        }
        quad(a + u * ts[i], a + u * ts[i + 1], y, y1);
    }
}
}  // namespace

void appendBuildingPrism(std::vector<Vec3>& V, std::vector<uint32_t>& I,
                         const Poly2& plan, Real base, Real top, Real floorY,
                         const std::vector<DoorSpec>& doors, Real plinth,
                         const std::vector<Poly2>& roofHoles, const std::vector<WallCut>* cuts) {
    if (plan.size() < 3) return;
    const std::size_t n = plan.size();
    auto quad = [&](const Vec2& a, const Vec2& b, Real y0, Real y1) {
        if (y1 - y0 < 1e-4) return;
        const uint32_t s = static_cast<uint32_t>(V.size());
        V.push_back(Vec3(a.x, y0, a.y));
        V.push_back(Vec3(b.x, y0, b.y));
        V.push_back(Vec3(b.x, y1, b.y));
        V.push_back(Vec3(a.x, y1, a.y));
        I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
    };
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2 a = plan[i], b = plan[(i + 1) % n];
        const Vec2 d = b - a;
        const Real len = d.length();
        if (len < 1e-4) continue;
        const Vec2 u = d * (1.0 / len);
        // Doors on this edge: the foot's nearest projection within 0.3 m -- and the LINK DOORWAYS above the ground
        // (cells.h, ADR-0179), each a hole from its storey's floor (`sill`) to its head.
        std::vector<WallHole> spans;
        for (const DoorSpec& ds : doors) {
            const Real t = dot(ds.foot - a, u);
            if (t < -0.3 || t > len + 0.3) continue;
            const Vec2 q = a + u * std::max(Real(0), std::min(len, t));
            if ((q - ds.foot).length() > 0.3) continue;
            const Real hw = std::max(Real(0.4), ds.width * 0.5);
            spans.push_back({std::max(Real(0), t - hw),
                             std::min(len, t + hw), floorY,
                             floorY + std::max(Real(2.0), ds.height)});
        }
        if (cuts)
            for (const WallCut& c : *cuts) {
                if (c.edge != i || c.y1 <= base || c.y0 >= top - 0.5) continue;
                const Real t0 = dot(c.a - a, u), t1 = dot(c.b - a, u);
                spans.push_back({std::max(Real(0), std::min(t0, t1)), std::min(len, std::max(t0, t1)),
                                 std::max(base, c.y0), std::min(top, c.y1)});
            }
        wallRound(quad, a, u, len, base, top, spans);
    }
    // Roof cap (as before) and the FLOOR CAP (the missing collider: the
    // drawn Ground slab had no physics, so anything inside stood on the
    // terrain pad 0.5 m below the floor it could see).
    // The roof cap keeps its holes (the stairs rise through them); the floor cap is whole.
    planCap(V, I, plan, roofHoles, top);
    planCap(V, I, plan, {}, floorY);
    // Threshold step outside each door (tall plinths only).
    if (plinth > 0.3) {
        for (const DoorSpec& ds : doors) {
            const Vec2 out = ds.normal;
            const Vec2 t(-out.y, out.x);
            const Real hw = std::max(Real(0.5), ds.width * 0.5 + 0.1);
            const Real stepY = floorY - plinth * 0.5;
            const Vec2 c = ds.foot;
            const Vec2 corners[4] = {c - t * hw, c + t * hw,
                                     c + t * hw + out * 0.6,
                                     c - t * hw + out * 0.6};
            const uint32_t s = static_cast<uint32_t>(V.size());
            for (const Vec2& p2 : corners)
                V.push_back(Vec3(p2.x, stepY, p2.y));
            I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
            for (int k = 0; k < 4; ++k)  // riser skirt, solid from the side
                quad(corners[k], corners[(k + 1) % 4], stepY - plinth, stepY);
        }
    }
}

std::vector<WallCut> balconyCuts(const Poly2& walls, const std::vector<BalconyDoor>& doors) {
    std::vector<WallCut> cuts;
    for (const BalconyDoor& d : doors)
        for (std::size_t e = 0; e < walls.size(); ++e) {
            const Vec2 a = walls[e], w = walls[(e + 1) % walls.size()] - a;
            const Real len = w.length();
            if (len < 1e-6) continue;
            const Vec2 u = w * (1.0 / len), m = (d.a + d.b) * 0.5 - a;
            if (std::fabs(dot(m, d.n)) > 0.05 || std::fabs(dot(u, d.n)) > 0.01 || dot(m, u) < 0 || dot(m, u) > len) continue;
            cuts.push_back(d.cut());
            cuts.back().edge = e;
            break;
        }
    return cuts;
}

bool appendBuildingTiers(std::vector<Vec3>& V, std::vector<uint32_t>& I, const Poly2& plan,
                         const BuildingParams& params, Real baseY, Real groundY,
                         const std::vector<DoorSpec>& doors, const std::vector<Poly2>& deckHoles,
                         const std::vector<Poly2>& roofHoles) {
    const std::vector<ColliderTier> tiers = colliderTiers(plan, params);
    if (tiers.empty() || plan.size() < 3) return false;
    auto quad = [&](const Vec2& a, const Vec2& b, Real y0, Real y1) {
        if (y1 - y0 < 1e-4 || (b - a).lengthSquared() < 1e-8) return;
        const uint32_t s = static_cast<uint32_t>(V.size());
        V.push_back(Vec3(a.x, y0, a.y));
        V.push_back(Vec3(b.x, y0, b.y));
        V.push_back(Vec3(b.x, y1, b.y));
        V.push_back(Vec3(a.x, y1, a.y));
        I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
    };
    // the cuts in one tier's walls: its links and wide openings, and the balcony doors that stand on one of its edges
    const std::vector<BalconyDoor> balconies = balconyDoors(plan, params, baseY);
    auto cutsOf = [&](const Poly2& tier) {
        std::vector<WallCut> cuts = wallCuts(tier, params, baseY);
        for (const WallCut& c : balconyCuts(tier, balconies)) cuts.push_back(c);
        return cuts;
    };
    for (std::size_t t = 0; t < tiers.size(); ++t) {
        const ColliderTier& ct = tiers[t];
        const bool last = t + 1 == tiers.size();
        const std::vector<Poly2>& holes = last ? roofHoles : deckHoles;
        if (ct.plan.size() < 3) continue;
        if (t == 0) {
            // The ground tier: the prism as before -- door notches, floor cap, threshold steps -- capped at ITS deck;
            // the link doorways on it (a one-tier tower's bridge door) cut like the doors, at their storey.
            const std::vector<WallCut> cuts0 = cutsOf(ct.plan);
            appendBuildingPrism(V, I, ct.plan, baseY - 0.5, baseY + ct.y1, baseY + 0.05, doors,
                                baseY - groundY, holes, cuts0.empty() ? nullptr : &cuts0);
        } else {
            // An upper tier: plain walls from the deck below to its own, and its cap (none where the storey above
            // continues the tier on a turned outline: the walls meet the next walls, mass_stack.h) -- RULED up to the
            // next outline where it has the same corners, as the glass is.
            const bool ruled = !ct.deck && !last && tiers[t + 1].plan.size() == ct.plan.size();
            // THE CUTS (shape_grammar.h wallCuts; ADR-0179 link doorways, ADR-0180 wide openings) on an edge within
            // this tier: the wall in pieces round each -- either side full height, the sill below it, the header over.
            const std::vector<WallCut> cuts = ruled ? std::vector<WallCut>{} : cutsOf(ct.plan);
            for (std::size_t i = 0; i < ct.plan.size(); ++i) {
                if (!ruled) {
                    const Vec2 a = ct.plan[i], b = ct.plan[(i + 1) % ct.plan.size()];
                    const Real y0 = baseY + ct.y0, y1 = baseY + ct.y1;
                    const Vec2 d = b - a;
                    const Real len = d.length();
                    if (len < 1e-6) continue;
                    const Vec2 u = d * (1.0 / len);
                    std::vector<WallHole> spans;
                    for (const WallCut& c : cuts) {
                        if (c.edge != i || c.y1 <= y0 || c.y0 >= y1) continue;
                        const Real t0 = dot(c.a - a, u), t1 = dot(c.b - a, u);
                        spans.push_back({std::max(Real(0), std::min(t0, t1)), std::min(len, std::max(t0, t1)), std::max(y0, c.y0), std::min(y1, c.y1)});
                    }
                    wallRound(quad, a, u, len, y0, y1, spans);
                    continue;
                }
                const Poly2& up = tiers[t + 1].plan;
                const Vec2 a = ct.plan[i], b = ct.plan[(i + 1) % ct.plan.size()], c = up[(i + 1) % up.size()], d = up[i];
                const uint32_t s = static_cast<uint32_t>(V.size());
                V.push_back(Vec3(a.x, baseY + ct.y0, a.y));
                V.push_back(Vec3(b.x, baseY + ct.y0, b.y));
                V.push_back(Vec3(c.x, baseY + ct.y1, c.y));
                V.push_back(Vec3(d.x, baseY + ct.y1, d.y));
                I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
            }
            if (!ct.deck) continue;
            planCap(V, I, ct.plan, holes, baseY + ct.y1);
        }
        // The parapet on the deck: a ring a walker meets at the edge (mirrorTriangles makes it two-sided) -- in
        // metre pieces, the ones under an overhanging tier above left out (they would wall its room).
        if (ct.parapet > 0)
            for (std::size_t i = 0; i < ct.plan.size(); ++i) {
                const Vec2 a = ct.plan[i], b = ct.plan[(i + 1) % ct.plan.size()];
                if (last) { quad(a, b, baseY + ct.y1, baseY + ct.y1 + ct.parapet); continue; }
                const Poly2& above = tiers[t + 1].plan;
                const int n = std::max(1, static_cast<int>(std::ceil((b - a).length())));
                for (int k = 0; k < n; ++k) {
                    const Vec2 p0 = a + (b - a) * (static_cast<Real>(k) / n), p1 = a + (b - a) * (static_cast<Real>(k + 1) / n);
                    if (above.size() >= 3 && pointInPolygon(above, (p0 + p1) * 0.5)) continue;
                    quad(p0, p1, baseY + ct.y1, baseY + ct.y1 + ct.parapet);
                }
            }
    }
    return true;
}

void appendRoofItems(std::vector<Vec3>& V, std::vector<uint32_t>& I, const std::vector<RoofItem>& items) {
    auto quad = [&](const Vec2& a, const Vec2& b, Real y0, Real y1) {
        if (y1 - y0 < 1e-4 || (b - a).lengthSquared() < 1e-8) return;
        const uint32_t s = static_cast<uint32_t>(V.size());
        V.push_back(Vec3(a.x, y0, a.y));
        V.push_back(Vec3(b.x, y0, b.y));
        V.push_back(Vec3(b.x, y1, b.y));
        V.push_back(Vec3(a.x, y1, a.y));
        I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
    };
    for (const RoofItem& ri : items) {
        if (ri.footprint.size() < 3 || ri.h <= 0) continue;
        const Real y1 = ri.y0 + ri.h;
        if (ri.kind == RoofItem::Kind::Ramp && ri.footprint.size() == 4) {
            // the slope from the foot edge on the deck to the top edge on the pad: the way up
            const Vec2 &A = ri.footprint[0], &B = ri.footprint[1], &Cc = ri.footprint[2], &D = ri.footprint[3];
            const uint32_t s = static_cast<uint32_t>(V.size());
            V.push_back(Vec3(A.x, ri.y0, A.y)); V.push_back(Vec3(B.x, ri.y0, B.y));
            V.push_back(Vec3(Cc.x, y1, Cc.y)); V.push_back(Vec3(D.x, y1, D.y));
            I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});
            continue;
        }
        if (ri.kind == RoofItem::Kind::Sloped && ri.footprint.size() == 4) {
            // the glass slope itself, rising from its first edge on the deck to its third edge `h` up, the tall
            // back face under that edge, and the two triangular flanks: the deck beneath stays floor
            const Vec2 &A = ri.footprint[0], &B = ri.footprint[1], &Cc = ri.footprint[2], &D = ri.footprint[3];
            const uint32_t s = static_cast<uint32_t>(V.size());
            V.push_back(Vec3(A.x, ri.y0, A.y)); V.push_back(Vec3(B.x, ri.y0, B.y));
            V.push_back(Vec3(Cc.x, y1, Cc.y)); V.push_back(Vec3(D.x, y1, D.y));
            V.push_back(Vec3(Cc.x, ri.y0, Cc.y)); V.push_back(Vec3(D.x, ri.y0, D.y));
            I.insert(I.end(), {s, s + 1, s + 2, s, s + 2, s + 3});           // the slope
            I.insert(I.end(), {s + 4, s + 5, s + 3, s + 4, s + 3, s + 2});   // the back face
            I.insert(I.end(), {s + 1, s + 4, s + 2});                        // the flanks
            I.insert(I.end(), {s + 5, s, s + 3});
            continue;
        }
        for (std::size_t i = 0; i < ri.footprint.size(); ++i)
            quad(ri.footprint[i], ri.footprint[(i + 1) % ri.footprint.size()], ri.y0, y1);
        if (ri.kind == RoofItem::Kind::Screen || ri.kind == RoofItem::Kind::Frame || ri.kind == RoofItem::Kind::BridgeWall) continue;   // a ring, open above
        planCap(V, I, ri.footprint, {}, y1);
    }
}

void mirrorTriangles(std::vector<uint32_t>& I) {
    const std::size_t oneSided = I.size();
    I.reserve(oneSided * 2);
    for (std::size_t i = 0; i + 2 < oneSided; i += 3) {
        I.push_back(I[i]);
        I.push_back(I[i + 2]);
        I.push_back(I[i + 1]);
    }
}

}  // namespace engine
