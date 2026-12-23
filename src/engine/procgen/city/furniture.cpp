#include "furniture.h"
#include "../../../hash.h"   // lowbias32
#include "../../../proc_rng.h"
#include "trades.h"
#include "floor_zones.h"   // RoomFinish: a room's own fit-out
#include "../furniture_library.h"   // descriptions: anchors to dress, clearances to keep (M3)
#include "../furniture_kit.h"
#include "../../mesh_builder.h"
#include <map>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace engine {

namespace {


// THE ROOM FRAME: origin at rect[0], u along rect[0]->rect[1] (the ring room's window wall), v toward rect[3].
struct RoomFrame {
    Vec2 o, u, v;     // unit axes
    Real W = 0, D = 0;
    Vec2 world(Real a, Real b) const { return o + u * a + v * b; }
    Vec2 local(const Vec2& p) const { const Vec2 d = p - o; return Vec2(dot(d, u), dot(d, v)); }
    Vec2 worldDir(Real a, Real b) const { return u * a + v * b; }
};

struct Box2 { Real a0, b0, a1, b1; };   // a local rectangle in the room frame
bool overlaps(const Box2& x, const Box2& y, Real gap) {
    return x.a0 < y.a1 + gap && y.a0 < x.a1 + gap && x.b0 < y.b1 + gap && y.b0 < x.b1 + gap;
}

// A spot against a wall: `side` 0 the v = 0 wall, 1 the u = W wall, 2 the v = D wall, 3 the u = 0 wall; `t` the
// footprint's left end along that wall (seen from inside the room), `w` x `d` its size (along the wall x out).
struct Placement {
    const RoomFrame* f = nullptr;
    int side = 0;
    Real t = 0, w = 0, d = 0;
    Real off = 0;   // side 0 only: how far out from the wall the footprint starts (an open-plan grid's row)
    Vec2 roomAt(Real x, Real z) const {   // footprint point (x along the wall, z out from it) -> room coords
        switch (side) {
            case 0: return Vec2(t + x, off + z);
            case 1: return Vec2(f->W - z, t + x);
            case 2: return Vec2(f->W - (t + x), f->D - z);
            default: return Vec2(z, f->D - (t + x));
        }
    }
    Box2 footprint() const {
        const Vec2 a = roomAt(0, 0), b = roomAt(w, d);
        return {std::min(a.x, b.x), std::min(a.y, b.y), std::max(a.x, b.x), std::max(a.y, b.y)};
    }
};

}  // namespace

void appendPieceCollision(const PlacedPiece& pp, RenderMesh& collider) {
    const FurniturePiece& kit = furniturePiece(static_cast<Piece>(pp.piece), pp.variant);
    if (!kit.solid) return;
    auto q = [&](const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3) {
        MeshBuilder::emitTri(collider, p0, p1, p2, normalize(cross(p1 - p0, p2 - p0)), Vec3(1, 1, 1));
        MeshBuilder::emitTri(collider, p0, p2, p3, normalize(cross(p2 - p0, p3 - p0)), Vec3(1, 1, 1));
    };
    // a box x0..x1 by z0..z1 (piece space), from ya to yb over the piece's foot: its four sides and its top
    auto block = [&](Real x0, Real x1, Real z0, Real z1, Real ya, Real yb) {
        const Vec2 c[4] = {Vec2(x0, z0), Vec2(x1, z0), Vec2(x1, z1), Vec2(x0, z1)};
        auto V = [&](int i, Real y) { return pp.xform.transformPoint(Vec3(c[i].x, y, c[i].y)); };
        q(V(0, ya), V(1, ya), V(1, yb), V(0, yb)); q(V(1, ya), V(2, ya), V(2, yb), V(1, yb));
        q(V(2, ya), V(3, ya), V(3, yb), V(2, yb)); q(V(3, ya), V(0, ya), V(0, yb), V(3, yb));
        q(V(0, yb), V(1, yb), V(2, yb), V(3, yb));
    };
    if (!kit.colliders.empty()) {   // the parts that block (a cubicle's panels, a table's top)
        for (const auto& b : kit.colliders)
            block(b[0].x - b[1].x * 0.5, b[0].x + b[1].x * 0.5, b[0].z - b[1].z * 0.5, b[0].z + b[1].z * 0.5,
                  std::max(Real(0), b[0].y - b[1].y * 0.5), b[0].y + b[1].y * 0.5);
        return;
    }
    // The footprint box, the piece's height.
    const Real hw = kit.size.x * 0.5;
    block(-hw, hw, 0, kit.size.z, 0, kit.colliderH > 0 ? kit.colliderH : kit.size.y);
}

namespace {

struct Furnisher {
    std::vector<PlacedPiece>& out;
    RenderMesh* collider;
    RoomFrame f;
    Real y0;
    uint32_t variant;
    std::vector<Box2> taken;   // door swings and placed footprints
    std::vector<Box2> doorways;   // the door swings alone (a picture keeps clear of them)
    std::vector<Box2> tall;       // footprints of pieces that stand up the wall (no picture over them)
    // THE ROOM'S REAL WALLS, per side, in that side's own coordinate (the Placement t): the stretches an interior
    // wall actually runs along, and its doorways. A picture hangs only on a wall (Glenn, 2026-10-03: "they need to
    // be hung in places on the wall that have room. Some ... were hung in doorways or over windows"): the window wall
    // is the facade, not a partition, and an open plan's side has no wall at all.
    std::vector<std::pair<Real, Real>> wallSpan[4], doorGap[4];
    // THE OUTSIDE WALLS' WINDOWS, per side in the same t: a span and its sill (RoomPlan::openings). Their doors are
    // floor kept clear, in `taken` and `doorways`.
    // `zone`: the strip of floor in front of the glass, where a tall piece would stand in its way.
    struct Window { Real t0, t1, sill; Box2 zone; };
    std::vector<Window> windows[4];

    // Side `sd`'s line (within `tol`) and its t coordinate (left end seen from inside), as Placement::roomAt lays it.
    bool onSide(int sd, const Vec2& q, Real tol) const {
        switch (sd) {
            case 0: return std::fabs(q.y) < tol;
            case 1: return std::fabs(q.x - f.W) < tol;
            case 2: return std::fabs(q.y - f.D) < tol;
            default: return std::fabs(q.x) < tol;
        }
    }
    Real tOf(int sd, const Vec2& q) const {
        switch (sd) {
            case 0: return q.x;
            case 1: return q.y;
            case 2: return f.W - q.x;
            default: return f.D - q.y;
        }
    }
    Real sideLen(int sd) const { return (sd == 0 || sd == 2) ? f.W : f.D; }

    // THE DOORS AND WINDOWS of the outside walls this room stands against. A door keeps the floor clear in front of
    // it, a way in kEntryDepth deep and a little wider than the leaf -- nothing stands in the street door or a shop's
    // door; a window is remembered for what may stand before it (blocksWindow) and what may hang over it (hang).
    void learnOpenings(const std::vector<WallOpening>& ops) {
        constexpr Real kEntryDepth = 1.6, kEntrySide = 0.3, kGlassZone = 0.35;
        // A room's side lies on the wall's inner face (the opening is put there) -- or, a shop's, on its outer face,
        // the wall's thickness out: the strips below reach in from the opening, wherever the side is.
        const Real tol = 0.9;
        for (const WallOpening& o : ops) {
            const Vec2 a = f.local(o.a), b = f.local(o.b);
            for (int sd = 0; sd < 4; ++sd) {
                if (!onSide(sd, a, tol) || !onSide(sd, b, tol)) continue;
                const Real t0 = std::max(Real(0), std::min(tOf(sd, a), tOf(sd, b)));
                const Real t1 = std::min(sideLen(sd), std::max(tOf(sd, a), tOf(sd, b)));
                if (t1 - t0 < 0.05) continue;
                const Vec2 m = (a + b) * 0.5;   // how far in from the side the opening's face is
                const Real in = std::max(Real(0), sd == 0 ? m.y : sd == 1 ? f.W - m.x : sd == 2 ? f.D - m.y : m.x);
                if (o.door) {
                    const Placement way{&f, sd, t0 - kEntrySide, t1 - t0 + 2 * kEntrySide, in + kEntryDepth};
                    taken.push_back(way.footprint());
                    doorways.push_back(taken.back());
                } else {
                    windows[sd].push_back({t0, t1, o.sill, Placement{&f, sd, t0, t1 - t0, in + kGlassZone}.footprint()});
                }
            }
        }
    }
    // Does a piece `top` metres tall on footprint `fp` stand in front of a window -- backed onto it, or against the
    // wall beside it with its side across the glass? Low furniture -- a desk, a sofa, a bed's headboard, a sink -- may
    // sit under one (Glenn: "a desk or sofa could be placed by the window"): it may rise 0.3 m past the sill, and a
    // floor-to-ceiling pane counts as a 0.9 m sill. A TV, a wardrobe, a bookcase, a cupboard may not.
    bool blocksWindow(const Box2& fp, Real top) const {
        if (top <= 0) return false;
        for (const auto& side : windows)
            for (const Window& w : side)
                if (overlaps(fp, w.zone, -0.02) && top > std::max(w.sill, Real(0.9)) + 0.3) return true;
        return false;
    }
    bool overWindow(int sd, Real t0, Real t1) const {
        for (const Window& w : windows[sd]) if (w.t0 < t1 && t0 < w.t1) return true;
        return false;
    }
    Real heightOf(Piece pc) const { return pc == Piece::Count ? 0 : furniturePiece(pc, variant).size.y; }

    void learnWalls(const std::vector<RoomWall>& walls) {
        const Real tol = 0.25;
        for (const RoomWall& w : walls) {
            const Vec2 a = f.local(w.a), b = f.local(w.b);
            for (int sd = 0; sd < 4; ++sd) {
                if (!onSide(sd, a, tol) || !onSide(sd, b, tol)) continue;
                const Real ta = tOf(sd, a), tb = tOf(sd, b);
                wallSpan[sd].push_back({std::min(ta, tb), std::max(ta, tb)});
                if (w.doorAt >= 0) {
                    const Real td = ta + (tb - ta) * w.doorAt;
                    doorGap[sd].push_back({td - kRoomDoorW * 0.5 - 0.25, td + kRoomDoorW * 0.5 + 0.25});
                }
            }
        }
    }
    // Is [t0, t1] on side `sd` solid wall, clear of every doorway?
    bool onWall(int sd, Real t0, Real t1) const {
        bool covered = false;
        for (const auto& sp : wallSpan[sd]) covered = covered || (sp.first <= t0 + 1e-6 && sp.second >= t1 - 1e-6);
        if (!covered) return false;
        for (const auto& g : doorGap[sd]) if (g.first < t1 && t0 < g.second) return false;
        return true;
    }

    // A kit piece in the footprint's frame: its centre `x` along the wall, `z` out, turned to face +z (into the
    // room) or, with `facing` false, back toward the wall (a chair at its desk).
    void put(const Placement& p, Piece pc, Real x, Real z, bool facing = true, Real yOff = 0) {
        const Vec2 a = f.world(p.roomAt(x, z).x, p.roomAt(x, z).y);
        const Vec2 ax = f.world(p.roomAt(x + 1, z).x, p.roomAt(x + 1, z).y) - a;
        const Vec2 az = f.world(p.roomAt(x, z + 1).x, p.roomAt(x, z + 1).y) - a;
        Vec3 X(ax.x, 0, ax.y), Z(az.x, 0, az.y);
        if (!facing) { X = X * -1.0; Z = Z * -1.0; }
        // Right-handed: a mirrored frame would turn the piece inside out.
        if (dot(cross(X, Vec3(0, 1, 0)), Z) < 0) X = X * -1.0;
        PlacedPiece pp;
        pp.piece = static_cast<uint8_t>(pc);
        pp.variant = variant;
        if (const FurnitureAsset* fa = FurnitureLibrary::global().find(pc); fa && fa->variety > 0) {
            const uint32_t h = static_cast<uint32_t>(std::lround(a.x * 13.0)) * 73856093u ^
                               static_cast<uint32_t>(std::lround(a.y * 13.0)) * 19349663u;
            pp.variant = (variant & 31u) | ((lowbias32(h) % static_cast<uint32_t>(fa->variety)) << 5);
        }
        Mat4& M = pp.xform;
        M.m[0][0] = X.x; M.m[1][0] = 0; M.m[2][0] = X.z;
        M.m[0][1] = 0;   M.m[1][1] = 1; M.m[2][1] = 0;
        M.m[0][2] = Z.x; M.m[1][2] = 0; M.m[2][2] = Z.z;
        M.m[0][3] = a.x; M.m[1][3] = y0 + yOff; M.m[2][3] = a.y;
        out.push_back(pp);
        dress(pc, M);
        if (collider) appendPieceCollision(pp, *collider);
    }

    // THE DRESSING (the furniture library, M3): every anchor the placed piece's description carries -- a desk's
    // corner, a nightstand's top -- may take one of the goods it accepts (a lamp, a plant, a stack of books),
    // chosen and turned by a hash of where it stands. Goods are pieces too: instanced, never solid.
    void dress(Piece pc, const Mat4& M) {
        const FurnitureLibrary& lib = FurnitureLibrary::global();
        const FurnitureAsset* a = lib.find(pc);
        if (!a || a->anchors.empty()) return;
        ProcRng hRng(static_cast<uint32_t>(std::lround(M.m[0][3] * 31.0)) * 73856093u ^
                     static_cast<uint32_t>(std::lround(M.m[2][3] * 17.0)) * 19349663u ^ static_cast<uint32_t>(M.m[1][3] * 7.0));
        for (const FurnAnchor& an : a->anchors) {
            if ((hRng.bits() >> 8) % 1000u >= static_cast<uint32_t>(an.chance * 1000.0)) continue;
            std::vector<Piece> fits;
            for (Piece g : lib.goodsFor(an.accepts)) {
                const Vec3 sz = furniturePiece(g, 0).size;
                if (sz.x <= an.w + 0.05 && sz.z <= an.d + 0.05) fits.push_back(g);
            }
            if (fits.empty()) continue;
            const uint32_t h = hRng.bits();
            const Piece g = fits[(h >> 9) % fits.size()];
            const uint32_t gv = (h >> 13) & 63u;
            const Vec3 sz = furniturePiece(g, gv).size;
            // the good, centred on the anchor, turned a little (nothing on a real desk is square to it)
            const Real turn = an.yaw + (static_cast<Real>((h >> 19) % 61u) - 30.0) * 0.01;
            const Real c = std::cos(turn), sn = std::sin(turn);
            Mat4 L;   // good -> piece: rotate about y, then move its footprint's centre onto the anchor
            L.m[0][0] = c;   L.m[0][2] = sn;
            L.m[2][0] = -sn; L.m[2][2] = c;
            // its footprint's centre (0, 0, size.z / 2) turned lands at (sn, 0, c) * size.z / 2; move that onto the anchor
            L.m[0][3] = an.at.x - sn * sz.z * 0.5;
            L.m[1][3] = an.at.y;
            L.m[2][3] = an.at.z - c * sz.z * 0.5;
            PlacedPiece gp;
            gp.piece = static_cast<uint8_t>(g);
            gp.variant = gv;
            gp.xform = M * L;
            out.push_back(gp);
        }
    }
    // The clearance a piece's description keeps in front of it (`fallback` with no library loaded).
    static Real clearOf(Piece pc, Real fallback) {
        const FurnitureAsset* a = FurnitureLibrary::global().find(pc);
        return a && a->clearFront > 0 ? a->clearFront : fallback;
    }

    // Find a spot against a wall for a w x d footprint: the preferred sides in order, each tried centred, then
    // at its ends and quarters. False when it fits nowhere. `clear`: floor to keep free in front of it too (the
    // piece's CLEARANCE: a wardrobe's doors, a counter's standing room) -- reserved, never furnished. `top`: how tall
    // what stands against the wall there is, for the windows (blocksWindow); 0 = no matter.
    bool place(Real w, Real d, const std::vector<int>& sides, Placement& p, bool isTall = false, Real clear = 0,
               Real top = 0) {
        for (int s : sides) {
            const Real len = (s == 0 || s == 2) ? f.W : f.D;
            const Real depth = (s == 0 || s == 2) ? f.D : f.W;
            if (w > len - 0.1 || d > depth - 0.7) continue;
            const Real reach = std::min(d + clear, depth - 0.5);   // the piece and the floor in front of it
            const Real free = len - w - 0.1;
            for (Real k : {0.5, 0.0, 1.0, 0.25, 0.75}) {
                Placement c{&f, s, 0.05 + free * k, w, d};
                if (blocksWindow(c.footprint(), top)) continue;
                Placement zone{&f, s, 0.05 + free * k, w, reach};
                const Box2 fp = c.footprint(), zp = zone.footprint();
                bool clearOk = true;
                for (const Box2& b : taken)
                    if (overlaps(zp, b, 0.08)) { clearOk = false; break; }
                if (!clearOk) continue;
                p = c;
                taken.push_back(zp);
                if (isTall) tall.push_back(fp);
                return true;
            }
        }
        return false;
    }

    // THE OPEN PLAN's grid (buildings C): `pc` footprints (w across x, d out from the window wall, side 0) in rows
    // from the windows, aisles between, every one clear of the rooms set into the zone and of the doorways.
    // `d2` > 0: a shorter fallback footprint (variant `variant2`) tried where the full one does not fit.
    // Rows of a piece too tall to stand before glass start behind the window wall's glass strip, an aisle back (a
    // shop's gondolas a metre in from its shopfront) -- the first row moved back, not lost.
    int fill(Piece pc, Real w, Real d, Real aisleX, Real aisleZ, Real d2 = 0, uint32_t variant2 = 0) {
        int placed = 0;
        Real zStart = 0.6;
        for (const Window& win : windows[0])
            if (blocksWindow(win.zone, heightOf(pc))) zStart = std::max(zStart, win.zone.b1 + 0.6);
        for (Real z = zStart; z + std::min(d, d2 > 0 ? d2 : d) <= f.D - 0.8 + 1e-6; z += d + aisleZ)
            for (Real x = 0.6; x + w <= f.W - 0.6 + 1e-6; x += w + aisleX) {
                for (int attempt = 0; attempt < 2; ++attempt) {
                    const Real dd = attempt == 0 ? d : d2;
                    if (dd <= 0 || z + dd > f.D - 0.8 + 1e-6) continue;
                    // the row's offset from the window wall (it used to be dropped: every row landed in the first)
                    Placement c{&f, 0, x, w, dd, z};
                    const Box2 fp = c.footprint();
                    bool clear = !blocksWindow(fp, heightOf(pc));   // (a shop's gondola row ends short of a side window)
                    for (const Box2& b : taken)
                        if (overlaps(fp, b, 0.1)) { clear = false; break; }
                    if (!clear) continue;
                    taken.push_back(fp);
                    const uint32_t keep = variant;
                    if (attempt == 1) variant = variant2;
                    put(c, pc, w * 0.5, 0.0);
                    variant = keep;
                    ++placed;
                    break;
                }
            }
        return placed;
    }

    // WALL ART (Glenn: "the walls are bare. So some pictures hanging on there would be nice"): a picture on the
    // first of `sides` with a clear stretch -- not over a doorway or a tall piece (a wardrobe, a TV, a cupboard);
    // over a sofa or a bed is where pictures go.
    bool hang(const std::vector<int>& sides, uint32_t artVariant, Piece what = Piece::Picture, bool anyWall = false) {
        const FurniturePiece& kit = furniturePiece(what, artVariant);
        const Real w = kit.size.x;
        for (int s : sides) {
            const Real len = (s == 0 || s == 2) ? f.W : f.D;
            if (w > len - 0.6) continue;
            const Real free = len - w - 0.2;
            for (Real k : {0.5, 0.3, 0.7, 0.15, 0.85}) {
                Placement c{&f, s, 0.1 + free * k, w, 0.3};
                if (!anyWall && (!onWall(s, c.t - 0.1, c.t + w + 0.1) || overWindow(s, c.t - 0.1, c.t + w + 0.1))) continue;
                const Box2 fp = c.footprint();
                bool clear = true;
                for (const Box2& b : doorways) if (overlaps(fp, b, 0.05)) clear = false;
                for (const Box2& b : tall) if (overlaps(fp, b, 0.05)) clear = false;
                // (nor over a picture that is up already: two zones of an open floor can share one wall)
                const Vec2 at = f.world(c.roomAt(w * 0.5, 0).x, c.roomAt(w * 0.5, 0).y);
                const Vec2 face = f.world(c.roomAt(w * 0.5, 1).x, c.roomAt(w * 0.5, 1).y) - at;
                for (const PlacedPiece& other : out) {
                    if (other.piece != static_cast<uint8_t>(what)) continue;
                    const Vec3 o = instanceCentre(other.xform, Vec3(0, 0, 0));
                    const Vec3 n = instanceCentre(other.xform, Vec3(0, 0, 1)) - o;
                    const Real gap = (furniturePiece(what, other.variant).size.x + w) * 0.5 + 0.1;
                    if (std::fabs(o.y - y0) < 1.0 && n.x * face.x + n.z * face.y > 0.5 && (Vec2(o.x, o.z) - at).length() < gap) clear = false;
                }
                if (!clear) continue;
                const uint32_t keep = variant;
                variant = artVariant;
                // on the wall's FACE, not its centre line (a whiteboard was hung inside the partition)
                put(c, what, w * 0.5, kRoomWallT * 0.5 + 0.005);
                variant = keep;
                return true;
            }
        }
        return false;
    }
};

// The program a room of `kind` runs (furniture_rooms.lua); "" for the kinds still furnished in code (shops: by trade).
const char* programFor(RoomKind kind) {
    switch (kind) {
        case RoomKind::Office: return "office";
        case RoomKind::Bed: return "bedroom";
        case RoomKind::Flat: return "flat";
        case RoomKind::Living: return "living";
        case RoomKind::Kitchen: return "kitchen";
        case RoomKind::OpenPlan: return "open_plan";
        case RoomKind::Meeting: return "meeting";
        case RoomKind::Kitchenette: return "kitchenette";
        case RoomKind::Closet: return "closet";
        case RoomKind::Bath: return "bath";
        case RoomKind::Classroom: return "classroom";
        case RoomKind::Lecture: return "lecture_hall";
        case RoomKind::Lab: return "lab";
        case RoomKind::Reading: return "reading_room";
        case RoomKind::Stacks: return "stacks";
        case RoomKind::Dorm: return "dorm";
        case RoomKind::DeskRow: return "desk_row";
        case RoomKind::Lounge: return "lounge";
        case RoomKind::Reception: return "reception";
        case RoomKind::Gallery: return "gallery";
        case RoomKind::Ward: return "ward";
        case RoomKind::Exam: return "exam";
        case RoomKind::NurseStation: return "nurses_station";
        case RoomKind::Waiting: return "waiting";
        case RoomKind::Nave: return "nave";
        case RoomKind::Foyer: return "foyer";
        case RoomKind::Auditorium: return "auditorium";
        case RoomKind::Market: return "market";
        case RoomKind::Cell: return "cell";
        case RoomKind::Courtroom: return "courtroom";
        case RoomKind::Chamber: return "council_chamber";
        case RoomKind::EngineBay: return "engine_bay";
        case RoomKind::Garage: return "garage";
        case RoomKind::ShopFloor: return "shop_floor";
        case RoomKind::Warehouse: return "warehouse";
        case RoomKind::HotelLobby: return "hotel_lobby";
        case RoomKind::CopyRoom: return "copy_room";
        case RoomKind::PhoneBooths: return "phone_booths";
        case RoomKind::WaterCooler: return "water_cooler";
        case RoomKind::SalesFloor: return "sales_floor";
        case RoomKind::CashDesk: return "cash_desk";
        case RoomKind::FittingRooms: return "fitting_rooms";
        case RoomKind::Stockroom: return "stockroom";
        case RoomKind::HotelRoom: return "hotel_room";
        case RoomKind::HotelSuite: return "hotel_suite";
        case RoomKind::LinenRoom: return "linen_room";
        default: return "";
    }
}

// RUN A ROOM PROGRAM (M3b): each step in order, every piece picked from the library by name or by family + tags.
struct ProgramRun {
    Furnisher& F;
    const FurnitureLibrary& lib;
    bool ring;
    std::vector<int> longFirst;
    uint32_t hb, hr;
    bool prevPlaced = false;
    int prevSide = 0;

    std::vector<int> sidesOf(const FurnStep& st) const {
        if (st.opposite) return {(prevSide + 2) % 4};
        if (ring && !st.ringSides.empty()) return st.ringSides;
        if (st.longFirst) return longFirst;
        if (!st.sides.empty()) return st.sides;
        return {0, 1, 2, 3};
    }
    Piece pickOf(const FurnPick& p, Real w, Real d) const { return lib.pick(p, w, d, hr); }

    // A GRID whose cells hold a SET (a classroom's desk and its chair) or step up in TIERS (a lecture hall's rows):
    // rows out from the window wall, every cell clear of what is already placed; a row's tier counted from the
    // front, the side away from the windows, where the lectern stands.
    void gridOfSets(const FurnStep& st) {
        const Real zStart = st.from, zEnd = F.f.D - st.to, xEnd = F.f.W - 0.6;
        int rows = 0;
        for (Real z = zStart; z + st.d <= zEnd + 1e-6; z += st.d + st.aisleZ) ++rows;
        if (st.rows > 0) rows = std::min(rows, st.rows);
        // how tall a cell stands, for the windows (ADR-0160): its pick, or its set's floor-standing pieces. A tiered
        // grid's rows rise past a sill by design (a lecture hall's back rows), so it is let be.
        Real top = 0;
        if (st.set.empty()) top = F.heightOf(pickOf(st.pick, st.w, st.d));
        else for (const FurnMember& m : st.set) if (m.y <= 0) top = std::max(top, F.heightOf(pickOf(m.pick, st.w, st.d)));
        int r = 0, placed = 0;
        // the clearance kept to what is already placed -- but a grid's own cells may touch (a stack row's bookcases
        // end to end, aisle 0): the margin is never wider than the grid's own aisles, or every other cell drops
        const Real gap = std::min(Real(0.1), std::max(Real(0), std::min(st.aisleX, st.aisleZ) - Real(0.01)));
        const std::size_t ownFrom = F.taken.size();
        for (Real z = zStart; z + st.d <= zEnd + 1e-6 && r < rows; z += st.d + st.aisleZ, ++r) {
            int inRun = 0;
            for (Real x = 0.6; x + st.w <= xEnd + 1e-6; x += st.w + st.aisleX) {
                if (st.runN > 0 && inRun == st.runN) { x += st.crossW; inRun = 0; if (x + st.w > xEnd + 1e-6) break; }
                ++inRun;
                Placement c{&F.f, 0, x, st.w, st.d, z};
                const Box2 fp = c.footprint();
                bool clear = st.tiers || !F.blocksWindow(fp, top);
                for (std::size_t bi = 0; clear && bi < F.taken.size(); ++bi)
                    if (overlaps(fp, F.taken[bi], bi >= ownFrom ? gap : Real(0.1))) { clear = false; break; }
                if (!clear) continue;
                F.taken.push_back(fp);
                const uint32_t keep = F.variant;
                if (st.tiers) F.variant = (F.variant & ~(7u << 5)) | (static_cast<uint32_t>(std::min(rows - 1 - r, 7)) << 5);
                if (st.set.empty()) {
                    const Piece pc = pickOf(st.pick, st.w, st.d);
                    if (pc != Piece::Count) F.put(c, pc, st.w * 0.5, 0.0);
                } else {
                    for (const FurnMember& m : st.set) {
                        const Piece pc = pickOf(m.pick, m.fitW > 0 ? m.fitW : st.w, m.fitD > 0 ? m.fitD : st.d);
                        if (pc != Piece::Count) F.put(c, pc, m.x, m.z, m.facing, m.y);
                    }
                }
                F.variant = keep;
                ++placed;
            }
        }
        prevPlaced = placed > 0;
    }

    void run(const FurnStep& st) {
        Placement p;
        switch (st.kind) {
            case FurnStep::Kind::OneOf: {
                // the building's choice -- and where it fits nothing (desk pods in a shallow zone), the other choices
                // in turn, then the fallback
                const std::size_t n = st.choices, first = (hb >> 13) % n;
                for (std::size_t k = 0; k < st.alternatives.size(); ++k) {
                    run(st.alternatives[k < n ? (first + k) % n : k]);
                    if (prevPlaced) return;
                }
                return;
            }
            case FurnStep::Kind::Wall: {
                if (st.opposite && !prevPlaced) return;
                if (st.minW > 0 && !(F.f.W > st.minW)) { prevPlaced = false; return; }
                const Piece single = st.set.empty() ? pickOf(st.pick, st.w, st.d) : Piece::Count;
                if (st.set.empty() && single == Piece::Count) { prevPlaced = false; return; }
                const Piece lead = st.set.empty() ? single : pickOf(st.set.front().pick,
                    st.set.front().fitW > 0 ? st.set.front().fitW : st.w, st.set.front().fitD > 0 ? st.set.front().fitD : st.d);
                const Real clear = st.clear > 0 ? Furnisher::clearOf(lead, st.clear) : 0;
                // what stands against the wall, for the windows: the floor pieces near it (a desk's monitor sits on
                // the desk, its chair out in the room -- neither stands in front of the glass)
                Real top = F.heightOf(single);
                for (const FurnMember& m : st.set)
                    if (m.y <= 0 && m.z < 0.5)
                        top = std::max(top, F.heightOf(pickOf(m.pick, m.fitW > 0 ? m.fitW : st.w, m.fitD > 0 ? m.fitD : st.d)));
                int n = st.countMin;
                if (st.countPer > 0)
                    n = std::clamp(static_cast<int>(std::floor((F.f.W - 1e-6) / st.countPer)), st.countMin, st.countMax);
                const std::vector<int> sides = sidesOf(st);
                bool any = false;
                for (int k = 0; k < n; ++k) {
                    if (!F.place(st.w, st.d, sides, p, st.tall, clear, top)) break;
                    any = true;
                    prevSide = p.side;
                    if (st.set.empty()) { F.put(p, single, st.w * 0.5, 0.0); continue; }
                    for (const FurnMember& m : st.set) {
                        const Piece pc = pickOf(m.pick, m.fitW > 0 ? m.fitW : st.w, m.fitD > 0 ? m.fitD : st.d);
                        if (pc != Piece::Count) F.put(p, pc, m.x, m.z, m.facing, m.y);
                    }
                }
                prevPlaced = any;
                return;
            }
            case FurnStep::Kind::Grid: {
                prevPlaced = false;
                if (!st.set.empty() || st.tiers || st.rows > 0 || st.to != Real(0.8)) { gridOfSets(st); return; }
                const Piece pc = pickOf(st.pick, st.w, std::max(st.d, st.d2));
                if (pc == Piece::Count) return;
                const uint32_t v2 = st.style2 >= 0 ? (F.variant & ~(7u << 5)) | (static_cast<uint32_t>(st.style2) << 5) : 0u;
                prevPlaced = F.fill(pc, st.w, st.d, st.aisleX, st.aisleZ, st.d2, v2) > 0;
                return;
            }
            case FurnStep::Kind::Place: {
                // A PIECE AT A SET SPOT (a Cornell room's turned blocks): seen from the door (side 2, looking toward
                // side 0) -- across from the left wall, deep from the door's wall -- facing the door, turned about its
                // middle. Nothing is asked of the walls; the spot is the program's word.
                prevPlaced = false;
                const Piece pc = pickOf(st.pick, 0, 0);
                if (pc == Piece::Count) return;
                const Vec2 look = F.f.v * -1.0, right(-look.y, look.x);
                const Real across = std::clamp(st.atAcross, Real(0), Real(1)), deep = std::clamp(st.atDeep, Real(0), Real(1));
                const Real x = dot(right, F.f.u) > 0 ? across * F.f.W : (1 - across) * F.f.W, z = (1 - deep) * F.f.D;
                const Vec2 c = F.f.world(x, z);
                // facing the door (+v), then the turn (counter-clockwise seen from above: +x toward -z)
                const Real th = st.turn * DEG_TO_RAD, cs = std::cos(th), sn = std::sin(th);
                auto turned = [&](const Vec2& d) { return Vec3(d.x * cs + d.y * sn, 0, -d.x * sn + d.y * cs); };
                const Vec3 Z = turned(F.f.v);
                Vec3 X = cross(Vec3(0, 1, 0), Z);   // right-handed: X = up x Z
                if (dot(cross(X, Vec3(0, 1, 0)), Z) < 0) X = X * -1.0;
                const Vec3 size = furniturePiece(pc, F.variant).size;
                // (a piece's origin is the middle of its back, as one stood against a wall: put)
                const Vec3 o = Vec3(c.x, F.y0, c.y) - Z * (size.z * 0.5);
                PlacedPiece pp;
                pp.piece = static_cast<uint8_t>(pc);
                pp.variant = F.variant;
                Mat4& M = pp.xform;
                M.m[0][0] = X.x; M.m[1][0] = 0; M.m[2][0] = X.z;
                M.m[0][1] = 0;   M.m[1][1] = 1; M.m[2][1] = 0;
                M.m[0][2] = Z.x; M.m[1][2] = 0; M.m[2][2] = Z.z;
                M.m[0][3] = o.x; M.m[1][3] = F.y0; M.m[2][3] = o.z;
                F.out.push_back(pp);
                F.dress(pc, M);
                const Real r = 0.5 * std::sqrt(size.x * size.x + size.z * size.z);
                F.taken.push_back({x - r, z - r, x + r, z + r});
                prevPlaced = true;
                return;
            }
            case FurnStep::Kind::Hang: {
                const Piece pc = pickOf(st.pick, 0, 0);
                const uint32_t v = st.style2 >= 0 ? (F.variant & ~(7u << 5)) | (static_cast<uint32_t>(st.style2) << 5) : F.variant;
                if (pc != Piece::Count) prevPlaced = F.hang(sidesOf(st), v, pc, st.anyWall);
                return;
            }
            case FurnStep::Kind::Counter: {
                const bool kitchen = st.pattern == "kitchen";
                const Real wall = kitchen ? std::max(F.f.W, F.f.D) : F.f.W;
                int mods = std::clamp(static_cast<int>((wall - (kitchen ? 1.0 : 0.6)) / 0.6), 2, 6);
                const Piece base = pickOf(st.base, 0.6, st.d), sink = pickOf(st.sink, 0.6, st.d);
                const Piece hob = st.hob.valid() ? pickOf(st.hob, 0.6, st.d) : Piece::Count;
                const Piece tallU = st.tallUnit.valid() ? pickOf(st.tallUnit, 0.6, st.d) : Piece::Count;
                const Piece wallU = st.wallUnit.valid() ? pickOf(st.wallUnit, 0.6, st.d) : Piece::Count;
                const Real clear = st.clear > 0 ? Furnisher::clearOf(base, st.clear) : 0;
                prevPlaced = false;
                // the run's base units may stand under a window (a sink under the kitchen window); the fridge tower
                // and the wall cupboards keep off the glass, module by module
                // THE LONGEST RUN THAT FITS: a small kitchen has a short one, never none (every house of 11 x 9 m or less
                // had a kitchen with nothing in it: the run its size asked for did not clear the door)
                const Real high = std::max({F.heightOf(base), F.heightOf(sink), F.heightOf(hob)});
                while (!F.place(mods * 0.6, st.d, sidesOf(st), p, st.tall, clear, high))
                    if (--mods < 2) return;
                prevPlaced = true;
                prevSide = p.side;
                for (int i = 0; i < mods; ++i) {
                    const Real x = 0.3 + i * 0.6;
                    auto glassBehind = [&](Piece q) {
                        return F.blocksWindow(Placement{&F.f, p.side, p.t + x - 0.3, 0.6, st.d}.footprint(), F.heightOf(q));
                    };
                    Piece pc = base;
                    if (kitchen) {
                        // the fridge tower at one end, the sink mid-run, the hob at the far end; a wall cupboard over
                        // every base
                        if (i == 0 && mods >= 4 && tallU != Piece::Count) pc = tallU;
                        else if (i == mods / 2) pc = sink;
                        else if ((i == mods - 1 || (mods == 2 && i == 0)) && hob != Piece::Count) pc = hob;
                    } else {
                        pc = i == 0 && tallU != Piece::Count ? tallU : i == 1 ? sink : base;
                    }
                    if (pc == tallU && glassBehind(tallU)) pc = base;
                    F.put(p, pc, x, 0.0);
                    if (wallU != Piece::Count && pc != tallU && !glassBehind(wallU)) F.put(p, wallU, x, 0.0);
                }
                return;
            }
        }
    }
};

// A ROOM'S BOX for its lights (ADR-0365): centre, axis, half extents along it and across, the floor
struct RoomBox { Vec2 centre, u; Real halfU = 0, halfV = 0, floorY = 0; };

// ONE CEILING FITTING and its light: the fitting's piece hung from the ceiling at `c` (its long side along `Zd`), and --
// when the lights are wanted -- its RoomLight, kept to `box` from the floor to the ceiling (ADR-0365, ADR-0657).
// kind: 0 an office panel, 1 a round flush fitting, 2 a bar's pendant (on a cord, 0.9 m down). `light`: the room
// finish's own light kind (empty: the fitting's, lights.lua).
void hangFitting(std::vector<PlacedPiece>& out, std::vector<RoomLight>* lightsOut, const Vec2& at, const Vec2& Zd, int kind,
                 Real ceilingY, uint32_t hr, const RoomBox& box, const std::string& light, int roomIndex, std::size_t roomCount,
                 int roomKind) {
    const Vec2 Xd(Zd.y, -Zd.x);
    const Real half = kind == 0 ? 0.61 : kind == 1 ? 0.21 : 0.18, h = kind == 0 ? 0.05 : kind == 1 ? 0.08 : 0.90;
    const Vec2 c = at - Zd * half;
    PlacedPiece pp;
    pp.piece = static_cast<uint8_t>(Piece::CeilingLight);
    pp.variant = kind == 0 ? 0u : kind == 1 ? 32u : 32u | 64u | ((hr & 1u) ? 128u : 0u);   // brass or black
    Mat4& M = pp.xform;
    // right-handed: X = Z x up
    Vec3 X(Xd.x, 0, Xd.y), Z(Zd.x, 0, Zd.y);
    if (dot(cross(X, Vec3(0, 1, 0)), Z) < 0) X = X * -1.0;
    M.m[0][0] = X.x; M.m[1][0] = 0; M.m[2][0] = X.z;
    M.m[0][1] = 0;   M.m[1][1] = 1; M.m[2][1] = 0;
    M.m[0][2] = Z.x; M.m[1][2] = 0; M.m[2][2] = Z.z;
    M.m[0][3] = c.x; M.m[1][3] = ceilingY - h; M.m[2][3] = c.y;
    out.push_back(pp);
    if (lightsOut) {   // its light, kept inside this room (ADR-0365) and under its ceiling (ADR-0657)
        RoomLight rl;
        rl.at = Vec3(at.x, ceilingY - h - (kind == 0 ? 0.05 : 0.12), at.y);
        rl.kind = kind;
        rl.light = light;
        rl.centre = box.centre;
        rl.u = box.u;
        rl.halfU = box.halfU;
        rl.halfV = box.halfV;
        rl.floorY = box.floorY;
        rl.ceilY = ceilingY;
        lightsOut->push_back(rl);
    }
    // RT_LIGHTS_WHY="x,z": which room hangs each light within 2 m of there
    static const char* why = std::getenv("RT_LIGHTS_WHY");
    if (why) {
        double wx = 0, wz = 0;
        if (std::sscanf(why, "%lf,%lf", &wx, &wz) == 2 && (c - Vec2(wx, wz)).length() < 2.0)
            std::fprintf(stderr, "[lights] %.2f %.2f %.2f kind %d hung by room %d of %zu, kind %d (%.1f x %.1f)\n", c.x,
                         ceilingY - h, c.y, kind, roomIndex, roomCount, roomKind, box.halfU * 2, box.halfV * 2);
    }
}

// A HALL'S LIGHTS (ADR-0657: no fill stands in for them any more): round fittings down the hall, one every 4 m along
// its longest side and one a 3 m band across it, each over a point of the hall at least 0.5 m from its walls. A hall
// is often no rectangle (an office floor's leftover round its rooms, an L round a core), so each fitting keeps to the
// largest box round it that the hall holds: its distances to the hall's outline along the hall's axis and across it.
// A finish may name the hall's light, fitting or none, as any room's.
void hangHallLights(std::vector<PlacedPiece>& out, std::vector<RoomLight>* lightsOut, const Room& room, Real y0, Real ceilingY,
                    uint32_t hr, int roomIndex, std::size_t roomCount) {
    const Poly2& poly = room.frame.size() == 4 ? room.frame : room.rect;
    if (poly.size() < 3) return;
    const RoomFinish* fin = FloorProgramBook::global().finish(room.finish);
    if (fin && fin->light == "none") return;
    const int kind = fin && fin->fitting >= 0 ? fin->fitting : 1;
    // the hall's axis: its longest edge's
    Vec2 u(1, 0);
    Real longest = 0;
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec2 e = poly[(i + 1) % poly.size()] - poly[i];
        if (e.length() > longest) { longest = e.length(); u = e * (1.0 / e.length()); }
    }
    const Vec2 v(-u.y, u.x);
    Real a0 = 1e30, a1 = -1e30, b0 = 1e30, b1 = -1e30;
    for (const Vec2& p : poly) {
        a0 = std::min(a0, dot(p, u)); a1 = std::max(a1, dot(p, u));
        b0 = std::min(b0, dot(p, v)); b1 = std::max(b1, dot(p, v));
    }
    // how far from `p` along `d` to the hall's outline (the nearest crossing; 0 when none)
    auto reach = [&](const Vec2& p, const Vec2& d) {
        Real best = 1e30;
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const Vec2 a = poly[i], b = poly[(i + 1) % poly.size()], e = b - a;
            const Real den = d.x * e.y - d.y * e.x;
            if (std::fabs(den) < 1e-9) continue;
            const Vec2 w = a - p;
            const Real t = (w.x * e.y - w.y * e.x) / den, s = (w.x * d.y - w.y * d.x) / den;
            if (t > 1e-6 && s >= -1e-9 && s <= 1 + 1e-9) best = std::min(best, t);
        }
        return best < 1e29 ? best : Real(0);
    };
    const int nu = std::max(1, static_cast<int>((a1 - a0) / 4.0)), nv = std::max(1, static_cast<int>((b1 - b0) / 3.0));
    for (int i = 0; i < nu; ++i)
        for (int j = 0; j < nv; ++j) {
            const Real a = a0 + (a1 - a0) * (i + 0.5) / nu, b = b0 + (b1 - b0) * (j + 0.5) / nv;
            const Vec2 p = u * a + v * b;
            if (!pointInPolygon(poly, p)) continue;
            const Real up = reach(p, u), um = reach(p, u * -1.0), vp = reach(p, v), vm = reach(p, v * -1.0);
            if (std::min(std::min(up, um), std::min(vp, vm)) < 0.5) continue;
            const RoomBox box{p + u * ((up - um) * 0.5) + v * ((vp - vm) * 0.5), u, (up + um) * 0.5, (vp + vm) * 0.5, y0};
            hangFitting(out, lightsOut, p, box.halfU >= box.halfV ? u : v, kind, ceilingY, hr, box, fin ? fin->light : std::string(),
                        roomIndex, roomCount, static_cast<int>(room.kind));
        }
}

}  // namespace

void emitFurniture(std::vector<PlacedPiece>& out, RenderMesh* colliderOut, const RoomPlan& rp, Real y0, uint32_t seed,
                   Real ceilingY, std::vector<RoomLight>* lightsOut) {
    std::vector<Vec2> doors;
    for (const RoomWall& w : rp.walls)
        if (w.doorAt >= 0) doors.push_back(w.a + (w.b - w.a) * w.doorAt);
    const uint32_t hb = lowbias32(seed ^ 0x6a09e667u);
    // The building's wood and kitchen style; the fabric varies a little room to room within its palette.
    const uint32_t wood = (hb >> 3) & 3u, style = (hb >> 9) & 3u;

    // A CHILD'S ROOM (Glenn, 2026-11-21: "what about children's rooms?"): in a home with two bedrooms or more, the
    // smallest is a child's in about two homes in three (the home's own dice), and is furnished by the `child_room`
    // program. A home is the rooms that share Room::home; on a floor that is one dwelling, all of them.
    std::vector<uint8_t> childRoom(rp.rooms.size(), 0);
    if (FurnitureLibrary::global().program("child_room") != nullptr && !rp.office) {
        std::map<uint32_t, std::vector<std::size_t>> beds;   // home -> its bedrooms
        for (std::size_t i = 0; i < rp.rooms.size(); ++i) {
            if (rp.rooms[i].kind != RoomKind::Bed) continue;
            const uint32_t home = rp.rooms[i].home != 0 ? rp.rooms[i].home : rp.topology == PlateTopology::WholeFloor ? 70000u : 0u;
            if (home != 0) beds[home].push_back(i);
        }
        for (const std::pair<const uint32_t, std::vector<std::size_t>>& h : beds) {
            if (h.second.size() < 2 || lowbias32(seed ^ (h.first * 2654435761u)) % 100u >= 65u) continue;
            std::size_t least = h.second[0];
            for (std::size_t i : h.second) if (std::fabs(area(rp.rooms[i].rect)) < std::fabs(area(rp.rooms[least].rect))) least = i;
            childRoom[least] = 1;
        }
    }
    for (const Room& room : rp.rooms) {
        // (a room with a FRAME is furnished inside it: the ring's curved corner office, every lot of a zoned office
        // floor -- whose outline may be a trapezoid or an L even with four corners)
        const Poly2& rr = room.frame.size() == 4 ? room.frame : room.rect;
        // a HALL is furnished by nothing but lit by its own fittings down its length (hangHallLights, ADR-0657)
        if (room.kind == RoomKind::Hall) {
            if (ceilingY > y0 + 2.0 && rr.size() >= 3) {
                const Vec2 rc = (rr[0] + rr[rr.size() / 2]) * 0.5;
                const uint32_t hr = lowbias32(hb ^ static_cast<uint32_t>(std::lround(rc.x * 7.0)) ^
                                          (static_cast<uint32_t>(std::lround(rc.y * 13.0)) << 8));
                hangHallLights(out, lightsOut, room, y0, ceilingY, hr, static_cast<int>(&room - rp.rooms.data()), rp.rooms.size());
            }
            continue;
        }
        if (rr.size() != 4) continue;
        const Vec2 rc = (rr[0] + rr[2]) * 0.5;
        const uint32_t hr = lowbias32(hb ^ static_cast<uint32_t>(std::lround(rc.x * 7.0)) ^
                                  (static_cast<uint32_t>(std::lround(rc.y * 13.0)) << 8));
        const uint32_t fabric = (hb + ((hr >> 5) % 3u)) & 7u;
        Furnisher F{out, colliderOut, {}, y0, fabric | (wood << 3) | (style << 5), {}};
        F.f.o = rr[0];
        const Vec2 du = rr[1] - rr[0], dv = rr[3] - rr[0];
        F.f.W = du.length(); F.f.D = dv.length();
        if (F.f.W < 1.8 || F.f.D < 1.8) continue;
        F.f.u = du * (1.0 / F.f.W); F.f.v = dv * (1.0 / F.f.D);
        F.learnWalls(rp.walls);
        F.learnOpenings(rp.openings);
        for (const Vec2& post : rp.posts) {   // (a frame's post, and room to pass it)
            constexpr Real kPostClear = 0.22;
            const Vec2 l = F.f.local(post);
            if (l.x > -kPostClear && l.x < F.f.W + kPostClear && l.y > -kPostClear && l.y < F.f.D + kPostClear)
                F.taken.push_back({l.x - kPostClear, l.y - kPostClear, l.x + kPostClear, l.y + kPostClear});
        }
        for (const Vec2& dp : doors) {
            const Vec2 l = F.f.local(dp);
            if (l.x < -0.4 || l.x > F.f.W + 0.4 || l.y < -0.4 || l.y > F.f.D + 0.4) continue;
            F.taken.push_back({l.x - 0.6, l.y - 0.6, l.x + 0.6, l.y + 0.6});
            F.doorways.push_back(F.taken.back());
        }
        // An OPEN PLAN zone has rooms set into it (corner offices, meeting rooms, the kitchenette): they are
        // obstacles here, with a clear margin round them.
        // ...and so has a fire station's ENGINE BAY: the floor each engine stands on (Apparatus)
        // (the halls whose whole floor is one room: what is set into them -- a parked engine's floor, a loading strip,
        // a stair's flight -- is taken)
        const bool hall = room.kind == RoomKind::EngineBay || room.kind == RoomKind::ShopFloor || room.kind == RoomKind::Warehouse ||
                          room.kind == RoomKind::Nave || room.kind == RoomKind::Market || room.kind == RoomKind::Foyer;
        if (room.kind == RoomKind::OpenPlan || hall)
            for (const Room& other : rp.rooms) {
                if (&other == &room || other.kind == RoomKind::OpenPlan || other.kind == RoomKind::EngineBay ||
                    other.kind == RoomKind::ShopFloor || other.kind == RoomKind::Warehouse) continue;
                Real a0 = 1e9, b0 = 1e9, a1 = -1e9, b1 = -1e9;
                for (const Vec2& v : other.rect) {
                    const Vec2 l = F.f.local(v);
                    a0 = std::min(a0, l.x); a1 = std::max(a1, l.x); b0 = std::min(b0, l.y); b1 = std::max(b1, l.y);
                }
                if (a1 < 0 || a0 > F.f.W || b1 < 0 || b0 > F.f.D) continue;
                F.taken.push_back({a0 - 0.4, b0 - 0.4, a1 + 0.4, b1 + 0.4});
            }
        // Sides by preference: a ring room's window wall is side 0, its front (door) side 2; a house room goes
        // longest wall first.
        const bool ring = rp.topology == PlateTopology::Ring;
        const std::vector<int> longFirst = F.f.W >= F.f.D ? std::vector<int>{0, 2, 1, 3} : std::vector<int>{1, 3, 0, 2};
        Placement p;
        // a bath room where people do not live (a school's, a museum's, an office's) is a restroom: toilets, basins
        const bool restroom = room.kind == RoomKind::Bath && rp.office;
        const bool child = childRoom[static_cast<std::size_t>(&room - rp.rooms.data())] != 0;
        // A ROOM WITH A FIT-OUT OF ITS OWN (floor_zones.h RoomFinish): its furniture program, its fittings and their light
        const RoomFinish* fin = FloorProgramBook::global().finish(room.finish);
        const RoomProgram* prog = FurnitureLibrary::global().program(restroom ? "restroom" : child ? "child_room" : programFor(room.kind));
        if (fin && !fin->furnish.empty()) prog = FurnitureLibrary::global().program(fin->furnish);
        // A SHOP is furnished by its trade's own program where there is one ("shop:barber", furniture_rooms.lua); the
        // trades without one are still fitted out in code below. A new trade is a program, never a new case there.
        if (room.kind == RoomKind::Shop)
            if (const TradeInfo* t = tradeById(room.style))
                if (const RoomProgram* own = FurnitureLibrary::global().program(std::string("shop:") + t->name)) prog = own;
        // a department store's SALES FLOOR is furnished as its department: the trade's own program
        // ("sales_floor:boutique", furniture_rooms.lua) where there is one
        if (room.kind == RoomKind::SalesFloor)
            if (const TradeInfo* t = tradeById(room.style))
                if (const RoomProgram* dp = FurnitureLibrary::global().program(std::string("sales_floor:") + t->name)) prog = dp;
        if (prog) {
            ProgramRun run{F, FurnitureLibrary::global(), ring, longFirst, hb, hr};
            for (const FurnStep& st : prog->steps) run.run(st);
        } else if (room.kind == RoomKind::Shop) {
            // SHOPS are furnished by their trade, still in code (the program steps cannot yet say "runs of gondolas
            // with cross aisles" or "checkout lanes either side of the doors"). Every other kind is a room program.
            switch (room.kind) {
            case RoomKind::Shop: {
                // A SHOP by its trade (Glenn: "these small shops"); side 0 is the shopfront.
                auto along = [&](Piece pc, Real w, Real d, const std::vector<int>& sides, int count) {
                    int n = 0;
                    for (int c = 0; c < count; ++c)
                        if (F.place(w, d, sides, p, true, 0, F.heightOf(pc))) { F.put(p, pc, w * 0.5, 0.0); ++n; }
                    return n;
                };
                // BISTRO SETS (the furniture library, M2): a table and two chairs facing across it, in a grid of
                // 1.5 x 1.7 m cells clear of the counter and the doors -- each chair a seat of its own.
                auto bistro = [&](Real aisle) {
                    const Real cw = 1.5, cd = 1.7;
                    for (Real z = 0.6; z + cd <= F.f.D - 0.8 + 1e-6; z += cd + aisle)
                        for (Real x = 0.6; x + cw <= F.f.W - 0.6 + 1e-6; x += cw + aisle) {
                            Placement c{&F.f, 0, x, cw, cd, z};
                            const Box2 fp = c.footprint();
                            bool clear = true;
                            for (const Box2& b : F.taken)
                                if (overlaps(fp, b, 0.1)) { clear = false; break; }
                            if (!clear) continue;
                            F.taken.push_back(fp);
                            F.put(c, Piece::BistroChair, cw * 0.5, 0.0);           // facing the table (+z)
                            F.put(c, Piece::BistroTable, cw * 0.5, 0.5);
                            F.put(c, Piece::BistroChair, cw * 0.5, cd, false);     // the far side, facing back
                        }
                };
                auto counterAtBack = [&]() {
                    // 0.85 m off the wall: someone serves from behind it (its "till" spot, furniture_library.lua)
                    if (F.place(1.8, 1.6, {2, 1, 3}, p, false, 0, F.heightOf(Piece::ShopCounter))) F.put(p, Piece::ShopCounter, 0.9, 0.85, true);
                };
                // BIG-BOX floors (Glenn, 2026-10-01): RUNS of a piece along x, `runN` bays to a run, a cross aisle
                // between runs, `aisleZ` between rows -- long aisles you can walk down, not one solid field.
                auto runs = [&](Piece pc, Real w, Real d, Real aisleZ, int runN, Real cross, Real xa, Real xb) {
                    int n = 0;
                    for (Real z = 1.2; z + d <= F.f.D - 1.2 + 1e-6; z += d + aisleZ)
                        for (Real x = xa; x + w <= xb + 1e-6;) {
                            for (int k = 0; k < runN && x + w <= xb + 1e-6; ++k, x += w) {
                                Placement c{&F.f, 0, x, w, d, z};
                                const Box2 fp = c.footprint();
                                bool clear = !F.blocksWindow(fp, F.heightOf(pc));
                                for (const Box2& b : F.taken)
                                    if (overlaps(fp, b, 0.05)) { clear = false; break; }
                                if (!clear) continue;
                                F.taken.push_back(fp);
                                F.put(c, pc, w * 0.5, 0.0);
                                ++n;
                            }
                            x += cross;
                        }
                    return n;
                };
                // THE BAR (storefronts stage 5): a run of `n` 1.8 m bays (fewer where the wall is short) -- the back
                // bar on the wall, the bartender's 0.95 m aisle, the counter, a stool every 0.6 m in front of it.
                auto barRun = [&](const std::vector<int>& sides, int n) {
                    for (int k = n; k >= 1; --k) {
                        const Real w = 1.8 * k, d = 0.5 + 0.95 + 0.75 + 0.5;
                        if (!F.place(w, d, sides, p, true, 0.6, F.heightOf(Piece::BackBar))) continue;
                        for (int i = 0; i < k; ++i) {
                            F.put(p, Piece::BackBar, 0.9 + 1.8 * i, 0.0);
                            F.put(p, Piece::BarCounter, 0.9 + 1.8 * i, 1.45);
                        }
                        for (Real x = 0.45; x + 0.3 <= w; x += 0.6) F.put(p, Piece::BarStool, x, 2.26);
                        return true;
                    }
                    return false;
                };
                auto booth = [&](const std::vector<int>& sides) {
                    if (F.place(1.9, 1.3, sides, p, true, 0.5, F.heightOf(Piece::Booth))) F.put(p, Piece::Booth, 0.95, 0.0);
                };
                // POSEUR TABLES: a high table and two stools to a 1.6 x 0.8 cell, the cells 1.2 m apart.
                auto highTables = [&]() {
                    for (Real z = 0.9; z + 0.8 <= F.f.D - 0.8 + 1e-6; z += 0.8 + 1.2)
                        for (Real x = 0.6; x + 1.6 <= F.f.W - 0.6 + 1e-6; x += 1.6 + 1.2) {
                            Placement c{&F.f, 0, x, 1.6, 0.8, z};
                            const Box2 fp = c.footprint();
                            bool clear = true;
                            for (const Box2& b : F.taken)
                                if (overlaps(fp, b, 0.3)) { clear = false; break; }
                            if (!clear) continue;
                            F.taken.push_back(fp);
                            F.put(c, Piece::HighTable, 0.8, 0.05);
                            F.put(c, Piece::BarStool, 0.21, 0.19);
                            F.put(c, Piece::BarStool, 1.39, 0.19);
                        }
                };
                // THE KITCHEN (a restaurant's back): the line on the back wall -- tall unit, hobs, a sink, worktops --
                // a 1.1 m cooks' aisle, the pass facing the dining room.
                // (the back wall first, as long as it will go; a restaurant whose door is in its back wall -- a
                // tower's restaurant floor, off the corridor -- takes a side wall)
                auto kitchenAndPass = [&]() {
                    Real w = 0;
                    bool laid = false;
                    for (int side : {2, 1, 3}) {
                        const Real wall = side == 2 ? F.f.W : F.f.D;
                        for (w = std::min(wall - 0.2, Real(6.0)); w >= 2.6 && !laid; w -= 0.6)
                            laid = F.place(w, 0.6 + 1.1 + 0.8, {side}, p, true, 0.4, F.heightOf(Piece::KitchenTall));
                        if (laid) { w += 0.6; break; }
                    }
                    if (!laid) { counterAtBack(); return; }
                    // tall units at the two ends only (a run of hobs, worktops and sinks between)
                    static const Piece kLine[5] = {Piece::KitchenHob, Piece::KitchenHob, Piece::KitchenBase,
                                                   Piece::KitchenSink, Piece::KitchenBase};
                    const int n = static_cast<int>(w / 0.6);
                    for (int i = 0; i < n; ++i)
                        F.put(p, i == 0 || i == n - 1 ? Piece::KitchenTall : kLine[(i - 1) % 5], 0.3 + 0.6 * i, 0.0);
                    F.put(p, Piece::KitchenPass, w * 0.5, 1.7);
                };
                const Real xa = 1.0, xb = F.f.W - 1.0, xm = F.f.W * 0.5;
                if (room.style >= 7 && room.style <= 12) {   // (the big-box store's rooms; 13+ are trades: trades.h)
                    switch (room.style) {
                        case 7:   // WAREHOUSE CLUB: pallet racking, wide aisles for the forklifts
                        case 9:   // HOME IMPROVEMENT: the same racking, wider aisles
                            along(Piece::DrinksFridge, 0.8, 0.75, {1}, 8);
                            runs(Piece::PalletRack, 2.8, 2.2, room.style == 7 ? 3.6 : 4.2, 8, 4.0, xa + 1.0, xb - 1.0);
                            break;
                        case 8:   // ELECTRONICS: the TV wall at the back, shelving down the sides, gondola runs
                            along(Piece::TvUnit, 1.6, 0.42, {2}, 40);
                            along(Piece::WallShelf, 2.0, 0.45, {1, 3}, 30);
                            runs(Piece::Gondola, 2.4, 1.0, 2.4, 6, 3.0, xa + 2.0, xb - 2.0);
                            break;
                        case 10:  // DISCOUNT STORE: clothes on one side of the main aisle, gondolas on the other
                            along(Piece::WallShelf, 2.0, 0.45, {2, 1, 3}, 40);
                            runs(Piece::ClothesRack, 1.6, 0.6, 1.4, 5, 2.4, xa + 1.0, xm - 2.5);
                            runs(Piece::Gondola, 2.4, 1.0, 2.2, 6, 3.0, xm + 2.5, xb - 1.0);
                            break;
                        case 11: {   // THE CHECKOUTS: lanes in a row 3 m in from the doors, the doorway clear
                            for (int sideK = 0; sideK < 2; ++sideK)
                                for (int k = 0; k < 16; ++k) {
                                    const Real x = sideK == 0 ? xm - 6.0 - (k + 1) * 3.0 : xm + 6.0 + k * 3.0;
                                    if (x < xa || x + 0.9 > xb) break;
                                    Placement c{&F.f, 0, x, 0.9, 3.2, 3.0};
                                    F.taken.push_back(c.footprint());
                                    F.put(c, Piece::Checkout, 0.45, 0.0);
                                }
                            break;
                        }
                        default:  // THE STOCKROOM: racking, single-sided rows against nothing in particular
                            runs(Piece::PalletRack, 2.8, 2.2, 3.0, 10, 3.5, xa, xb);
                            break;
                    }
                    break;
                }
                switch (room.style) {   // the unit's TRADE (trades.h)
                    case 0:   // CAFE
                        counterAtBack();
                        along(Piece::DrinksFridge, 0.8, 0.75, {2, 1, 3}, 1);
                        bistro(0.5);
                        break;
                    case 1:   // GROCERY
                        if (F.place(1.8, 1.4, {1, 3}, p, false, 0, F.heightOf(Piece::ShopCounter))) F.put(p, Piece::ShopCounter, 0.9, 0.0);
                        along(Piece::DrinksFridge, 0.8, 0.75, {2}, 4);
                        F.fill(Piece::Gondola, 2.4, 1.0, 1.0, 1.4);
                        break;
                    case 16:  // KONBINI: the counter by the door (the till, the hot-food case beside it), the drinks
                              // fridges across the back wall, shelves down a side, short gondola rows between
                        if (F.place(1.8, 1.4, {1, 3}, p, false, 0, F.heightOf(Piece::ShopCounter))) F.put(p, Piece::ShopCounter, 0.9, 0.0);
                        along(Piece::DisplayCase, 1.6, 0.7, {1, 3}, 1);
                        along(Piece::DrinksFridge, 0.8, 0.75, {2}, 6);
                        along(Piece::WallShelf, 2.0, 0.45, {3, 1}, 2);
                        F.fill(Piece::Gondola, 2.4, 1.0, 1.0, 1.2);
                        break;
                    case 2:   // BOUTIQUE
                        counterAtBack();   // (the till first: the shelves take the walls it leaves)
                        along(Piece::WallShelf, 2.0, 0.45, {1, 3}, 4);
                        F.fill(Piece::ClothesRack, 1.6, 0.6, 1.0, 1.2);
                        break;
                    case 3:   // BOOKSHOP
                        counterAtBack();
                        along(Piece::Bookcase, 1.2, 0.35, {1, 3, 2}, 10);
                        if (F.place(1.4, 1.85, {0, 1, 3}, p)) F.put(p, Piece::DiningTable, 0.7, 0.5);
                        break;
                    case 4:   // ELECTRONICS
                        counterAtBack();
                        along(Piece::TvUnit, 1.6, 0.42, {2}, 3);
                        along(Piece::WallShelf, 2.0, 0.45, {1, 3}, 2);
                        F.fill(Piece::DiningTable, 1.4, 0.85, 1.2, 1.4);
                        break;
                    case 5:   // PHARMACY
                        counterAtBack();
                        along(Piece::WallShelf, 2.0, 0.45, {1, 3}, 4);
                        F.fill(Piece::Gondola, 2.4, 1.0, 1.2, 1.6);
                        break;
                    case 6:   // BAKERY
                        along(Piece::DisplayCase, 1.6, 0.7, {2}, 2);
                        counterAtBack();
                        bistro(0.6);
                        break;
                    case 13: {  // RESTAURANT: the kitchen line and the pass across the back, a host's stand by the
                                // door, booths down the side walls, the dining room's tables in the rest
                        kitchenAndPass();
                        if (F.place(0.7, 0.55, {0}, p)) F.put(p, Piece::Lectern, 0.35, 0.0);
                        for (int k = 0; k < 2; ++k) booth({1, 3});
                        bistro(0.8);
                        break;
                    }
                    case 14:    // BAR: the bar down a long wall (back bar, the bartender's aisle, the counter, stools),
                                // booths along the other, poseur tables between
                        if (!barRun({1, 3, 2}, 4)) counterAtBack();
                        for (int k = 0; k < 3; ++k) booth({3, 1, 2});
                        highTables();
                        break;
                    case 15: {  // CLUB: the DJ at the back, the lit floor in front of the booth, the bar down a side,
                                // booths and sofas round the edge
                        if (F.place(3.0, 1.0, {2}, p, true, 0.6, F.heightOf(Piece::DjBooth))) F.put(p, Piece::DjBooth, 1.5, 0.0);
                        if (F.f.W >= 5.2 && F.f.D >= 6.5) {
                            const Real fw = 4.0, z = std::max(Real(1.2), F.f.D - 1.0 - 0.6 - fw - 0.2);
                            Placement c{&F.f, 0, (F.f.W - fw) * 0.5, fw, fw, z};
                            const Box2 fp = c.footprint();
                            bool clear = true;
                            for (const Box2& b : F.taken) if (overlaps(fp, b, 0.0)) clear = false;
                            if (clear) { F.taken.push_back(fp); F.put(c, Piece::DanceFloor, fw * 0.5, 0.0); }
                        }
                        if (!barRun({1, 3}, 3)) counterAtBack();
                        for (int k = 0; k < 2; ++k) booth({3, 1});
                        along(Piece::Sofa, 2.16, 0.94, {3, 1}, 1);
                        highTables();
                        break;
                    }
                    case 22:    // A MALL'S UPPER CONCOURSE: its middle is the atrium -- nothing on it
                    case 23:    // ...and its COURT's floor: the escalators and the lift stand there
                        break;
                    case 21: {  // ...its LOWER concourse (its rect runs along side 0; a one-level mall's only one): down its
                                // middle, planters and pairs of benches by turns, the benches back to back facing the shops
                        const Real mid = F.f.D * 0.5;
                        int k = 0;
                        for (Real t = 6.0; t + 2.0 <= F.f.W - 4.0; t += 7.0, ++k) {
                            if (k % 2 == 0) {
                                Placement c{&F.f, 0, t, 0.9, 0.9, mid - 0.45};
                                F.taken.push_back(c.footprint());
                                F.put(c, Piece::Planter, 0.45, 0.0);
                            } else {
                                Placement a{&F.f, 0, t, 1.8, 0.55, mid - 0.55}, b{&F.f, 0, t, 1.8, 0.55, mid};
                                F.taken.push_back(a.footprint());
                                F.taken.push_back(b.footprint());
                                F.put(a, Piece::PlazaBench, 0.9, 0.55, false);   // facing the side-0 row
                                F.put(b, Piece::PlazaBench, 0.9, 0.0, true);     // facing the far row
                            }
                        }
                        break;
                    }
                    default:  // a trade with no fit-out yet: a counter
                        counterAtBack();
                        break;
                }
                break;
            }
                default: break;
            }
        }
        // (no program and not a shop: the library is not loaded, and the room stays empty -- the furniture is data)
        // THE LIGHTS (Glenn, 2026-10-02: "actual ceiling light fixtures for where the ambient light comes from"):
        // a working room -- office, open plan, meeting room, kitchenette, shop -- a grid of panels every 2.4 m
        // along its long side; a home's room, a round fitting in its middle (a long hall, one every 4 m).
        // (an Apparatus floor is a keep-clear strip inside its room, furnished by nothing: the room lights it)
        // A room's finish may hang no fittings (`light = "none"`), another fitting, in another pattern, of another kind.
        if (ceilingY > y0 + 2.0 && room.kind != RoomKind::Apparatus && !(fin && fin->light == "none")) {
            // kind: 0 an office panel, 1 a round flush fitting, 2 a bar's pendant (on a cord, 0.9 m down)
            auto hangAt = [&](Real a, Real b, int kind) {
                if (fin && fin->fitting >= 0) kind = fin->fitting;
                const bool alongV = F.f.D > F.f.W;
                // (a pendant over an open floor lights past its own zone: there is no wall at the zone's edge, and its
                // shadows stop it at the walls there are)
                constexpr Real kOpenReach = 9.0;
                const Real past = room.open && kind == 2 ? kOpenReach : 0.0;
                hangFitting(out, lightsOut, F.f.world(a, b), alongV ? F.f.v : F.f.u, kind, ceilingY, hr,
                            RoomBox{F.f.world(F.f.W * 0.5, F.f.D * 0.5), F.f.u, F.f.W * 0.5 + past, F.f.D * 0.5 + past, y0},
                            fin ? fin->light : std::string(), static_cast<int>(&room - rp.rooms.data()), rp.rooms.size(),
                            static_cast<int>(room.kind));
            };
            const bool working = room.kind == RoomKind::Office || room.kind == RoomKind::OpenPlan || room.kind == RoomKind::DeskRow ||
                                 room.kind == RoomKind::Meeting || room.kind == RoomKind::Kitchenette ||
                                 room.kind == RoomKind::Reception || room.kind == RoomKind::Gallery ||
                                 room.kind == RoomKind::Exam || room.kind == RoomKind::NurseStation ||
                                 room.kind == RoomKind::Waiting || room.kind == RoomKind::Ward ||
                                 room.kind == RoomKind::Nave || room.kind == RoomKind::Foyer ||
                                 room.kind == RoomKind::Market || room.kind == RoomKind::Courtroom ||
                                 room.kind == RoomKind::Chamber || room.kind == RoomKind::EngineBay ||
                                 room.kind == RoomKind::ShopFloor || room.kind == RoomKind::Warehouse ||
                                 room.kind == RoomKind::HotelLobby || room.kind == RoomKind::CopyRoom ||
                                 room.kind == RoomKind::PhoneBooths || room.kind == RoomKind::WaterCooler ||
                                 room.kind == RoomKind::Shop || room.kind == RoomKind::SalesFloor ||
                                 room.kind == RoomKind::CashDesk || room.kind == RoomKind::FittingRooms ||
                                 room.kind == RoomKind::Stockroom;
            // a shop is lit as its trade (trades.h): office panels, round fittings in a warm room, a few in a bar --
            // and a department store's sales floor as its department
            const int shopLights = room.kind == RoomKind::Shop || room.kind == RoomKind::SalesFloor ? tradeInterior(room.style).lights : 0;
            if (fin && fin->pattern == 1) {   // one fitting in the middle
                hangAt(F.f.W * 0.5, F.f.D * 0.5, 0);
            } else if (fin && fin->pattern == 2) {   // a grid every 2.4 m
                const int nx = std::max(1, static_cast<int>(F.f.W / 2.4)), nz = std::max(1, static_cast<int>(F.f.D / 2.4));
                for (int i = 0; i < nx; ++i)
                    for (int j = 0; j < nz; ++j) hangAt(F.f.W * (i + 0.5) / nx, F.f.D * (j + 0.5) / nz, 0);
            } else if (working && shopLights == 3) {   // (no lights of its own: under an atrium)
            } else if (working) {
                const Real pitch = shopLights == 2 ? 3.6 : 2.4;
                const int nx = std::max(1, static_cast<int>(F.f.W / pitch)), nz = std::max(1, static_cast<int>(F.f.D / pitch));
                // An open plan is a zone over the rooms set into it (corner offices, meeting rooms): they light
                // their own ceilings, so its grid leaves them out (Glenn: "the lights in some places overlap"). Two
                // bands of open plan meet over a corner no office takes: the band laid first lights it.
                auto ownedByARoomIn = [&](const Vec2& w) {
                    if (room.kind != RoomKind::OpenPlan) return false;
                    for (const Room& o : rp.rooms) {
                        if (&o == &room || o.rect.size() < 3) continue;
                        if (o.kind == RoomKind::OpenPlan && &o > &room) continue;
                        if (pointInPolygon(o.rect, w)) return true;
                    }
                    return false;
                };
                for (int i = 0; i < nx; ++i)
                    for (int j = 0; j < nz; ++j) {
                        const Real a = F.f.W * (i + 0.5) / nx, b = F.f.D * (j + 0.5) / nz;
                        bool owned = false;   // the panel's footprint (1.2 m), not just its centre
                        for (const Vec2& k : {Vec2(0, 0), Vec2(-0.65, -0.65), Vec2(0.65, -0.65), Vec2(0.65, 0.65), Vec2(-0.65, 0.65)})
                            owned = owned || ownedByARoomIn(F.f.world(a + k.x, b + k.y));
                        if (owned) continue;
                        hangAt(a, b, shopLights);
                    }
            } else {
                const Real L = std::max(F.f.W, F.f.D);
                const int n = L > 6.0 ? static_cast<int>(L / 4.0) : 1;
                for (int i = 0; i < n; ++i)
                    hangAt(F.f.W >= F.f.D ? F.f.W * (i + 0.5) / n : F.f.W * 0.5,
                           F.f.W >= F.f.D ? F.f.D * 0.5 : F.f.D * (i + 0.5) / n, 1);
            }
        }
        // The pictures: on the side walls (never the window wall of a room that has one), two in a long living
        // room. The art varies picture to picture.
        const uint32_t art = (hr >> 3) % 24u;   // 24 designs: each is one instanced mesh, so the variety is a draw-call budget
        const bool windowed = ring || rp.topology == PlateTopology::Apartments;
        const std::vector<int> artSides = windowed ? std::vector<int>{1, 3, 2} : std::vector<int>{1, 3, 0, 2};
        switch (room.kind) {
            case RoomKind::Living: {
                const bool two = std::max(F.f.W, F.f.D) > 6.0;
                if (F.hang(artSides, art << 5) && two) F.hang({3, 2, 1}, ((art + 7) % 24u) << 5);
                break;
            }
            case RoomKind::Bed: case RoomKind::Flat: case RoomKind::Office: case RoomKind::Hall:
                F.hang(artSides, art << 5);
                break;
            default: break;
        }
    }
}

}  // namespace engine
