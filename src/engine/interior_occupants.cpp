#include "interior_occupants.h"
#include "spot_book.h"
#include "../hash.h"   // lowbias32
#include "prefab_batch.h"   // BatchSpot: a place on a prefab copy

#include <algorithm>
#include <cmath>

namespace engine {

namespace {

constexpr double kHalfHeight = 0.9;   // the standing body's origin above its feet
constexpr double kHalfDepth = 0.13;   // its back to its middle, lying down


bool hasTag(const FurnitureAsset& a, const char* tag) {
    for (const std::string& t : a.tags)
        if (t == tag) return true;
    return false;
}

// The world yaw a body faces when it looks along `look` (piece space) on this piece.
Real yawOf(const Mat4& xform, const Vec3& look) {
    const Vec3 f = pieceDir(xform, look);
    return std::atan2(f.x, f.z);
}

struct Use {
    uint32_t piece;
    int verb;         // -1: `piece` is an index into the prefab spots
    uint32_t order;   // the piece's draw, then the verb's place on it: a piece fills together
};

}  // namespace

std::vector<Occupant> planOccupants(const Interactables& set, const FurnitureLibrary& lib, const OccupantPlan& plan,
                                    std::vector<BatchSpot>* prefabSpots, const SpotBook* book, Entity setEntity) {
    std::vector<Occupant> out;
    if (plan.people <= 0) return out;
    std::vector<uint32_t> held(set.pieces.size(), 0);
    auto take = [&](uint32_t pi, int vi, Occupant::Pose pose) {
        const InteractPiece& ip = set.pieces[pi];
        const FurnitureAsset* a = lib.find(static_cast<Piece>(ip.piece));
        const FurnVerb& v = a->verbs[static_cast<std::size_t>(vi)];
        Vec3 c(0, 0, 0);
        int n = 0;
        for (std::size_t k = 0; k < a->spots.size(); ++k)
            if (v.spots & (1u << k)) { c = c + a->spots[k].at; ++n; }
        if (n) c = c * (1.0 / n);
        if (pose == Occupant::Pose::Lie)   // the mattress's own spot, not the mean with the edge you sit on
            for (std::size_t k = 0; k < a->spots.size(); ++k)
                if (v.spots & (1u << k)) { c = a->spots[k].at; break; }
        Occupant o;
        o.pose = pose;
        o.piece = pi;
        o.spots = v.spots;
        const Vec3 at = piecePoint(ip.xform, c);
        // The standing body is built about its MIDDLE (y in [-0.9, 0.9], citysim buildPersonMesh); the seated one
        // about its hip on the seat.
        if (pose == Occupant::Pose::Lie) {
            // On the back along the bed, head at the pillow end (-z): the body's up turned to -z, its face to +y; its
            // middle a little toward the pillow from the mattress's own spot (the crown at the pillow), its back on
            // the mattress (half the torso's depth above it).
            o.at = ip.xform * Mat4::translate(c.x, c.y + kHalfDepth, c.z + 0.03) * Mat4::rotateX(-PI * 0.5);
        } else if (pose == Occupant::Pose::Stand) {
            o.at = Mat4::translate(at.x, at.y + kHalfHeight, at.z) * Mat4::rotateY(yawOf(ip.xform, v.look));
        } else {
            o.at = Mat4::translate(at.x, at.y, at.z) * Mat4::rotateY(yawOf(ip.xform, v.look));
        }
        held[pi] |= v.spots;
        out.push_back(o);
    };
    auto freeNow = [&](uint32_t pi, const FurnVerb& v) {
        return (v.spots & held[pi]) == 0 && !spotsTakenByOther(book, setEntity, pi, v.spots, plan.holder);
    };

    auto inUnit = [&](uint32_t pi) {
        const int k = set.pieces[pi].unit + 1;
        return !plan.units || (k >= 0 && k < static_cast<int>(plan.units->size()) && (*plan.units)[static_cast<std::size_t>(k)]);
    };
    // THE STAFF, behind their counters
    int staffPlaced = 0;
    bool staffPosts = false;   // a place to work behind (a counter, a till) in the unit
    if (plan.staff > 0)
        for (uint32_t pi = 0; pi < set.pieces.size() && staffPlaced < plan.staff; ++pi) {
            if (!inUnit(pi)) continue;
            const FurnitureAsset* a = lib.find(static_cast<Piece>(set.pieces[pi].piece));
            if (!a || !hasTag(*a, "staff")) continue;
            staffPosts = true;
            for (int vi = 0; vi < static_cast<int>(a->verbs.size()) && staffPlaced < plan.staff; ++vi)
                if (a->verbs[static_cast<std::size_t>(vi)].verb == Verb::Stand && freeNow(pi, a->verbs[static_cast<std::size_t>(vi)])) {
                    take(pi, vi, Occupant::Pose::Stand);
                    ++staffPlaced;
                }
        }
    // Staff out the back aren't drawn: a shop's beyond its counter's places. Where the unit has no place to work behind
    // (an office: its workers' places are its desks), the staff take the seats like anyone in (ADR-0510).
    const int people = staffPosts || plan.staff <= 0 ? plan.people - std::min(plan.people, plan.staff) + staffPlaced : plan.people;
    // THE LECTURER, while anyone is in.
    if (plan.lecturer) {
        for (uint32_t pi = 0; pi < set.pieces.size() && static_cast<int>(out.size()) < people; ++pi) {
            if (!inUnit(pi)) continue;
            const FurnitureAsset* a = lib.find(static_cast<Piece>(set.pieces[pi].piece));
            if (!a || !hasTag(*a, "lecture")) continue;
            for (int vi = 0; vi < static_cast<int>(a->verbs.size()); ++vi)
                if (a->verbs[static_cast<std::size_t>(vi)].verb == Verb::Stand && freeNow(pi, a->verbs[static_cast<std::size_t>(vi)])) {
                    take(pi, vi, Occupant::Pose::Stand);
                    break;
                }
            if (static_cast<int>(out.size()) > staffPlaced) break;
        }
    }

    // Every use a body could make of the set, by kind.
    std::vector<Use> beds, seats;
    for (uint32_t pi = 0; pi < set.pieces.size(); ++pi) {
        if (!inUnit(pi)) continue;
        const FurnitureAsset* a = lib.find(static_cast<Piece>(set.pieces[pi].piece));
        if (!a || a->family == "fixture") continue;   // nobody is drawn sitting on the toilet
        if (hasTag(*a, "staff")) continue;            // nor a customer behind the counter
        uint32_t pieceDraw = lowbias32(plan.seed * 0x9E3779B9u + pi * 0x85EBCA6Bu);
        // a class on: the lecture hall's rows fill before the classrooms' chairs
        pieceDraw = plan.lecturer && hasTag(*a, "lecture") ? pieceDraw >> 1 : (pieceDraw >> 1) | 0x80000000u;
        for (int vi = 0; vi < static_cast<int>(a->verbs.size()); ++vi) {
            const FurnVerb& v = a->verbs[static_cast<std::size_t>(vi)];
            if (!verbOnPiece(*a, v, set.pieces[pi].variant)) continue;
            const Use u{pi, vi, (pieceDraw & 0xFFFFFF00u) | static_cast<uint32_t>(vi & 0xFF)};
            if (v.verb == Verb::Lie && a->family == "sleeping") beds.push_back(u);
            else if (v.verb == Verb::Sit) seats.push_back(u);
            else if (v.verb == Verb::Stand && !hasTag(*a, "lecture")) seats.push_back(u);   // at a lab bench: a place to work
        }
    }
    // ...and the places on the building's prefab copies: a copy's draw, then the use's place on it, in the same draw
    // as the kit's pieces (the high bit keeps a copy's number clear of a piece's)
    auto takeSpot = [&](uint32_t si) {
        BatchSpot& spot = (*prefabSpots)[si];
        Occupant o;
        o.pose = spot.pose == 1 ? Occupant::Pose::Lie : spot.pose == 2 ? Occupant::Pose::Stand : Occupant::Pose::Sit;
        o.at = spot.at;
        o.batchSpot = static_cast<int>(si);
        spot.taken = true;
        out.push_back(o);
    };
    if (prefabSpots != nullptr)
        for (uint32_t si = 0; si < prefabSpots->size(); ++si) {
            const BatchSpot& spot = (*prefabSpots)[si];
            const int k = spot.unit + 1;
            if (plan.units && !(k >= 0 && k < static_cast<int>(plan.units->size()) && (*plan.units)[static_cast<std::size_t>(k)])) continue;
            if (spot.staff) continue;   // (a place to work is the staff's, above; no prefab has one yet)
            const uint32_t draw = (lowbias32(plan.seed * 0x9E3779B9u + (spot.copy | 0x40000000u) * 0x85EBCA6Bu) >> 1) | 0x80000000u;
            const Use u{si, -1, (draw & 0xFFFFFF00u) | (spot.use & 0xFFu)};
            (spot.pose == 1 ? beds : seats).push_back(u);
        }
    // (one order for both: by the draw, then a kit piece before a prefab spot, then by number)
    auto byOrder = [](const Use& x, const Use& y) {
        if (x.order != y.order) return x.order < y.order;
        if ((x.verb < 0) != (y.verb < 0)) return y.verb < 0;
        return x.piece < y.piece;
    };
    std::sort(beds.begin(), beds.end(), byOrder);
    std::sort(seats.begin(), seats.end(), byOrder);

    if (plan.night)
        for (const Use& u : beds) {
            if (static_cast<int>(out.size()) >= people) break;
            if (u.verb < 0) { if (!(*prefabSpots)[u.piece].taken) takeSpot(u.piece); continue; }
            const FurnitureAsset* a = lib.find(static_cast<Piece>(set.pieces[u.piece].piece));
            if (freeNow(u.piece, a->verbs[static_cast<std::size_t>(u.verb)])) take(u.piece, u.verb, Occupant::Pose::Lie);
        }
    // Seats a piece at a time, about one in five left empty -- a lecture hall with every seat taken in order from
    // the front reads as a pattern, not a class.
    for (int pass = 0; pass < 2; ++pass)
        for (const Use& u : seats) {
            if (static_cast<int>(out.size()) >= people) break;
            if (pass == 0 && lowbias32(u.order ^ (plan.seed + 0x51u)) % 5u == 0u) continue;
            if (u.verb < 0) { if (!(*prefabSpots)[u.piece].taken) takeSpot(u.piece); continue; }
            const FurnitureAsset* a = lib.find(static_cast<Piece>(set.pieces[u.piece].piece));
            const FurnVerb& v = a->verbs[static_cast<std::size_t>(u.verb)];
            if (freeNow(u.piece, v)) take(u.piece, u.verb, v.verb == Verb::Stand ? Occupant::Pose::Stand : Occupant::Pose::Sit);
        }
    return out;
}

}  // namespace engine
