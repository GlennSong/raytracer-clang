#ifndef RAYTRACER_ENGINE_INTERACTION_H
#define RAYTRACER_ENGINE_INTERACTION_H

// INTERACTIONS (the furniture library, M1; Glenn, 2026-10-01: "sit for chair type objects and lay for bed ... lay
// on sofas and benches"). What a body can do with a piece is DATA on the piece's library entry
// (procgen/furniture_library.h: spots and verbs); here are the runtime's two halves.
//
//   Interactables  ONE ECS entity per SET of placed pieces -- a streamed interior's furniture (the interior system
//                  makes it with the building and destroys it on release), later a city cell's benches. A set holds
//                  the pieces' world transforms; who is on which spot is the world's spot book's (spot_book.h,
//                  ADR-0578: the set and the piece are the group, the library entry's spot number the spot). Nothing
//                  per piece is an entity, so thousands of chairs cost nothing until someone stands next to one.
//   Seated         on the player while they sit or lie: which piece and verb, where the eye is. PlayerSystem
//                  leaves the character alone and puts the camera at the eye; standing up removes it.
//
// findInteraction is the one query (pure, headless-tested): from where someone stands and looks, the best piece
// within reach and, on it, the primary verb (tap) and the secondary verb (hold) still free.

#include "../rt_math.h"
#include "procgen/city/polygon.h"   // Vec2 (a shop unit's room)
#include "procgen/furniture_library.h"
#include "world.h"
#include <cstdint>
#include <utility>
#include <vector>

namespace engine {

class SpotBook;

struct InteractPiece {
    uint8_t piece = 0;   // Piece
    Mat4 xform;          // piece space -> world
    int16_t unit = -1;   // the shop unit it furnishes (Interactables::units), -1: the building's own
    uint32_t variant = 0;   // its build (furniturePiece): a shorter style has fewer seats (verbOnPiece)
};

struct InteractUnit {
    std::vector<Vec2> rect;   // world XZ
    Real y0 = 0;
};

struct Interactables {
    std::vector<InteractPiece> pieces;
    int building = -1;   // a streamed interior's CityBuildings record index; -1 = the outdoor cells
    std::vector<InteractUnit> units;   // its shop units (a shop's people go on its own pieces)
    Vec3 lo{0, 0, 0}, hi{0, 0, 0};   // world bounds of the pieces' origins (the cheap first test)
    void refreshBounds();
};

struct Seated {
    Entity set;              // the Interactables entity
    uint32_t piece = 0;      // index into its pieces
    uint8_t verb = 0;        // index into the library entry's verbs
    uint32_t spots = 0;      // the spots this user holds
    Vec3 eye{0, 0, 0};       // world
    Vec3 look{0, 0, 1};      // world, unit
    Vec3 exit{0, 0, 0};      // world, on the floor
    bool aimed = false;      // the camera has been turned to `look` once
};

// Piece space -> world.
Vec3 piecePoint(const Mat4& m, const Vec3& p);
Vec3 pieceDir(const Mat4& m, const Vec3& d);

struct InteractChoice {
    Entity set;
    const Interactables* setPtr = nullptr;
    uint32_t piece = 0;
    int primary = -1;     // verb index for a tap, -1 none
    int secondary = -1;   // verb index for a hold, -1 none
    Real distance = 0;
    bool valid() const { return setPtr && (primary >= 0 || secondary >= 0); }
};

// The best piece within `reach` (horizontal metres from `feet`, the user's floor point) that `forward` roughly
// faces, among `sets`. On it: the PRIMARY verb is the nearest free use of the entry's first verb kind, the SECONDARY
// the nearest free use of any other kind (a sofa: sit on the nearest free cushion / lie along it).
// `book`: who is on which spot (null: nobody anywhere).
InteractChoice findInteraction(const std::vector<std::pair<Entity, const Interactables*>>& sets,
                               const FurnitureLibrary& lib, const Vec3& feet, const Vec3& forward,
                               Real reach = 1.8, const SpotBook* book = nullptr);

// Whether anyone but `me` has any of `spots` (bit k: the library entry's spot k) of piece `pi` of the set `setEntity`.
bool spotsTakenByOther(const SpotBook* book, Entity setEntity, uint32_t pi, uint32_t spots, int32_t me);

// ONE piece's verbs from where someone stands: the primary (nearest free use of the entry's first verb kind) and the
// secondary (nearest free use of any other kind) within `reach`, and `anchor` -- where the tap's verb puts the
// body, in the world (the hold's if there is no tap). False when nothing on it is in reach and free.
// `book`: the world's spot book (ADR-0576/0578): a verb with any spot booked (by one of the city's people, or the
// player already) is not free; `setEntity` is the set's entity, its group in the book.
bool pieceVerbs(const Interactables& set, uint32_t pi, const FurnitureLibrary& lib, const Vec3& feet, Real reach,
                int& primary, int& secondary, Vec3& anchor, Real& distance, const SpotBook* book = nullptr,
                Entity setEntity = Entity{});

// Take verb `vi` on piece `pi` of `set` for the player: books its spots in `book` and fills `out`. False if someone
// has one of them.
bool takeInteraction(Interactables& set, Entity setEntity, uint32_t pi, int vi, const FurnitureLibrary& lib,
                     Seated& out, SpotBook* book);
// Give the player's spots back.
void releaseInteraction(SpotBook* book, const Seated& s);

}  // namespace engine

#endif
