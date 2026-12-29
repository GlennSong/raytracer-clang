#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_ROAD_SHEET_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_LANES_ROAD_SHEET_H

// THE ROAD AS ONE SHEET (ADR-0805). The decks are triangulated from their lanes' samples, a few to the metre, though most
// of a road is nearly flat. Here every surface that is driven on is merged into as few triangles as hold its shape --
// together, so that where two of them meet (a street and a ramp, a lane and its shoulder) both sides keep the same corners
// and no gap opens.
#include "renderer/renderer.h"

#include <vector>

namespace engine::roads::lanes {

// The surface moves no further than about this, in metres...
constexpr double kSheetFlat = 0.01;
// ...and where a surface's coordinates say where a point lies on its road, they drift no further than these: across the
// road (its wheel tracks and rumble strips are drawn from it) and along it.
constexpr double kSheetAcross = 0.05, kSheetAlong = 0.25;
// It is merged a square of ground at a time, this many metres wide, the corners between two squares kept: the simplifier
// reckons in floats, in shares of what it is given, and over a whole city it could not tell a centimetre.
constexpr double kSheetTile = 48.0;

// Merges the triangles of `parts` in place. Corners are only ever dropped, never moved, and the sheet's own outline (its
// kerbs, the ends of its decks) keeps every one of its corners, so what stands against it still meets it.
struct SheetMerge {
    double flat = kSheetFlat, tile = kSheetTile;
    bool keepOutline = true;   // (paint is all outline: its own is merged too)
    bool facesUp = true;       // (a bridge's underside faces down)
};
void mergeRoadSheet(const std::vector<RenderMesh*>& parts, const SheetMerge& how = {});

}  // namespace engine::roads::lanes

#endif
