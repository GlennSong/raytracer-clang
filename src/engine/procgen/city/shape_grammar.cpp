#include "space_graph.h"   // cellUseName: a room kind's name (RT_ROOMS_DEBUG)
#include "shape_grammar.h"
#include "facade_kit.h"
#include <nlohmann/json.hpp>
#include "roads/lanes/geom2d.h"   // the Clipper offsets (tierArmsOk)
#include "../../../proc_rng.h"
#include "mass_stack.h"
#include "implicit.h"
#include "mesh_mass.h"
#include "envelope.h"
#include "face.h"
#include "section.h"
#include "polyline.h"   // distToSegment
#include "trades.h"   // a shop unit's trade: one table for the facade, its interior and its place
#include "circulation.h"
#include "core_plan.h"
#include "room_plan.h"
#include "floor_zones.h"   // RoomFinish: a room's own fit-out (paintFinishedRooms)
#include "furniture.h"   // the core: shafts, stairwells, the ground ceiling's holes (M5)

#include "road_mesh.h"
#include "triangulate.h"          // triangulateWithHoles (interior ceilings, ADR-0080)
#include "../surface_maps.h"      // surfaceWorldTileSize (shingle slope UVs)
#include "../../mesh_builder.h"
#include "../noise.h"             // emitSoftBox's lumps
#include <map>
#include <algorithm>
#include <array>
#include <cmath>

namespace engine {
namespace {

int materialIndexFor(PartId id) { return static_cast<int>(id); }

// Indexed access to a Vec3 component (avoids pointer arithmetic across members,
// which is UB under -Wpedantic).
Real axisComp(const Vec3& v, int i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }
void setAxisComp(Vec3& v, int i, Real val) {
    if (i == 0) v.x = val; else if (i == 1) v.y = val; else v.z = val;
}

// The four vertical faces of a storey scope, outward-facing.
Face faceOf(const Scope& s, int side) {
    const Vec3 r = s.axis[0], u = s.axis[1], f = s.axis[2];
    const Real W = s.size.x, H = s.size.y, D = s.size.z;
    const Vec3 O = s.origin;
    Face fr;
    fr.v = u; fr.height = H;
    switch (side) {
        case 0: fr.n = f;      fr.bl = O + f * D;          fr.h = r;       fr.width = W; break; // front
        case 1: fr.n = f * -1; fr.bl = O + r * W;          fr.h = r * -1;  fr.width = W; break; // back
        case 2: fr.n = r;      fr.bl = O + r * W + f * D;  fr.h = f * -1;  fr.width = D; break; // right
        default: fr.n = r * -1; fr.bl = O;                 fr.h = f;       fr.width = D; break; // left
    }
    return fr;
}

}  // namespace

Vec3 facadeColor(FacadeStyle style, uint32_t seed) {
    ProcRng rng(seed);
    Real t = rng.next();
    switch (style) {
        case FacadeStyle::Brick: {
            // Warm reds/browns for most; then the brickyard's other runs (Glenn, 2026-09-30: "more varied
            // building materials ... it's all very samey"): buff, cream, chocolate, orange, iron-spot grey.
            const Real k = rng.next();
            if (k < 0.52) return lerp(Vec3(0.50, 0.22, 0.16), Vec3(0.62, 0.40, 0.28), t);
            static const Vec3 kBrick[] = {
                {0.74, 0.62, 0.46},   // buff / tan (the Upper East Side apartment tower)
                {0.82, 0.76, 0.64},   // cream
                {0.36, 0.23, 0.17},   // chocolate
                {0.66, 0.34, 0.20},   // orange-red
                {0.50, 0.47, 0.45},   // iron-spot grey
            };
            return kBrick[static_cast<int>((k - 0.52) / 0.48 * 5) % 5] * (0.94 + 0.12 * t);
        }
        case FacadeStyle::Stucco:
            return lerp(Vec3(0.86, 0.82, 0.72), Vec3(0.80, 0.74, 0.60), t);
        case FacadeStyle::Painted:
            // Muted pastels (residential).
            return lerp(Vec3(0.74, 0.78, 0.78), Vec3(0.80, 0.72, 0.66), t) +
                   Vec3(rng.in(-0.04, 0.04), rng.in(-0.04, 0.04), rng.in(-0.04, 0.04));
        case FacadeStyle::GlassCurtain: {
            // The frame and trim of a glass building: aluminium, or dark bronze / black / white metal.
            const Real k = rng.next();
            if (k < 0.55) return lerp(Vec3(0.58, 0.62, 0.66), Vec3(0.66, 0.68, 0.70), t);
            if (k < 0.72) return Vec3(0.20, 0.18, 0.16);   // dark bronze
            if (k < 0.87) return Vec3(0.12, 0.12, 0.13);   // black
            return Vec3(0.84, 0.84, 0.82);                 // white
        }
        case FacadeStyle::Metal:
            // Cool steel / corrugated siding (industrial).
            return lerp(Vec3(0.46, 0.50, 0.54), Vec3(0.56, 0.58, 0.60), t);
        case FacadeStyle::Wood: {
            // Painted wood siding: a small swatch book of house paints —
            // whites, sages, blue-greys, butter yellows, barn reds.
            static const Vec3 kSwatch[] = {
                {0.88, 0.86, 0.80},   // farmhouse white
                {0.68, 0.74, 0.66},   // sage green
                {0.58, 0.66, 0.74},   // coastal blue-grey
                {0.84, 0.76, 0.52},   // butter yellow
                {0.60, 0.34, 0.28},   // barn red
                {0.74, 0.68, 0.58},   // driftwood tan
            };
            const Vec3 base = kSwatch[rng.below(6)];
            return base + Vec3(rng.in(-0.03, 0.03), rng.in(-0.03, 0.03),
                               rng.in(-0.03, 0.03));
        }
        case FacadeStyle::DarkBrick:
            // Deep browns to charcoal reds (lofts, factories, dark towers).
            return lerp(Vec3(0.26, 0.14, 0.11), Vec3(0.38, 0.22, 0.18), t);
        case FacadeStyle::Sandstone: {
            // Warm buff / honey ashlar (banks, museums, deco masonry) -- and the other dressed stones and
            // terracottas of a midtown avenue.
            const Real k = rng.next();
            if (k < 0.40) return lerp(Vec3(0.78, 0.66, 0.48), Vec3(0.86, 0.76, 0.58), t);
            static const Vec3 kStone[] = {
                {0.80, 0.79, 0.74},   // Indiana limestone
                {0.90, 0.88, 0.82},   // white glazed terracotta (the Woolworth)
                {0.62, 0.47, 0.43},   // pink granite
                {0.50, 0.50, 0.50},   // grey granite
                {0.19, 0.19, 0.20},   // black granite
                {0.60, 0.63, 0.56},   // celadon terracotta
            };
            return kStone[static_cast<int>((k - 0.40) / 0.60 * 6) % 6] * (0.95 + 0.10 * t);
        }
        case FacadeStyle::Concrete:
        default: {
            const Real k = rng.next();
            if (k < 0.55) return lerp(Vec3(0.62, 0.62, 0.60), Vec3(0.74, 0.73, 0.70), t);
            static const Vec3 kConcrete[] = {
                {0.86, 0.85, 0.82},   // white precast (432 Park)
                {0.70, 0.65, 0.58},   // warm sand aggregate
                {0.56, 0.60, 0.62},   // cool blue-grey
                {0.40, 0.40, 0.40},   // dark charcoal panel
            };
            return kConcrete[static_cast<int>((k - 0.55) / 0.45 * 4) % 4] * (0.95 + 0.10 * t);
        }
    }
}

// Deterministic per-opening night-light coin flip (WS3): hash the opening's
// QUANTIZED world position, so the full, flat (LOD1) and curtain-wall emitters
// all agree on which windows glow — an LOD swap never flickers a window on or
// off — and rebuilds of the same city light the same homes. ~1/3 lit: enough
// that every block reads inhabited, sparse enough to stay night.
static uint32_t positionHash(const Vec3& worldPos) {
    const int32_t qx = static_cast<int32_t>(std::floor(worldPos.x * 2.0));
    const int32_t qy = static_cast<int32_t>(std::floor(worldPos.y * 2.0));
    const int32_t qz = static_cast<int32_t>(std::floor(worldPos.z * 2.0));
    uint32_t h = static_cast<uint32_t>(qx) * 0x8da6b343u ^
                 static_cast<uint32_t>(qy) * 0xd8163841u ^
                 static_cast<uint32_t>(qz) * 0xcb1ab31fu;
    h ^= h >> 13;
    h *= 0x9e3779b1u;
    h ^= h >> 16;
    return h;
}

bool litWindow(const Vec3& worldPos) {
    return (positionHash(worldPos) & 0xffu) < 85;   // ~exactly 1/3
}

Real litStoreyOccupancy(const Vec3& storeyAnchor) {
    // A different byte of the same hash than litWindow reads, so a storey's
    // occupancy and its first bay's coin are independent.
    const uint32_t h = (positionHash(storeyAnchor) >> 8) & 0xffffu;
    return 0.12 + 0.50 * (h / 65535.0);
}

bool litOfficeBay(const Vec3& bayAnchor, Real occupancy) {
    return (positionHash(bayAnchor) & 0xffu) / 255.0 < occupancy;
}

int litTintIndex(const Vec3& worldPos, bool curtainWall) {
    // A second hash stream (offset anchor) so the tint is independent of the
    // lit/dark choice and the storey occupancy.
    const uint32_t h = positionHash(worldPos + Vec3(0.37, 0.11, 0.53));
    const Real u = static_cast<Real>(h & 0xffu) / 255.0;
    if (curtainWall) return u < 0.62 ? 1 : u < 0.90 ? 2 : 3;
    return u < 0.60 ? 4 : u < 0.85 ? 5 : u < 0.95 ? 6 : 7;
}

// The palette mesh.frag (and lighting_surface.metal, mesh.wgsl) decode the index with -- keep them in step.
Vec3 litTintOf(int index) {
    switch (index) {
        case 1: return Vec3(1.00, 0.96, 0.88);   // office white
        case 2: return Vec3(0.82, 0.90, 1.00);   // fluorescent blue-white
        case 3: return Vec3(1.00, 0.82, 0.58);   // a warm room
        case 4: return Vec3(1.00, 0.72, 0.42);   // incandescent
        case 5: return Vec3(1.00, 0.86, 0.64);   // cream
        case 6: return Vec3(0.80, 0.88, 1.00);   // a cool room
        case 7: return Vec3(0.72, 1.00, 0.78);   // the odd green-white
        default: return Vec3(1, 1, 1);
    }
}

Vec3 litTint(const Vec3& worldPos, bool curtainWall) { return litTintOf(litTintIndex(worldPos, curtainWall)); }

Vec3 glassGrey() { return Vec3(0.032, 0.073, 0.116); }

bool mechanicalStorey(const BuildingParams& p, int floor) {
    if (p.floors < 30 || p.parkingDecks || floor < 1 || floor >= p.floors) return false;
    if (floor == p.floors - 1 && p.floors >= 40) return true;   // the plant under the roof
    const int every = 15 + static_cast<int>((p.seed >> 7) % 11);
    return floor % every == 0 && floor + 3 < p.floors;
}

  // the old grey material (0.18 0.27 0.34) squared

Vec3 litPaneColour(const Vec3& glassCol, const Vec3& worldPos, bool curtainWall) {
    const int idx = litTintIndex(worldPos, curtainWall);
    auto chan = [](Real c, int bit) {
        int b = static_cast<int>(std::lround(std::clamp(c, Real(0), Real(1)) * 255.0)) & ~1;
        return static_cast<Real>(b | bit) / 255.0;
    };
    return Vec3(chan(glassCol.x, idx & 1), chan(glassCol.y, (idx >> 1) & 1), chan(glassCol.z, (idx >> 2) & 1));
}

RenderMaterial materialFor(PartId id, const Vec3& wallColor) {
    RenderMaterial m;
    switch (id) {
        case PartId::Glass:
            // Front face only: from inside a streamed interior the facade's
            // pane is not there, and the interior's own clear pane shows out.
            // White: the pane's vertex colour is its glass (glassGrey, a curtain wall's tint).
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.9f; m.roughness = 0.08f;
            m.flags |= RenderMaterial::FLAG_FRONT_ONLY; break;
        case PartId::GlassLit:
            // Indistinguishable from Glass by DAY — the lit third of the
            // windows must not read as a checkerboard at noon. Night is the
            // loader's NightGlow tag raising emission, not this material —
            // and the pane's vertex colour is its TINT (litTint), which the
            // FLAG_EMISSIVE_VERTEX_TINT shader path applies to the emission
            // only, so the day glass stays the one glass colour.
            // The vertex colour PACKS the glass and the lit tint (litPaneColour): the interior-mapped path in
            // mesh.frag unpacks both, so a lit pane is its building's glass by day. This albedo is the fallback
            // for a renderer that does not unpack (the default grey).
            m.albedo = glassGrey(); m.metallic = 0.9f; m.roughness = 0.08f;
            m.flags |= RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT | RenderMaterial::FLAG_FRONT_ONLY; break;
        case PartId::Beacon:
            // The lamp's LENS: red glass — a dark red by day with a tight
            // specular so it catches the sky; the loader's NightGlow +
            // BeaconBlink drive its emission, tinted per vertex.
            m.albedo = {0.42, 0.05, 0.03}; m.metallic = 0.0f; m.roughness = 0.16f;
            m.flags |= RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT; break;
        case PartId::BeaconGlow:
            // The lamp's bulb: a translucent sphere (the transparent pass),
            // near-invisible by day (no albedo to speak of, no emission), a
            // red glow at night — the "emissive quality" the painted box
            // alone lacked (Glenn, 2026-09-14).
            m.albedo = {0.02, 0.02, 0.02}; m.metallic = 0.0f; m.roughness = 1.0f;
            m.opacity = 0.55f;
            m.flags |= RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT; break;
        case PartId::LitBand:
            // Lit dressing (crown bands, signage, podium uplights): the lit
            // glass look by day, emission tinted per vertex at night, no room.
            m.albedo = {0.16, 0.20, 0.26}; m.metallic = 0.6f; m.roughness = 0.2f;
            m.flags |= RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT; break;
        case PartId::Furniture:
            // Neutral satin: the piece's colour rides the vertex (a dark monitor stays dark, a white carcass stays
            // white), with a little of drywall's self-light so a room without a staged light is not black.
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.0f; m.roughness = 0.55f;
            m.emission = {0.03, 0.03, 0.03};
            break;
        case PartId::FurnitureWood:
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.0f; m.roughness = 0.5f;
            m.setSurface(RenderMaterial::Surface::WoodGrain);
            m.emission = {0.02, 0.02, 0.02};
            break;
        case PartId::FurnitureFabric:
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.0f; m.roughness = 0.92f;
            m.setSurface(RenderMaterial::Surface::Fabric);
            m.emission = {0.02, 0.02, 0.02};
            break;
        case PartId::FurnitureMetal:
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.85f; m.roughness = 0.28f;
            break;
        case PartId::FurnitureCeramic:
            m.albedo = {1.0, 1.0, 1.0}; m.metallic = 0.0f; m.roughness = 0.12f;
            m.emission = {0.02, 0.02, 0.02};
            break;
        case PartId::GlassClear:
            // Clear glass: a faint blue, a sharp fresnel, most of what is
            // behind it coming through (the transparent pass), both faces.
            // REFLECTIVE (Glenn, 2026-10-02): a little metal and a mirror-smooth face, so a pane catches the room
            // and the sky instead of vanishing -- still mostly see-through.
            // TINTED like commercial glazing (Glenn, 2026-11-08: the skyscraper lobbies "you can see straight through
            // those windows at the interior"): 0.75, read as absorption by mesh.frag's glass filter, passes ~70% (was
            // 0.24, ~90%) -- a low-e storefront's light transmission
            m.albedo = {0.55, 0.66, 0.74}; m.metallic = 0.35f; m.roughness = 0.03f;
            m.opacity = 0.75f; break;
        case PartId::BeaconHaze:
            // The bulb's corona: larger, fainter, the soft red halo.
            m.albedo = {0.02, 0.02, 0.02}; m.metallic = 0.0f; m.roughness = 1.0f;
            m.opacity = 0.22f;
            m.flags |= RenderMaterial::FLAG_EMISSIVE_VERTEX_TINT; break;
        case PartId::Trim:
            m.albedo = wallColor * 0.55; m.metallic = 0.0f; m.roughness = 0.7f; break;
        case PartId::Roof:
            // a tar or concrete roof is about as rough as a surface gets (Glenn, 2026-11-07: "it should be rough/matte
            // since it's concrete"): at 0.85 a low sun gave this dark roof a broad sheen that read as shiny
            // (the asphalt surface's grain: tar and chippings, felt, a membrane with dust in it)
            m.albedo = {0.18, 0.18, 0.20}; m.metallic = 0.0f; m.roughness = 0.95f;
            m.setSurface(RenderMaterial::Surface::Asphalt); break;
        case PartId::Door:
            m.albedo = {0.12, 0.12, 0.13}; m.metallic = 0.3f; m.roughness = 0.4f; break;
        case PartId::Ground:
            m.albedo = {0.30, 0.30, 0.32}; m.metallic = 0.0f; m.roughness = 0.9f; break;
        case PartId::Detail:
            m.albedo = wallColor * 0.8; m.metallic = 0.1f; m.roughness = 0.6f; break;
        case PartId::Brick:
            // A wall, but shaded with a world-space procedural material from the
            // library. Albedo stays the wall colour (which rides in vertex colour
            // for the merged city mesh); the shader/tracer add the surface detail.
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.88f;
            m.setSurface(RenderMaterial::Surface::Brick); break;
        case PartId::Concrete:
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.92f;
            m.setSurface(RenderMaterial::Surface::Concrete); break;
        case PartId::Interior:
            // Interior DRYWALL (ADR-0080; device: "an interior dry wall
            // material for the ceiling and walls"): smooth warm-white
            // painted board -- deliberately NO procedural surface, drywall
            // is flat. The faint self-light stays so a room with no staged
            // light never goes black.
            m.albedo = {0.86, 0.84, 0.80}; m.metallic = 0.0f; m.roughness = 0.85f;
            // 0.22, not 0.08: an omni room light grazes a ceiling (no GI
            // bounce in the renderer), so drywall carries the bounce
            // itself -- night-test measured, walls bright / ceiling dark.
            // ...in proportion to the PAINT (FLAG_EMISSION_FOLLOWS_PAINT): 0.25 x the usual 0.87 paint is the 0.22 it
            // was, and a dark shop wall (trades.h) stays dark instead of glowing grey (Glenn: "white walls for a bar?")
            m.emission = m.albedo * 0.25;
            m.flags |= RenderMaterial::FLAG_EMISSION_FOLLOWS_PAINT;
            break;
        case PartId::InteriorFloor:
            // Interior flooring BASE recipe (wood). The finish VARIES per
            // building via floorFinishFor (dark walnut / light oak /
            // stone tile -- device: "all of the flooring in all of the
            // buildings are the same").
            m.albedo = {0.47, 0.34, 0.22}; m.metallic = 0.0f; m.roughness = 0.55f;
            m.setSurface(RenderMaterial::Surface::WoodSiding);
            m.emission = m.albedo * 0.06;
            break;
        case PartId::InteriorFloorTile:
            // Stone tile: the Concrete bake, pale and polished (one of the
            // floorFinishFor finishes; its own part -- see the header).
            m.albedo = {0.62, 0.61, 0.58}; m.metallic = 0.0f; m.roughness = 0.35f;
            m.setSurface(RenderMaterial::Surface::Concrete);
            m.emission = m.albedo * 0.05;
            break;
        case PartId::InteriorFloorMarble:
            // Veined polished stone (its own bake).
            m.albedo = {0.80, 0.78, 0.76}; m.metallic = 0.0f; m.roughness = 0.25f;
            m.setSurface(RenderMaterial::Surface::Marble);
            m.emission = m.albedo * 0.05;
            break;
        case PartId::InteriorFloorCarpet:
            // Soft cut-pile: warm greige, dead matte.
            m.albedo = {0.62, 0.58, 0.52}; m.metallic = 0.0f; m.roughness = 0.95f;
            m.setSurface(RenderMaterial::Surface::Carpet);
            m.emission = m.albedo * 0.05;
            break;
        case PartId::Stucco:
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.85f;
            m.setSurface(RenderMaterial::Surface::Stucco); break;
        case PartId::Metal:
            m.albedo = wallColor; m.metallic = 0.55f; m.roughness = 0.45f;
            m.setSurface(RenderMaterial::Surface::CorrugatedMetal); break;
        case PartId::Wood:
            m.albedo = {0.52, 0.40, 0.27}; m.metallic = 0.0f; m.roughness = 0.85f;
            m.setSurface(RenderMaterial::Surface::WoodSiding); break;
        case PartId::Vent:
            // HVAC intake: baked maps carry the punched holes' albedo/rough/
            // metal split, so the base stays neutral white.
            m.albedo = {1, 1, 1}; m.metallic = 0.9f; m.roughness = 0.4f;
            m.setSurface(RenderMaterial::Surface::VentGrille); break;
        case PartId::Utility:
            m.albedo = {1, 1, 1}; m.metallic = 0.9f; m.roughness = 0.45f;
            m.setSurface(RenderMaterial::Surface::UtilityPanel); break;
        case PartId::Fan:
            m.albedo = {1, 1, 1}; m.metallic = 0.75f; m.roughness = 0.5f;
            m.setSurface(RenderMaterial::Surface::FanTop); break;
        case PartId::Shingle:
            // Pitched-roof slopes: the shingle bake carries the tone + course
            // relief (normal map); the per-building roof tint rides in vertex
            // colour, so the base stays neutral white. UVs are slope-fitted in
            // the grammar (u along the eave, v up the slope, world metres /
            // tile) — the loader must NOT re-UV this part world-planar.
            m.albedo = {1, 1, 1}; m.metallic = 0.0f; m.roughness = 0.92f;
            m.setSurface(RenderMaterial::Surface::RoofShingle); break;
        case PartId::Siding:
            // Painted siding: the paint colour rides in vertex colour (like
            // Brick/Stucco); the PaintedBoards surface adds the boards.
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.80f;
            m.setSurface(RenderMaterial::Surface::PaintedBoards); break;
        case PartId::Path:
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.95f;
            m.setSurface(RenderMaterial::Surface::Pavement); break;
        case PartId::Foliage:
            // Hedges/planters: colour rides in vertex colour, no surface.
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.95f; break;
        case PartId::Wall:
        default:
            m.albedo = wallColor; m.metallic = 0.0f; m.roughness = 0.75f; break;
    }
    // INDOORS (ADR-0377): the rooms' surfaces never read the street's probes or the open sky
    switch (id) {
        case PartId::Interior: case PartId::InteriorFloor: case PartId::InteriorFloorTile: case PartId::InteriorFloorMarble:
        case PartId::InteriorFloorCarpet: case PartId::Furniture: case PartId::FurnitureWood: case PartId::FurnitureFabric:
        case PartId::FurnitureMetal: case PartId::FurnitureCeramic:
            m.flags |= RenderMaterial::FLAG_INDOOR;
            break;
        default: break;
    }
    return m;
}

// The shape grammar's quad emitter is the engine's winding-aware MeshBuilder
// helper (kept as a free function here so the grammar's many call sites read
// tersely). Centralising the winding rule means the grammar, terrain and roads
// can't drift apart on which way a front face points.

// ROOM UVs on a pane (the interior mapping; Glenn's walk 2026-09-14: "the
// rooms are stretched on the ground floor because the windows are tall"):
// u counts 3 m rooms along the face, v is the fraction of the STOREY, so a
// floor-to-ceiling pane shows a storey-high room instead of one stretched
// to the pane. The storey height rides in the tangent's length (the shader
// reads it back to put the room box in metres). Rewrites the vertices from
// `v0` on — call right after the pane's quad (and its lunette) went in.
static void roomUV(RenderMesh& m, std::size_t v0, const Face& fr) {
    const Real sh = std::max(Real(1.0), fr.height);
    for (std::size_t i = v0; i < m.vertices.size(); ++i) {
        Vertex& vt = m.vertices[i];
        const Vec3 rel = vt.position - fr.bl;
        vt.u = static_cast<float>(dot(rel, fr.h) / 3.0);
        vt.v = static_cast<float>(dot(rel, fr.v) / sh);
        vt.tangent = fr.h * sh;
    }
}

// Append a part's geometry, creating the part lazily and keeping materialIndex.
// NOTE: the returned reference is invalidated by any later partMesh() that grows
// out.parts — use it immediately, never hold it across another partMesh() call.
static RenderMesh& partMesh(BuildingMesh& out, PartId id) {
    for (RenderMesh& p : out.parts)
        if (p.materialIndex == materialIndexFor(id)) return p;
    out.parts.emplace_back();
    RenderMesh& p = out.parts.back();
    p.materialIndex = materialIndexFor(id);
    return p;
}

// Append a whole mesh's geometry into a part (offsetting indices). Safe to call
// in sequence — the part reference is used only for this one append.
static void appendToPart(BuildingMesh& out, PartId id, const RenderMesh& src) {
    if (src.vertices.empty()) return;
    MeshBuilder::append(partMesh(out, id), src);
}

void emitBox(BuildingMesh& out, const Scope& s, PartId part, const Vec3& color) {
    MeshBuilder::emitBox(partMesh(out, part), s.frame(), color);   // the mesh library's box (closed, every face out)
}

void emitSoftBox(BuildingMesh& out, const Scope& s, PartId part, const Vec3& color, uint32_t seed) {
    RenderMesh& mesh = partMesh(out, part);
    const Vec3 h = s.size * 0.5;
    const Vec3 c = s.center();
    const Real rad = std::min<Real>(0.2, 0.45 * std::min({h.x, h.y, h.z}));
    auto lin = [](Real v) { return std::pow(std::max<Real>(v, 0), Real(2.2)); };
    const Vec3 light(lin(color.x) * 1.1, lin(color.y) * 1.1, lin(color.z) * 1.1), dark = light * 0.3;
    // seed 0: from where it stands, so a lot's other draws are not disturbed
    if (seed == 0)
        seed = static_cast<uint32_t>(static_cast<int64_t>(std::floor(c.x * 8)) * 73856093LL ^
                                     static_cast<int64_t>(std::floor(c.z * 8)) * 19349663LL) | 1u;
    const Noise noise(seed);
    // about 30 cm cells, so the lumps have vertices to show on
    auto cells = [&](const Vec3& axis) {
        const Real extent = 2.0 * (std::fabs(axis.x) * h.x + std::fabs(axis.y) * h.y + std::fabs(axis.z) * h.z);
        return std::clamp(static_cast<int>(std::ceil(extent / 0.3)), 2, 8);
    };
    // local coords: x along axis[0], y up, z along axis[2]; each face a grid over [-1, 1]^2
    struct Face { Vec3 n, a, b; };
    const Face faces[5] = {{{0, 1, 0}, {1, 0, 0}, {0, 0, 1}}, {{1, 0, 0}, {0, 0, 1}, {0, 1, 0}}, {{-1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
                           {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}}, {{0, 0, -1}, {1, 0, 0}, {0, 1, 0}}};
    for (const Face& f : faces) {
        const uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
        const std::size_t firstIndex = mesh.indices.size();
        const int NU = cells(f.a), NV = cells(f.b);
        for (int j = 0; j <= NV; ++j)
            for (int i = 0; i <= NU; ++i) {
                const Real u = -1 + 2.0 * i / NU, v = -1 + 2.0 * j / NV;
                const Vec3 p = f.n + f.a * u + f.b * v;                      // on the unit cube
                const Vec3 P(p.x * h.x, p.y * h.y, p.z * h.z);                  // on the box (local)
                const Vec3 inner(std::clamp(P.x, -h.x + rad, h.x - rad), std::clamp(P.y, -h.y + rad, h.y - rad),
                                 std::clamp(P.z, -h.z + rad, h.z - rad));
                Vec3 dir = P - inner;
                dir = dir.lengthSquared() > 1e-12 ? normalize(dir) : f.n;
                Vec3 L = inner + dir * rad;                                       // the rounded box
                const Vec3 W0 = c + s.axis[0] * L.x + s.axis[1] * L.y + s.axis[2] * L.z;
                const Real lump = 0.7 * noise.noise3(W0.x * 2.4, W0.y * 2.4, W0.z * 2.4) +
                                  0.3 * noise.noise3(W0.x * 5.9 + 5.1, W0.y * 5.9, W0.z * 5.9 - 2.7);   // leafy, two scales
                const Real amp = std::min<Real>(0.14, 0.3 * std::min({h.x, h.y, h.z}));
                if (L.y > -h.y + 1e-6) L = L + dir * (amp * lump * 1.6);           // lumps, not below the base
                const Vec3 soft = normalize(dir * 0.5 + normalize(Vec3(L.x / (h.x * h.x), L.y / (h.y * h.y), L.z / (h.z * h.z))) * 0.5);
                const Vec3 W = c + s.axis[0] * L.x + s.axis[1] * L.y + s.axis[2] * L.z;
                const Vec3 N3 = normalize(s.axis[0] * soft.x + s.axis[1] * soft.y + s.axis[2] * soft.z);
                const Real t = std::clamp((L.y + h.y) / (2 * h.y), Real(0), Real(1));
                Vertex vx(W, N3, s.axis[0], 0.0f, 0.0f);
                vx.color = (dark + (light - dark) * (0.15 + 0.85 * t)) * (1.0 + 0.35 * lump);   // mottled: lumps catch light, hollows shade
                mesh.vertices.push_back(vx);
            }
        for (int j = 0; j < NV; ++j)
            for (int i = 0; i < NU; ++i) {
                const uint32_t a = base + j * (NU + 1) + i, b = a + 1, cc = a + (NU + 1), d = cc + 1;
                const Vec3 out3 = mesh.vertices[a].normal;
                MeshBuilder::triFacing(mesh, a, b, d, out3);
                MeshBuilder::triFacing(mesh, a, d, cc, out3);
            }
        // Light the LUMPS: blend the smooth mass normal with the lumpy surface's own, so the
        // bumps catch the sun and shade the hollows (the soft normal alone hid them).
        const std::size_t v0 = base, v1 = mesh.vertices.size();
        std::vector<Vec3> geo(v1 - v0, Vec3(0, 0, 0));
        for (std::size_t k = firstIndex; k + 2 < mesh.indices.size(); k += 3) {
            const uint32_t a = mesh.indices[k], b = mesh.indices[k + 1], cc = mesh.indices[k + 2];
            const Vec3 n = cross(mesh.vertices[cc].position - mesh.vertices[a].position,
                                 mesh.vertices[b].position - mesh.vertices[a].position);   // front-facing, as wound above
            for (uint32_t q : {a, b, cc}) geo[q - v0] = geo[q - v0] + n;
        }
        for (std::size_t q = v0; q < v1; ++q) {
            const Vec3& g3 = geo[q - v0];
            if (g3.lengthSquared() < 1e-18) continue;
            Vec3 gn = normalize(g3);
            if (dot(gn, mesh.vertices[q].normal) < 0) gn = gn * -1.0;
            mesh.vertices[q].normal = normalize(gn * 0.6 + mesh.vertices[q].normal * 0.4);
        }
    }
}

void emitShell(BuildingMesh& out, const Scope& s, PartId part, const Vec3& color,
               bool floor, bool ceiling) {
    RenderMesh& mesh = partMesh(out, part);
    for (int side = 0; side < 4; ++side) {
        Face fr = faceOf(s, side);
        MeshBuilder::emitQuad(mesh, fr.at(0, 0), fr.at(fr.width, 0), fr.at(fr.width, fr.height),
                 fr.at(0, fr.height), fr.n, color);
    }
    const Vec3 u = s.axis[1];
    if (floor)
        MeshBuilder::emitQuad(mesh, s.corner(0, 0, 0), s.corner(1, 0, 0), s.corner(1, 0, 1),
                 s.corner(0, 0, 1), u, color);
    if (ceiling)
        MeshBuilder::emitQuad(mesh, s.corner(0, 1, 0), s.corner(1, 1, 0), s.corner(1, 1, 1),
                 s.corner(0, 1, 1), u * -1, color);
}

// A solid parapet: a closed ring of four thin boxes around a footprint
// perimeter, so the roof edge reads as a real wall with thickness from every
// angle (emitShell gives single-sided quads that vanish edge-on / from inside).
// `footOrigin` is the min corner, extents `width` (along r) × `depth` (along f),
// rising `height` from `y`, wall `thick` metres.
void emitParapet(BuildingMesh& out, const Vec3& footOrigin, Real width, Real depth,
                 const Vec3& r, const Vec3& f, Real y, Real height, Real thick,
                 PartId part, const Vec3& color) {
    const Vec3 up(0, 1, 0);
    Real t = std::min(thick, std::min(width, depth) * 0.45);
    Vec3 base(footOrigin.x, y, footOrigin.z);
    // Back (-f) and front (+f) run the full width; left/right fit between them.
    emitBox(out, Scope{base, {r, up, f}, Vec3(width, height, t)}, part, color);
    emitBox(out, Scope{base + f * (depth - t), {r, up, f}, Vec3(width, height, t)},
            part, color);
    emitBox(out, Scope{base + f * t, {r, up, f}, Vec3(t, height, depth - 2 * t)},
            part, color);
    emitBox(out, Scope{base + r * (width - t) + f * t, {r, up, f},
                       Vec3(t, height, depth - 2 * t)}, part, color);
}

std::vector<Scope> splitScope(const Scope& s, int axis, const std::vector<Real>& sizes) {
    std::vector<Scope> out;
    Real total = 0;
    for (Real sz : sizes) total += std::abs(sz);
    Real extent = axisComp(s.size, axis);
    Real cursor = 0;
    for (Real sz : sizes) {
        Real len = (total > 0) ? std::abs(sz) / total * extent : 0;
        Scope child = s;
        child.origin = s.origin + s.axis[axis] * cursor;
        setAxisComp(child.size, axis, len);
        out.push_back(child);
        cursor += len;
    }
    return out;
}

std::vector<Scope> repeatScope(const Scope& s, int axis, Real target) {
    Real extent = axisComp(s.size, axis);
    int n = std::max(1, static_cast<int>(std::lround(extent / std::max(target, Real(0.01)))));
    std::vector<Real> sizes(static_cast<std::size_t>(n), 1.0);
    return splitScope(s, axis, sizes);
}

Scope insetScope(const Scope& s, Real d) {
    Scope o = s;
    Real dx = std::min(d, s.size.x * 0.49);
    Real dz = std::min(d, s.size.z * 0.49);
    o.origin = s.origin + s.axis[0] * dx + s.axis[2] * dz;
    o.size.x = s.size.x - 2 * dx;
    o.size.z = s.size.z - 2 * dz;
    return o;
}

Scope scopeFromFootprint(const Poly2& footprint, Real baseY, Real height,
                         const std::function<bool(const Vec2&)>& cornerOk) {
    OBB2 obb = orientedBoundingBox(footprint);
    // Fit the box INSIDE the footprint: a non-rectangular lot (wedge/trapezoid or
    // corner piece) has an OBB that bulges past the polygon, which would seat the
    // building proud of its lot. Shrink about an interior anchor until all four
    // corners sit inside, so rectangular lots keep full size and skew lots pull in.
    // `cornerOk` folds in the caller's extra constraint (road clearance).
    Vec2 anchor = pointInPolygon(footprint, obb.center) ? obb.center
                                                        : centroid(footprint);
    auto cornersInside = [&](Real s) {
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sy = -1; sy <= 1; sy += 2) {
                Vec2 c = anchor + obb.axis[0] * (obb.half[0] * s * sx)
                                + obb.axis[1] * (obb.half[1] * s * sy);
                if (!pointInPolygon(footprint, c)) return false;
                if (cornerOk && !cornerOk(c)) return false;
            }
        return true;
    };
    Real fit = 1.0;
    if (!cornersInside(1.0)) {
        Real lo = 0.0, hi = 1.0;
        for (int it = 0; it < 16; ++it) {
            Real mid = (lo + hi) * 0.5;
            (cornersInside(mid) ? lo : hi) = mid;
        }
        fit = lo;
    }
    Scope s;
    // Long OBB axis -> forward (facades face the long sides); short -> right.
    int la = obb.longAxis(), sa = 1 - la;
    Vec2 fwd = obb.axis[la], rgt = obb.axis[sa];
    Real fwdHalf = obb.half[la] * fit, rgtHalf = obb.half[sa] * fit;
    s.axis[0] = normalize(Vec3(rgt.x, 0, rgt.y));
    s.axis[1] = Vec3(0, 1, 0);
    s.axis[2] = normalize(Vec3(fwd.x, 0, fwd.y));
    s.size = Vec3(rgtHalf * 2, height, fwdHalf * 2);
    Vec3 centerXZ(anchor.x, baseY, anchor.y);
    s.origin = centerXZ - s.axis[0] * rgtHalf - s.axis[2] * fwdHalf;
    return s;
}

// --- Facade subdivision -----------------------------------------------------

namespace {

// Rear: a residential ground face whose middle bay is a plain SERVICE door (attached buildings' back doors);
// facadeLayout and the emitters read it as Residential everywhere else.
// StairDoor: the wall a stair hugs (Solid: no panes behind the flights) with ONE door, just short of the flight's
// foot -- a campus hall's door onto its quad, whose rear wall is its stair's (stairWallDoorX).
enum class FacadeMode { Residential, Retail, Entrance, Solid, Rear, StairDoor, PartyDoor };   // PartyDoor: a party wall, blank but for the doorway in its middle bay (cells.h)

// A curtain-wall storey (ADR-0040 Pass B): a continuous glass skin, not punched
// windows — an opaque spandrel band hiding the floor slab, vision glass above,
// and a proud steel mullion/transom grid. This is what a glass tower actually
// is (a skin hung off a frame), and it reads far better than flat panels.
// The panes of a facade land in Glass / GlassLit — or, for the ground storey
// of an enterable building, ALL in GlassClear (the lobby shows through).
static void appendGlassParts(BuildingMesh& out, RenderMesh& glass, RenderMesh& glassLit,
                             bool clearPanes) {
    if (clearPanes) {
        // Clear lobby glass is see-through whatever the tower's tint: its own faint colour (the old grey pane).
        for (RenderMesh* m : {&glass, &glassLit})
            MeshBuilder::paint(*m, Vec3(0.18, 0.27, 0.34));
        appendToPart(out, PartId::GlassClear, glass);
        appendToPart(out, PartId::GlassClear, glassLit);
    } else {
        appendToPart(out, PartId::Glass, glass);
        appendToPart(out, PartId::GlassLit, glassLit);
    }
}

namespace {
// The glass by tint (vertex colour on the glass part): 0 keeps the wall-derived grey.
Vec3 curtainGlassColour(uint8_t tint, const Vec3& grey) {
    switch (tint) {
        // The REFLECTANCE (the glass material is white, metallic): what colour the sky comes back in.
        case 1: return Vec3(0.18, 0.32, 0.54);   // blue
        case 2: return Vec3(0.18, 0.42, 0.33);   // green (Lever House)
        case 3: return Vec3(0.42, 0.28, 0.15);   // bronze (Seagram)
        case 4: return Vec3(0.06, 0.07, 0.08);   // smoke, near black
        case 5: return Vec3(0.62, 0.66, 0.70);   // silver, a mirror
        case 6: return Vec3(0.28, 0.36, 0.38);   // clear, pale green-grey
        case 7: return Vec3(0.72, 0.54, 0.18);   // gold (the Toronto bank towers)
        case 8: return Vec3(0.10, 0.38, 0.42);   // teal
        case 9: return Vec3(0.54, 0.31, 0.23);   // copper / rose
        default: return grey;
    }
}
Vec3 curtainMullionColour(uint8_t tone) {
    switch (tone) {
        case 1: return Vec3(0.34, 0.25, 0.16);   // bronze
        case 2: return Vec3(0.06, 0.06, 0.07);   // black
        case 3: return Vec3(0.72, 0.74, 0.77);   // silver
        case 4: return Vec3(0.88, 0.88, 0.86);   // white
        default: return Vec3(0.34, 0.36, 0.40);  // steel
    }
}
}  // namespace

// How far a curtain wall's glass sits behind its mullion grid (the interior's skin is drawn just behind it).
constexpr Real kCurtainGlassIn = 0.10;

namespace {
// The LOUVRE BAND of a mechanical storey across one face: a dark recess with horizontal blades proud of it (the
// intake and exhaust of the plant room behind), a solid sill and head. `full` adds the blades; the far tier keeps
// the dark band and its three lines.
void emitLouvreBand(BuildingMesh& out, const Face& fr, const Vec3& bladeCol, bool full) {
    const Real W = fr.width, H = fr.height;
    if (W < 0.5 || H < 0.5) return;
    RenderMesh m;
    const Real sill = std::min(Real(0.5), H * 0.12), head = std::min(Real(0.35), H * 0.08);
    const Vec3 in = fr.n * -0.18;
    const Vec3 dark(0.13, 0.13, 0.14);
    // The solid sill and head, flush with the face.
    MeshBuilder::emitQuad(m, fr.at(0, 0), fr.at(W, 0), fr.at(W, sill), fr.at(0, sill), fr.n, bladeCol * 0.7);
    MeshBuilder::emitQuad(m, fr.at(0, H - head), fr.at(W, H - head), fr.at(W, H), fr.at(0, H), fr.n, bladeCol * 0.7);
    // The recess and its reveals.
    MeshBuilder::emitQuad(m, fr.at(0, sill) + in, fr.at(W, sill) + in, fr.at(W, H - head) + in, fr.at(0, H - head) + in,
                          fr.n, dark);
    MeshBuilder::emitQuad(m, fr.at(0, sill), fr.at(W, sill), fr.at(W, sill) + in, fr.at(0, sill) + in, fr.v, dark);
    MeshBuilder::emitQuad(m, fr.at(0, H - head) + in, fr.at(W, H - head) + in, fr.at(W, H - head), fr.at(0, H - head),
                          fr.v * -1.0, dark);
    const Real span = H - sill - head;
    const int blades = full ? std::max(3, static_cast<int>(span / 0.32)) : 3;
    for (int k = 0; k < blades; ++k) {
        // Each blade leans out and down: a strip from the recess up to near the face.
        const Real y = sill + span * (k + 0.75) / blades;
        const Vec3 top0 = fr.at(0, y) + in * 0.15, top1 = fr.at(W, y) + in * 0.15;
        const Vec3 bot0 = fr.at(0, y - 0.16) + in * 0.9, bot1 = fr.at(W, y - 0.16) + in * 0.9;
        MeshBuilder::emitQuad(m, bot0, bot1, top1, top0, normalize(fr.n + fr.v * -0.8), bladeCol);
    }
    appendToPart(out, PartId::Detail, m);
}
}  // namespace 
void emitCurtainWallRect(BuildingMesh& out, const Face& fr,
                         const Vec3& /*wallColor: the glass is its own colour now*/,
                         FacadeDetail detail = FacadeDetail::Full,
                         bool clearPanes = false, const CurtainStyle& cs = CurtainStyle{}) {
    Real fh = fr.height, W = fr.width;
    if (W < 0.5 || fh < 0.5) return;
    RenderMesh glass, glassLit, mull;
    Vec3 glassCol = curtainGlassColour(cs.glassTint, glassGrey());
    Vec3 spandrelCol = glassCol * 0.45;          // opaque shadow-box band
    Vec3 mullCol = curtainMullionColour(cs.mullionTone);
    Real spandrelH = cs.spandrelH(fh);

    // Glass sits INSET behind the frame plane; the mullion grid is SOLID
    // geometry — front face + side returns back to the glass — so up close it
    // reads as a frame the panes sit in, not a decal (device feedback).
    const Real glassIn = kCurtainGlassIn;        // glass plane behind the grid
    Vec3 gin = fr.n * (-glassIn);
    // A face too NARROW for a pane (a chamfer's first steps, a setback's sliver face): an opaque metal panel the
    // storey's full height, not a stick-thin window (Glenn, 2026-09-30: "some windows are super skinny").
    if (W < 1.0) {
        MeshBuilder::emitQuad(glass, fr.at(0, 0) + gin, fr.at(W, 0) + gin, fr.at(W, fh) + gin, fr.at(0, fh) + gin, fr.n, spandrelCol);
        appendGlassParts(out, glass, glassLit, clearPanes);
        return;
    }
    MeshBuilder::emitQuad(glass, fr.at(0, 0) + gin, fr.at(W, 0) + gin,
             fr.at(W, spandrelH) + gin, fr.at(0, spandrelH) + gin,
             fr.n, spandrelCol);                 // spandrel (floor-slab band)
    // Vision glass, per BAY (device: "the way it's lit up row by row is
    // odd"). One pane per mullion bay — the same grid the lattice below
    // draws, so a lit cell sits inside a real frame — each lit or dark by the
    // position hash at its own centre, against a per-STOREY occupancy that
    // makes some floors busy and others nearly dark. The first cut lit the
    // whole storey-face from one hash at x = 0: every lit floor was a
    // full-width band (`curtain_wall_lights_vary_within_a_storey`). The
    // spandrel band stays dark. Flat (LOD1) runs this same loop, so the two
    // detail levels light the same offices.
    const int bays = cs.bays(W);
    const Real occupancy = litStoreyOccupancy(fr.at(0, spandrelH));
    for (int b = 0; b < bays; ++b) {
        const Real x0 = W * b / bays, x1 = W * (b + 1) / bays;
        const Vec3 bayAnchor = fr.at((x0 + x1) * 0.5, spandrelH);
        const bool litBay = litOfficeBay(bayAnchor, occupancy);
        RenderMesh& vision = litBay ? glassLit : glass;
        const std::size_t pv0 = vision.vertices.size();
        MeshBuilder::emitQuad(vision, fr.at(x0, spandrelH) + gin, fr.at(x1, spandrelH) + gin,
                 fr.at(x1, fh) + gin, fr.at(x0, fh) + gin, fr.n,
                 litBay ? litPaneColour(glassCol, bayAnchor, true) : glassCol);
        roomUV(vision, pv0, fr);
    }
    const Real proud = 0.06;                     // grid stands proud of the wall
    Vec3 outv = fr.n * proud;
    const Real mw = 0.09;
    // FINS: a deep vertical blade every `fins` bays (111 W 57th's ribs, a modern glass tower's shading fins),
    // standing well proud of the grid -- they catch the light and break a glass face into strips.
    if (cs.fins > 0) {
        const Real finOut = 0.42, finW = 0.12;
        const Vec3 fo = fr.n * finOut;
        for (int b = 0; b <= bays; b += cs.fins) {
            const Real x = std::min(std::max(b * W / bays, finW * 0.5), W - finW * 0.5);
            const Real a0 = x - finW * 0.5, a1 = x + finW * 0.5;
            MeshBuilder::emitQuad(mull, fr.at(a0, 0) + fo, fr.at(a1, 0) + fo, fr.at(a1, fh) + fo, fr.at(a0, fh) + fo, fr.n, mullCol);
            MeshBuilder::emitQuad(mull, fr.at(a0, 0) + outv, fr.at(a0, 0) + fo, fr.at(a0, fh) + fo, fr.at(a0, fh) + outv, fr.h * -1, mullCol);
            MeshBuilder::emitQuad(mull, fr.at(a1, 0) + outv, fr.at(a1, 0) + fo, fr.at(a1, fh) + fo, fr.at(a1, fh) + outv, fr.h, mullCol);
        }
    }
    const int cells = cs.diagrid > 0 ? std::max(1, static_cast<int>(std::lround(static_cast<Real>(bays) / cs.diagrid))) : 0;
    // FLAT (LOD1): the grid's bars are under a pixel wide and most of the triangles. The storey's two transoms are gathered
    // into one band along the spandrel line, which keeps the face's tone (measured beside the full face, 2026-12-28: the
    // uprights gathered in as well came out twice too bright); a diagrid, wide enough to read, keeps its members, flat.
    if (detail == FacadeDetail::Flat) {
        // a bar's depth shows at its side: by the mean of tan(angle) over a face seen up to 60 degrees off square
        constexpr Real kSideSeen = 0.66;
        const Vec3 on = fr.n * 0.02;
        const Real band = std::min(2 * mw, fh * 0.5);
        if (cells > 0) {
            const Real half = (mw * 1.8 + (proud + glassIn) * kSideSeen) * 0.5;
            const auto member = [&](Real x0, Real x1) {
                const Real run = std::hypot(x1 - x0, fh), dx = half * run / fh;   // (its width, along the storey line)
                const auto in = [&](Real x) { return std::clamp(x, Real(0), W); };
                MeshBuilder::emitQuad(mull, fr.at(in(x0 - dx), 0) + on, fr.at(in(x0 + dx), 0) + on, fr.at(in(x1 + dx), fh) + on, fr.at(in(x1 - dx), fh) + on, fr.n, mullCol);
            };
            for (int k = 0; k < cells; ++k) {
                member(W * k / cells, W * (k + 1) / cells);
                member(W * (k + 1) / cells, W * k / cells);
            }
        }
        const Real y0 = std::clamp(spandrelH - band * 0.5, Real(0), fh - band);
        MeshBuilder::emitQuad(mull, fr.at(0, y0) + on, fr.at(W, y0) + on, fr.at(W, y0 + band) + on, fr.at(0, y0 + band) + on, fr.n, mullCol);
        appendGlassParts(out, glass, glassLit, clearPanes);
        appendToPart(out, PartId::Detail, mull);
        return;
    }
    // A solid BAR on the facade: front face + both side returns down to the
    // glass plane (vertical bars get left/right cheeks, horizontal get top/
    // bottom), so the lattice has real depth from any angle.
    auto bar = [&](Real a0, Real b0, Real a1, Real b1, bool vertical) {
        MeshBuilder::emitQuad(mull, fr.at(a0, b0) + outv, fr.at(a1, b0) + outv,
                 fr.at(a1, b1) + outv, fr.at(a0, b1) + outv, fr.n, mullCol);
        if (vertical) {
            MeshBuilder::emitQuad(mull, fr.at(a0, b0) + gin, fr.at(a0, b0) + outv,
                     fr.at(a0, b1) + outv, fr.at(a0, b1) + gin, fr.h * -1, mullCol);
            MeshBuilder::emitQuad(mull, fr.at(a1, b0) + gin, fr.at(a1, b0) + outv,
                     fr.at(a1, b1) + outv, fr.at(a1, b1) + gin, fr.h, mullCol);
        } else {
            MeshBuilder::emitQuad(mull, fr.at(a0, b1) + gin, fr.at(a1, b1) + gin,
                     fr.at(a1, b1) + outv, fr.at(a0, b1) + outv, fr.v, mullCol);
            MeshBuilder::emitQuad(mull, fr.at(a0, b0) + outv, fr.at(a1, b0) + outv,
                     fr.at(a1, b0) + gin, fr.at(a0, b0) + gin, fr.v * -1, mullCol);
        }
    };
    if (cs.diagrid > 0) {
        // THE DIAGRID: diagonal members crossing every `diagrid` bays, the face's full height, in place of the
        // verticals -- each a bar along its own line standing proud of the glass, with its two returns
        const Real dw = mw * 1.8;
        auto diag = [&](Real x0, Real y0, Real x1, Real y1) {
            const Vec3 a = fr.at(x0, y0), b = fr.at(x1, y1);
            const Vec3 along = b - a;
            if (along.lengthSquared() < 1e-8) return;
            const Vec3 across = normalize(cross(fr.n, along)) * (dw * 0.5);
            MeshBuilder::emitQuad(mull, a - across + outv, b - across + outv, b + across + outv, a + across + outv, fr.n, mullCol);
            MeshBuilder::emitQuad(mull, a - across + gin, a - across + outv, b - across + outv, b - across + gin, normalize(across) * -1.0, mullCol);
            MeshBuilder::emitQuad(mull, a + across + outv, a + across + gin, b + across + gin, b + across + outv, normalize(across), mullCol);
        };
        for (int k = 0; k < cells; ++k) {
            const Real x0 = W * k / cells, x1 = W * (k + 1) / cells;
            diag(x0, 0, x1, fh);
            diag(x1, 0, x0, fh);
        }
        bar(0, 0, mw, fh, true);                 // the face's own edges keep a post
        bar(W - mw, 0, W, fh, true);
    } else {
        for (int b = 0; b <= bays; ++b) {            // vertical mullions (the pane grid)
            Real x = std::min(std::max(b * W / bays, mw * 0.5), W - mw * 0.5);
            bar(x - mw * 0.5, 0, x + mw * 0.5, fh, true);
        }
    }
    for (Real ty : {spandrelH, fh - 0.04}) {     // transoms (spandrel line + head)
        Real t0 = std::max(Real(0), ty - mw * 0.5), t1 = std::min(fh, ty + mw * 0.5);
        bar(0, t0, W, t1, false);
    }
    appendGlassParts(out, glass, glassLit, clearPanes);
    appendToPart(out, PartId::Detail, mull);     // mullions read as metal detail
}
// Subdivide one face into window bays. Wall margins around each window read as
// mullions/piers; the window is recessed by `inset` (Glass). In Entrance mode the
// centre bay is a real door-height opening (no fill) so the shell is enterable.
// Works on a bare Face so BOTH massing paths share it: the box grammar
// (faceOf a storey scope) and the floorplan grammar (one rect per plan edge).
// The facade LAYOUT: the bay grid plus every opening's span and sill/head, as
// the splitter decides them — computed ONCE and consumed by BOTH the full
// emitter and the flat LOD1 emitter (city-render-perf R2), so two detail
// levels can never disagree about where a window or the door sits. This is the
// blueprint model's first in-engine step (lot-system-plan §15.2): an opening
// is a span along the wall plus a sill/head, decided before any geometry.
struct BayOpening {
    Real x0 = 0, x1 = 0;      // the bay's span along the face
    Real wx0 = 0, wx1 = 0;    // the opening's span
    Real sill = 0, head = 0;  // vertical extent (arches rise inside this box)
    Real rise = 0;            // arch rise; 0 = a flat head. `head` is the APEX,
                              // so the springline is head - rise and the
                              // sill..head box is the arch's bounding box.
    bool entrance = false;    // this opening is the door
    bool shopDoor = false;    // ...a SHOP's own street door (buildings: shops), not the building's entrance
    bool balcony = false;     // a pair of glass doors onto a balcony (balconyDoors)
    bool backDoor = false;    // ...the building's rear service door (FacadeMode::Rear)
};
// A SHOP on a storefront face (Glenn, 2026-10-01: "I'm still waiting to see these small shops"): bays b0..b1
// (inclusive), its door in bay `door`, its trade.
struct ShopUnit { int b0 = 0, b1 = 0, door = 0; uint8_t type = 0; };
constexpr Real kShopHead = 3.45;   // a storefront's glazing head; its fascia sign sits just above
struct FacadeLayout {
    std::vector<ShopUnit> shops;   // the storefront face's shops (empty elsewhere)
    int bays = 1;
    Real bw = 0;
    bool retailish = false;
    std::vector<BayOpening> open;
};

// How many windows make a group on this face (M3): the building's windowGroup on its punched residential faces
// with flat heads; 1 on storefronts, clerestories and arched windows.
static int windowGroupOf(const BuildingParams& p, FacadeMode mode, bool retailish) {
    if (mode != FacadeMode::Residential || retailish || p.window.head != OpeningStyle::Head::Flat) return 1;
    return std::clamp(static_cast<int>(p.windowGroup), 1, 3);
}

static FacadeLayout facadeLayout(const Face& fr, FacadeMode mode,
                                 const BuildingParams& p) {
    FacadeLayout L;
    const bool rear = mode == FacadeMode::Rear;
    if (rear) mode = FacadeMode::Residential;
    const bool stairDoor = mode == FacadeMode::StairDoor;
    const bool partyDoor = mode == FacadeMode::PartyDoor;
    if (stairDoor) mode = FacadeMode::Solid;
    L.bays = std::max(1, static_cast<int>(std::lround(fr.width / std::max(p.bayWidth, Real(0.5)))));
    L.bw = fr.width / L.bays;
    const Real bw = L.bw;
    const Real fh = fr.height;

    Real sill, head, margin;
    // The entrance face's non-door bays match the OTHER ground faces (retail
    // storefronts when groundRetail) — the front used to wear small residential
    // windows while the other three sides had tall shopfronts (device feedback).
    L.retailish = (mode == FacadeMode::Retail) ||
                  (mode == FacadeMode::Entrance && p.groundRetail);
    if (mode == FacadeMode::Solid) {           // warehouse: small high clerestory
        sill = fh * 0.66; head = fh * 0.84; margin = std::min(bw * 0.36, Real(1.4));
    } else {
        sill = L.retailish ? 0.4 : human::WINDOW_SILL;
        head = std::min(fh - 0.4, L.retailish ? fh - 0.4 : human::WINDOW_HEAD);
        // An OFFICE storey's window (buildings M3): a building of office-height storeys (3.6 m and up, M1) glazes
        // its storey, not a flat's 1.5 m opening -- sill at desk height, head under the ceiling void.
        if (!L.retailish && p.floorHeight >= 3.6) {
            sill = 0.75;
            head = fh - std::max(Real(0.55), fh * 0.15);
        }
        // A CONSTANT window module across every face (the piers absorb the slack),
        // so a wide face and a narrow one show the same window size, not different
        // ones (ADR-0040). Width is the bay minus piers, clamped PORTRAIT: the
        // opening is 1.5 m tall (sill->head), so the width cap stays under it —
        // windows read taller than wide (device feedback). Arched heads go
        // narrower still: the classic French window is tall and slim, and the
        // slimmer span also steepens the arc so the arch reads.
        const bool arched = mode == FacadeMode::Residential &&
                            p.window.head != OpeningStyle::Head::Flat;
        Real winW = std::min(arched ? Real(1.20) : Real(1.45),
                             std::max(Real(0.8), bw - 0.8));
        // A STOREFRONT is glazed nearly bay to bay (slim piers), its head under the shop's fascia sign -- not a
        // flat's portrait window: on a tall lobby storey those read as slits (Glenn's first look at the shops).
        if (L.retailish) {
            winW = std::max(Real(0.8), bw - 0.3);
            head = std::min(fh - 0.4, kShopHead);
        }
        margin = (bw - winW) * 0.5;
    }
    bool balconied = false;   // (this face's windows are doors onto balconies)
    // A FACADE KIT states its own openings (facade_kits.lua): one wide window between two piers, a shopfront pier to pier
    if (const FacadeKit* kit = facadeKit(p.facadeKit); kit != nullptr && mode != FacadeMode::Solid) {
        const Real pier = L.retailish ? kit->shopPier : kit->pier;
        margin = std::min(pier, bw * 0.6) * 0.5;
        if (!L.retailish && p.window.head == OpeningStyle::Head::Round) margin = std::max(margin, (bw - kit->roundMax) * 0.5);
        balconied = kit->balcony > 0 && p.balconies && fr.upper && mode == FacadeMode::Residential &&
                    fr.n.x * p.faceDir.x + fr.n.z * p.faceDir.z > 0.3;
        if (!L.retailish) { sill = kit->sill; head = std::min(fh - kit->headDrop, kit->sill + kit->windowMax); }
    }
    if (head <= sill) { head = fh * 0.75; sill = fh * 0.2; }

    const int centreBay = L.bays / 2;
    const int group = windowGroupOf(p, mode, L.retailish);
    // THE SHOPS of a storefront face: its bays grouped into units of two or three, each with its own door, the
    // building's entrance bay and its neighbours kept for the lobby. Seeded by the face's own corner, so the
    // facade, its far tier and the interior read the same shops -- by its corner IN PLAN: the facade and the interior
    // grow at the building's world base, the signs and the sim's places (shopFrontsOf) at 0, and with the height in
    // the hash a pharmacy's sign stood over a bookshop's shelves.
    // (a HOTEL's entrance face is all lobby -- its reception behind the glass, no shop -- ADR-0170)
    const bool hotelFront = p.civicRooms == 17 && mode == FacadeMode::Entrance;
    if (L.retailish && p.groundRetail && !p.campus && p.walkableGround && L.bays >= 2 && mode != FacadeMode::Solid &&
        !hotelFront) {   // (a campus building: no shops)
        ProcRng h(positionHash(Vec3(fr.bl.x + 0.13, 0.0, fr.bl.z + 0.29)) ^ static_cast<uint32_t>(p.seed));
        auto next = [&]() { return h.bits(); };
        const int lobby = mode == FacadeMode::Entrance ? centreBay : -100;
        auto inLobby = [&](int b) { return b >= lobby - 1 && b <= lobby + 1; };
        int b = 0;
        while (b < L.bays) {
            if (inLobby(b)) { ++b; continue; }
            int run = 0;
            while (b + run < L.bays && !inLobby(b + run)) ++run;
            // Cut this run into units: the TRADE first (from the building's shop mix), then its own width -- a club
            // 3-5 bays, a restaurant 2-4, a bar or a cafe 2 (trades.h; a single bay left joins its neighbour).
            int s = b;
            while (s < b + run) {
                const int left = b + run - s;
                if (left < 2) {   // a lone bay: grow the previous unit over it, else leave it to the lobby
                    if (!L.shops.empty() && L.shops.back().b1 == s - 1) L.shops.back().b1 = s;
                    break;
                }
                const uint8_t trade = pickTrade(next(), left, p.shopMix);
                const uint32_t gBits = next();
                const int g = tradeBays(trade, left, gBits);
                ShopUnit u;
                u.b0 = s; u.b1 = s + g - 1;
                u.door = g >= 3 ? s + g / 2 : s + static_cast<int>(next() % 2u);
                u.type = trade;
                // A KONBINI: two in three grocers -- read off the unit's last draw, never drawing again, so every
                // other unit on the street stays what it was
                if (trade == 1 && ((gBits >> 9) + static_cast<uint32_t>(s)) % 3u != 0) u.type = 16;
                L.shops.push_back(u);
                s += g;
            }
            b += run;
        }
    }
    auto isShopDoor = [&](int b) {
        for (const ShopUnit& u : L.shops) if (u.door == b) return true;
        return false;
    };
    for (int b = 0; b < L.bays; ++b) {
        BayOpening o;
        o.x0 = b * bw; o.x1 = (b + 1) * bw;
        o.entrance = (mode == FacadeMode::Entrance && b == centreBay);
        if (isShopDoor(b)) { o.entrance = true; o.shopDoor = true; }
        // the back door: the middle bay, or with a fire escape the END bay, so the stair has the rest of the wall
        // for a walkable pitch
        if (rear && b == (p.fireEscape && L.bays >= 3 ? 0 : centreBay) && fr.width >= 1.6) {
            o.entrance = true;
            o.backDoor = true;
        }
        // the stair wall's one door: the bay holding stairWallDoorX
        if (stairDoor && fr.width >= 1.6 &&
            b == std::clamp(static_cast<int>(stairWallDoorX(fr.width, p) / bw), 0, L.bays - 1)) {
            o.entrance = true;
            o.backDoor = true;
        }
        // the party wall's doorway: the middle bay, the same bay the cell behind cuts (one layout, one bay width)
        if (partyDoor && fr.width >= 1.6 && b == centreBay) {
            o.entrance = true;
            o.backDoor = true;
        }
        o.wx0 = o.x0 + margin; o.wx1 = o.x1 - margin;       // window/opening span
        if (group > 1) {
            // GROUPED windows (M3): a slim mullion inside the group, a broad pier at its ends.
            const bool first = b % group == 0, last = b % group == group - 1 || b == L.bays - 1;
            const Real outer = std::max(Real(0.3), margin * 1.25);
            o.wx0 = o.x0 + (first ? outer : 0.08);
            o.wx1 = o.x1 - (last ? outer : 0.08);
        }
        o.balcony = balconied && !o.entrance && o.wx1 - o.wx0 >= 1.0;
        o.sill = o.entrance || o.balcony ? 0.0 : sill;
        o.head = o.entrance ? std::min(human::DOOR_HEIGHT, fh - 0.3) : head;
        if (o.entrance) {
            Real dw = std::min(human::DOOR_WIDTH, bw - 0.4);
            Real cx = (o.x0 + o.x1) * 0.5;
            o.wx0 = cx - dw * 0.5; o.wx1 = cx + dw * 0.5;
        }
        // TOO NARROW TO BE A WINDOW (Glenn: "some windows are super skinny"): a face narrower than a window
        // module, or an opening squeezed under 0.55 m, is BLANK -- solid wall. Encoded as a zero-height opening at
        // mid-storey, so every reader (the facade, its far tier, the inner wall) fills the bay with wall unchanged.
        // ...and a BIG BOX's walls are blank but for its doors (the sign and the entry glazing dress the front), as is
        // a campus hall's stair wall but for its quad door (no pane behind the flights)
        const bool blind = fr.blind1 > fr.blind0 && o.x0 < fr.blind1 && o.x1 > fr.blind0;   // (a stair climbs behind it)
        if (!o.entrance && (blind || fr.width < 1.2 || o.wx1 - o.wx0 < 0.55 || p.bigBox || stairDoor || partyDoor)) {
            const Real mid = (o.x0 + o.x1) * 0.5;
            o.wx0 = o.wx1 = mid;
            o.balcony = false;
            o.sill = o.head = fh * 0.5;
            o.rise = 0;
            L.open.push_back(o);
            continue;
        }
        // THE ARCH, decided here and nowhere else. It used to be worked out
        // inside the full facade emitter, so the inner wall and the flat
        // tier cut a plain rectangle: an arched window was square from
        // inside and square from across the street (Glenn, 2026-09-15).
        if (!o.entrance && mode == FacadeMode::Residential &&
            p.window.head != OpeningStyle::Head::Flat) {
            const Real span = o.wx1 - o.wx0;
            Real r = p.window.head == OpeningStyle::Head::Round
                         ? span * 0.5
                         : span * std::min(Real(0.5), std::max(Real(0.12), p.window.archRise));
            if (o.head - r < o.sill + 0.35) r = 0;   // too squat to read as an arch
            o.rise = r;
        }
        L.open.push_back(o);
    }
    return L;
}

// THE GROUND STOREY'S MODE on edge `e` -- what the exterior draws there, and so where the shops and their doors
// are: the entrance edge is the Entrance, a vehicle-bay front or the stair's wall carries no openings to speak of
// (Solid), a storefront edge that does not face the street (retailStreetOnly) is a plain wall. One answer for the
// exterior, its far tier, the interior's colliders and its shops.
}  // namespace (the two below are declared in the header)

// The party wall edge `e` lies on, -1 for none.
bool onPartyLine(const Poly2& plan, std::size_t e, const Vec2& N, Real at) {
    const std::size_t n = plan.size();
    if (n < 3) return false;
    const Vec2 a = plan[e % n], b = plan[(e + 1) % n];
    const Vec2 d = b - a;
    const Real len = d.length();
    if (len < 1e-6) return false;
    const Vec2 nrm(d.y / len, -d.x / len);   // CCW plan: outward
    return dot(nrm, N) >= 0.98 && std::fabs(dot(a, N) - at) < 0.35 && std::fabs(dot(b, N) - at) < 0.35;
}

static int partyWallOf(const Poly2& plan, const BuildingParams& params, std::size_t e) {
    if (params.partyWalls == 0) return -1;
    for (int k = 0; k < std::min<int>(params.partyWalls, 4); ++k)
        if (onPartyLine(plan, e, params.partyN[k], params.partyAt[k])) return k;
    return -1;
}

bool addPartyWall(BuildingParams& params, const Vec2& n, Real at, int top, Real tol) {
    for (int k = 0; k < params.partyWalls; ++k)
        if (dot(params.partyN[k], n) > 0.999 && std::fabs(params.partyAt[k] - at) < tol) {
            params.partyTop[k] = (top == 0 || params.partyTop[k] == 0) ? int16_t(0) : static_cast<int16_t>(std::max<int>(params.partyTop[k], top));
            return true;
        }
    if (params.partyWalls >= 4) return false;
    const int k = params.partyWalls++;
    params.partyN[k] = n;
    params.partyAt[k] = at;
    params.partyTop[k] = static_cast<int16_t>(top);
    return true;
}

int partyTopAgainst(const std::vector<StoreyPlan>& storeys, int floors, Real baseY, Real against, const Vec2& n, Real at) {
    // the building's own storeys, the ground's 0 to the top one's `floors` (the plans run on past them: a roof
    // exit's bulkhead). (ADR-0272: the lot pass's copy never looked at the top storey, so a building one storey
    // taller than its neighbour kept a blank wall to the roof; the complex's rule gave it its windows.)
    floors = std::min(static_cast<int>(storeys.size()) - 1, floors);
    int top = 1;
    for (int s = 1; s <= floors; ++s)
        if (baseY + storeys[s].y0 + kPartySill < against) top = s;
    if (top >= floors) return 0;
    // ...and a storey above it still stands on the line, or there is no wall up there to take a window (a setback)
    for (int s = top + 1; s <= floors; ++s) {
        Poly2 cp = storeys[s].plan;
        ensureCCW(cp);
        for (std::size_t e = 0; e < cp.size(); ++e)
            if (onPartyLine(cp, e, n, at)) return top;
    }
    return 0;
}

bool partyEdge(const Poly2& plan, const BuildingParams& params, std::size_t e, int storey) {
    const int k = partyWallOf(plan, params, e);
    if (k < 0) return false;
    if (storey >= 0 && params.partyTop[k] > 0 && storey > params.partyTop[k]) return false;   // above the neighbour's roof
    return true;
}

bool partyDoorEdge(const Poly2& plan, const BuildingParams& params, std::size_t e) {
    const int k = partyWallOf(plan, params, e);
    return k >= 0 && ((params.partyDoors >> k) & 1u) != 0;
}

bool partyOpenAt(const Poly2& plan, const BuildingParams& params, std::size_t e, int storey, Vec2& o0, Vec2& o1) {
    const int k = partyWallOf(plan, params, e);
    if (k < 0 || params.partyOpenK1[k] < params.partyOpenK0[k]) return false;
    if (storey >= 0 && (storey < params.partyOpenK0[k] || storey > params.partyOpenK1[k])) return false;
    const std::size_t n = plan.size();
    const Vec2 a = plan[e % n], b = plan[(e + 1) % n];
    const Real L = (b - a).length();
    if (L < 1e-6) return false;
    const Vec2 d = (b - a) * (1.0 / L);
    const Vec2 tangent(-params.partyN[k].y, params.partyN[k].x);   // along a CCW plan's edge on that wall
    const Real ta = dot(a, tangent), tb = dot(b, tangent);
    const Real lo = std::min(ta, tb), hi = std::max(ta, tb);
    const Real t0 = std::max(lo, std::min(params.partyOpen0[k], params.partyOpen1[k]));
    const Real t1 = std::min(hi, std::max(params.partyOpen0[k], params.partyOpen1[k]));
    if (t1 - t0 < 0.5) return false;
    auto at = [&](Real t) { return a + d * (std::fabs(tb - ta) > 1e-9 ? (t - ta) / (tb - ta) * L : Real(0)); };
    o0 = at(t0);
    o1 = at(t1);
    if (dot(o1 - o0, d) < 0) std::swap(o0, o1);
    return true;
}

std::vector<WallCut> wallCuts(const Poly2& planIn, const BuildingParams& params, Real baseY) {
    std::vector<WallCut> out;
    if (planIn.size() < 3) return out;
    Poly2 plan = planIn;
    ensureCCW(plan);
    auto floorOf = [&](int k) { return k <= 0 ? Real(0) : params.groundHeight + (k - 1) * params.floorHeight; };
    for (const LinkDoor& ld : linkDoors(plan, params, -1, baseY)) {
        WallCut c;
        c.edge = ld.edge;
        c.a = ld.a;
        c.b = ld.b;
        c.y0 = ld.y0;
        c.y1 = ld.y0 + std::min(ld.h - 0.3, human::DOOR_HEIGHT);
        c.link = true;
        out.push_back(c);
    }
    for (std::size_t e = 0; e < plan.size(); ++e) {
        const int k = partyWallOf(plan, params, e);
        if (k < 0 || params.partyOpenK1[k] < params.partyOpenK0[k]) continue;
        Vec2 o0, o1;
        if (!partyOpenAt(plan, params, e, -1, o0, o1)) continue;
        WallCut c;
        c.edge = e;
        c.a = o0;
        c.b = o1;
        c.y0 = baseY + floorOf(params.partyOpenK0[k]);
        c.y1 = baseY + std::min(floorOf(params.partyOpenK1[k] + 1), floorOf(params.floors + 1));
        if (c.y1 - c.y0 < 0.5) continue;
        out.push_back(c);
    }
    return out;
}

int linkEdge(const Poly2& plan, const BuildingParams& params, std::size_t e, int storey) {
    if (params.links == 0 || plan.size() < 3 || e >= plan.size()) return -1;
    const Vec2 a = plan[e], b = plan[(e + 1) % plan.size()];
    const Real L = (b - a).length();
    if (L < 1e-6) return -1;
    const Vec2 d = (b - a) * (1.0 / L);
    const Vec2 nrm(d.y, -d.x);
    for (int k = 0; k < std::min<int>(2, params.links); ++k) {
        if (params.linkStorey[k] != storey) continue;
        if (dot(params.linkN[k], nrm) < 0.999) continue;
        if (std::fabs(dot(nrm, a) - dot(params.linkN[k], params.linkC[k])) > 0.3) continue;
        const Real t = dot(params.linkC[k] - a, d);
        if (t < 0.5 || t > L - 0.5) continue;
        return k;
    }
    return -1;
}

std::vector<LinkDoor> linkDoors(const Poly2& planIn, const BuildingParams& params, int storey, Real baseY) {
    std::vector<LinkDoor> out;
    if (params.links == 0 || planIn.size() < 3) return out;
    Poly2 plan = planIn;
    ensureCCW(plan);
    for (std::size_t e = 0; e < plan.size(); ++e) {
        for (int k = 0; k < std::min<int>(2, params.links); ++k) {
            const int st = params.linkStorey[k];
            if (storey >= 0 && st != storey) continue;
            if (linkEdge(plan, params, e, st) != k) continue;
            const Vec2 a = plan[e], b = plan[(e + 1) % plan.size()];
            const Vec2 d = normalize(b - a);
            const Real L = (b - a).length();
            const Real w = std::min(std::max(Real(1.2), params.linkW[k]), L - 1.0);
            const Real t = std::clamp(dot(params.linkC[k] - a, d), w * 0.5 + 0.5, L - w * 0.5 - 0.5);
            LinkDoor ld;
            ld.edge = e;
            ld.a = a + d * (t - w * 0.5);
            ld.b = a + d * (t + w * 0.5);
            ld.n = Vec2(d.y, -d.x);
            ld.storey = st;
            ld.y0 = baseY + (st <= 0 ? Real(0) : params.groundHeight + (st - 1) * params.floorHeight);
            ld.h = st <= 0 ? params.groundHeight : params.floorHeight;
            ld.len = std::max(Real(0), params.linkLen[k]);
            ld.w = w;
            if (ld.len > 0.5) {
                ld.bridge = {ld.a, ld.b, ld.b + ld.n * ld.len, ld.a + ld.n * ld.len};
                ensureCCW(ld.bridge);
            }
            out.push_back(ld);
        }
    }
    return out;
}

// Where along a stair's wall (from its first corner, CCW) the stair-wall door stands: a metre short of the flight's
// foot. interiorLayout centres the flight on the wall -- its run (from the ground storey's risers) plus a metre's
// arrival -- so this needs only the wall's length and the params.
Real stairWallDoorX(Real wallLen, const BuildingParams& params) {
    const int risers = std::max(3, static_cast<int>(std::ceil(params.groundHeight / 0.28)));
    const Real wellLen = (risers - 1) * Real(0.25) + 1.0;
    return std::max(Real(0.9), (wallLen - wellLen) * 0.5 - 1.0);
}

bool campusQuadDoor(const Poly2& planIn, const BuildingParams& params, std::size_t entranceEdge, Vec2& centre, Vec2& outward) {
    if (!params.campus || !params.backDoor || planIn.size() < 3) return false;
    Poly2 plan = planIn;
    ensureCCW(plan);
    const std::size_t re = rearEdgeOf(plan, params);
    if (re >= plan.size()) return false;
    const Vec2 a = plan[re], b = plan[(re + 1) % plan.size()];
    const Real W = (b - a).length();
    if (W < 1.6) return false;
    const Vec2 d = (b - a) * (1.0 / W);
    outward = Vec2(d.y, -d.x);
    const InteriorLayout il = interiorLayout(plan, params, entranceEdge);
    const int bays = std::max(1, static_cast<int>(std::lround(W / std::max(params.bayWidth, Real(0.5)))));
    const Real bw = W / bays;
    int bay = bays / 2;   // the rear face's middle bay (FacadeMode::Rear)
    if (il.hasStair && il.edge == re) bay = std::clamp(static_cast<int>(stairWallDoorX(W, params) / bw), 0, bays - 1);
    centre = a + d * ((bay + 0.5) * bw);
    return true;
}

std::size_t rearEdgeOf(const Poly2& plan, const BuildingParams& params) {
    std::size_t best = plan.size();
    Real bestLen = 0;
    for (std::size_t i = 0; i < plan.size(); ++i) {
        const Vec2 d = plan[(i + 1) % plan.size()] - plan[i];
        const Real len = d.length();
        if (len < 2.0 || len <= bestLen) continue;
        const Vec2 nrm(d.y / len, -d.x / len);
        if (nrm.x * params.faceDir.x + nrm.y * params.faceDir.z > -0.7) continue;
        if (partyEdge(plan, params, i)) continue;
        best = i;
        bestLen = len;
    }
    return best;
}

namespace {

// THE STAIR'S STRETCH of the wall it climbs along: no window there, its flights would cross the panes. The rest of the
// wall keeps its windows (the whole wall was blank: twenty metres of it, on a villa).
static void blindAtStair(Face& fr, const InteriorLayout& il) {
    const Real x = dot(il.stairFoot - Vec2(fr.bl.x, fr.bl.z), Vec2(fr.h.x, fr.h.z));
    const Real way = dot(il.stairDir, Vec2(fr.h.x, fr.h.z)) >= 0 ? 1.0 : -1.0;
    const Real end = x + way * (il.run + 1.0);
    fr.blind0 = std::min(x, end) - 0.2;
    fr.blind1 = std::max(x, end) + 0.2;
}
// Edge `e` of the ground storey, and of an upper one whose stair is `on` (runOn; null: none).
static Face groundFace(const Poly2& plan, const BuildingParams& params, std::size_t e, Real y, Real h, std::size_t entranceEdge) {
    Face fr = Face::ofEdge(plan, e, y, h);
    if (params.openDoorway && e != entranceEdge && !params.curtainWall)
        if (const InteriorLayout il = interiorLayout(plan, params, entranceEdge); il.hasStair && il.edge == e) {
            blindAtStair(fr, il);
            if (params.groundRetail) { fr.blind0 = 0; fr.blind1 = fr.width; }   // (a shop's shelves want that wall)
        }
    return fr;
}
static Face upperFace(const Poly2& plan, const StairRun* on, std::size_t e, Real y, Real h) {
    Face fr = Face::ofEdge(plan, e, y, h);
    fr.upper = true;
    if (on != nullptr && on->sides == plan.size() && on->il.edge == e) blindAtStair(fr, on->il);
    return fr;
}

static FacadeMode groundModeFor(const Poly2& plan, const BuildingParams& params, std::size_t e,
                                std::size_t entranceEdge) {
    if (e == entranceEdge && params.groundBays > 0) return FacadeMode::Solid;
    // A PARTY WALL has nothing in it: the neighbour stands against it -- but for the doorway through to a cell
    // behind it (a bundle's inner tube: partyDoors).
    if (e != entranceEdge && partyEdge(plan, params, e)) return partyDoorEdge(plan, params, e) ? FacadeMode::PartyDoor : FacadeMode::Solid;
    const FacadeMode base = params.solidFacade ? FacadeMode::Solid
                          : params.groundRetail ? FacadeMode::Retail
                                                : FacadeMode::Residential;
    FacadeMode mode = (e == entranceEdge && params.walkableGround) ? FacadeMode::Entrance : base;
    if (params.openDoorway && e != entranceEdge) {
        const InteriorLayout il = interiorLayout(plan, params, entranceEdge);
        // a campus hall's stair hugs its rear wall -- the one facing the quad: blank still, but with its quad door
        if (il.hasStair && e == il.edge)
            return params.campus && params.backDoor && e == rearEdgeOf(plan, params) ? FacadeMode::StairDoor
                 : params.solidFacade || params.curtainWall ? FacadeMode::Solid : FacadeMode::Residential;   // (its windows clear of the flight: groundFace)
    }
    if (mode == FacadeMode::Retail && params.retailStreetOnly) {
        const Vec2 a = plan[e], b = plan[(e + 1) % plan.size()];
        const Vec2 d = normalize(b - a);
        const Vec2 nrm(d.y, -d.x);
        if (nrm.x * params.faceDir.x + nrm.y * params.faceDir.z < 0.35) mode = FacadeMode::Residential;
    }
    if (mode == FacadeMode::Retail && params.openDoorway && coreAgainstWall(plan, params, e, entranceEdge)) mode = FacadeMode::Residential;
    // The BACK DOOR: the rear face's middle bay, out to the yard (attached buildings).
    if (params.backDoor && params.walkableGround && e != entranceEdge && mode != FacadeMode::Entrance &&
        e == rearEdgeOf(plan, params))
        mode = FacadeMode::Rear;
    return mode;
}

// The ARC of an arched head, left springer to right springer, in FACE space
// (x along the wall, y up). Shared by the full facade, the inner wall and
// the flat tier so all three build the SAME head. Returns the sample count
// (0 for a flat head) and, optionally, the arc's centre.
static int openingArc(const BayOpening& o, Vec2* out, int n, Vec2* centreOut = nullptr) {
    if (o.rise <= 0 || n < 1) return 0;
    const Real span = o.wx1 - o.wx0, cx = (o.wx0 + o.wx1) * 0.5;
    const Real R = (o.rise * o.rise + span * span * 0.25) / (2 * o.rise);
    const Real Cy = o.head - R, ysp = o.head - o.rise;
    const Real thL = std::atan2(ysp - Cy, o.wx0 - cx);
    const Real thR = std::atan2(ysp - Cy, o.wx1 - cx);
    for (int k = 0; k <= n; ++k) {
        const Real th = thL + (thR - thL) * (Real(k) / n);
        out[k] = Vec2(cx + R * std::cos(th), Cy + R * std::sin(th));
    }
    if (centreOut) *centreOut = Vec2(cx, Cy);
    return n + 1;
}

// The FLAT emitter (LOD1, city-render-perf R2): the same layout, the cheapest
// honest drawing of it — one quad per wall, one flat pane per opening riding
// Interior wall inset for enterable buildings: at least the wall build-up,
// and DEEPER than the capsule radius (0.3) + the camera near plane, so a
// player pressed against the collider cannot poke the near plane through
// the inner skin into the one-sided cavity (device: "you could clip
// through the walls to look outside").
Real interiorInset(const BuildingParams& p) {
    // 0.42 measured insufficient in play ("I can still clip through"): the
    // near plane's CORNER reach at a wide FOV is ~0.2, so radius 0.3 + 0.2
    // + margin.
    return std::max(p.wallThickness, Real(0.55));
}

// The INNER face of an exterior ground-storey wall (enterable buildings,
// ADR-0080): the SAME FacadeLayout as the outside, drawn at -thick facing the
// room, so from inside you see wall around every opening instead of the sky
// through a one-sided skin. Non-door openings also get an inward-facing pane
// (the same lit/dark hash as the outside pane) so windows read as glass, not
// holes; the door bay's aperture stays open -- its reveal is the passage.
// Quads are DOUBLE-sided (the back face closes the cavity if the camera ever
// does get in), and each wall extends past both ends by the inset so
// adjacent edges' planes overlap and the plan CORNERS close (device: "the
// interior didn't have corners where the walls met").
// The painted interior SKIN behind a curtain wall (no openings to cut): one
// quad per plan edge on the plan INSET by `thick` — consecutive inset edges
// share their corners (offsetPolygonEdges re-intersects the offset lines),
// so the room's corners close instead of leaving a `thick`-wide slot to see
// the sky through (Glenn: "the skyscraper interiors don't have corners").
static void emitInsetSkin(BuildingMesh& out, const Poly2& plan, std::size_t edge, Real y0, Real h,
                          Real thick, const Vec3& paint, bool bothSides,
                          PartId part = PartId::Interior);
// The inset skin of a RULED storey (ADR-0175 revised): the strip from `from` to `to` of a storey `hFull` tall
// whose outline runs from `lower` at `yBase` to `upper` at `yBase + hFull`, corner for corner, so the inside of
// a twisted or bulging storey's glass leans with the outside. Falls back to the vertical skin where the outlines
// do not correspond.
static void emitInsetSkinRuled(BuildingMesh& out, const Poly2& lower, const Poly2& upper, std::size_t edge, Real yBase, Real hFull,
                               Real from, Real to, Real thick, const Vec3& paint, PartId part = PartId::Interior) {
    if (lower.size() < 3 || upper.size() != lower.size() || hFull < 1e-6) { emitInsetSkin(out, lower, edge, yBase + from, to - from, thick, paint, false, part); return; }
    const Poly2 innerL = offsetPolygonEdges(lower, std::vector<Real>(lower.size(), -thick));
    const Poly2 innerU = offsetPolygonEdges(upper, std::vector<Real>(upper.size(), -thick));
    if (innerL.size() != lower.size() || innerU.size() != lower.size()) { emitInsetSkin(out, lower, edge, yBase + from, to - from, thick, paint, false, part); return; }
    const std::size_t e = edge % lower.size(), f = (e + 1) % lower.size();
    const Real t0 = from / hFull, t1 = to / hFull;
    auto at = [&](std::size_t i, Real t) { return innerL[i] + (innerU[i] - innerL[i]) * t; };
    const Vec2 a = at(e, t0), b = at(f, t0), c = at(f, t1), d = at(e, t1);
    const Vec2 dv = innerL[f] - innerL[e];
    const Real len = dv.length();
    if (len < 1e-6) return;
    const Vec2 nOut(dv.y / len, -dv.x / len);
    RenderMesh skin;
    MeshBuilder::emitQuad(skin, Vec3(a.x, yBase + from, a.y), Vec3(b.x, yBase + from, b.y), Vec3(c.x, yBase + to, c.y),
                          Vec3(d.x, yBase + to, d.y), Vec3(-nOut.x, 0, -nOut.y), paint);
    appendToPart(out, part, skin);
}
static void emitInsetSkin(BuildingMesh& out, const Poly2& plan, std::size_t edge, Real y0, Real h,
                          Real thick, const Vec3& paint, bool bothSides,
                          PartId part) {
    if (plan.size() < 3) return;
    const Poly2 inner = offsetPolygonEdges(plan, std::vector<Real>(plan.size(), -thick));
    if (inner.size() != plan.size()) return;
    const std::size_t e = edge % plan.size();
    const Vec2 a = inner[e], b = inner[(e + 1) % inner.size()];
    const Vec2 d = b - a;
    const Real len = d.length();
    if (len < 1e-6) return;
    const Vec2 nOut(d.y / len, -d.x / len);   // CCW plan: outward is the right normal
    RenderMesh skin;
    MeshBuilder::emitQuad(skin, Vec3(a.x, y0, a.y), Vec3(b.x, y0, b.y), Vec3(b.x, y0 + h, b.y),
             Vec3(a.x, y0 + h, a.y), Vec3(-nOut.x, 0, -nOut.y), paint);
    if (bothSides)
        MeshBuilder::emitQuad(skin, Vec3(a.x, y0, a.y), Vec3(b.x, y0, b.y), Vec3(b.x, y0 + h, b.y),
                 Vec3(a.x, y0 + h, a.y), Vec3(nOut.x, 0, nOut.y), paint);
    appendToPart(out, part, skin);
}

// The INSIDE of a curtain wall's mullion grid (Glenn's third walk,
// 2026-09-15: "the interior was not using the same windows as the
// exterior" — the inner face was one clear sheet, the outside a lattice of
// 1.6 m bays). The same bay count and transom lines as emitCurtainWallRect,
// as bars standing proud of the inner glass into the room, so a bay reads
// as the same bay from both sides.
static void emitInnerCurtainGrid(BuildingMesh& out, const Face& fr, Real inset, Real spandrelH,
                                 const CurtainStyle& cs = CurtainStyle{}) {
    RenderMesh mull;
    const Vec3 mullCol = curtainMullionColour(cs.mullionTone);
    const Real W = fr.width, fh = fr.height, mw = 0.09, proud = 0.06;
    if (W < 2.0 * inset + 0.5 || fh < 0.5) return;
    const Vec3 gin = fr.n * -inset;               // the inner glass plane
    const Vec3 inv = fr.n * -(inset + proud);     // the bar's room face
    // Flat bars (one quad each, no cheeks): a streamed window of five storeys
    // carries four faces of them, and the per-window census is a gate.
    (void)gin;
    auto bar = [&](Real a0, Real b0, Real a1, Real b1, bool vertical) {
        (void)vertical;
        if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
        MeshBuilder::emitQuad(mull, fr.at(a0, b0) + inv, fr.at(a1, b0) + inv, fr.at(a1, b1) + inv, fr.at(a0, b1) + inv,
                 fr.n * -1.0, mullCol);
    };
    const int bays = cs.bays(W);   // emitCurtainWallRect's rule
    for (int b = 0; b <= bays; ++b) {
        const Real x = std::min(std::max(b * W / bays, inset + mw * 0.5), W - inset - mw * 0.5);
        bar(x - mw * 0.5, 0, x + mw * 0.5, fh, true);
    }
    for (Real ty : {spandrelH, fh - 0.04}) {
        bar(inset, std::max(Real(0), ty - mw * 0.5), W - inset, std::min(fh, ty + mw * 0.5), false);
    }
    appendToPart(out, PartId::Detail, mull);
}

void emitInnerWallRect(BuildingMesh& out, const Face& fr,
                       const FacadeLayout& L, Real thick,
                       const Vec3& /*wallColor*/, const Poly2& plan,
                       const Vec3& paint, bool curtainWall, bool clearPanes = false,
                       Real revealFrom = 0.0) {
    RenderMesh wall, glass, glassLit;
    const Vec3 in = fr.n * -thick;
    const Vec3 nIn = fr.n * -1.0;
    const Vec3 icol = paint;   // per-building interior paint (walls only)
    // The MITRE ends (Glenn: "the interiors don't have corners"): the wall's
    // end pieces run to the INSET polygon's corners, where the neighbouring
    // edge's inner wall ends too. The old closers extended past the edge
    // only where that stayed inside the plan — which at a convex corner it
    // never does — leaving a `thick`-wide slot at every room corner.
    Vec3 ia = fr.at(0, 0) + in, ib = fr.at(fr.width, 0) + in;
    {
        Poly2 ccw = plan;
        ensureCCW(ccw);
        const Poly2 inner = offsetPolygonEdges(ccw, std::vector<Real>(ccw.size(), -thick));
        for (std::size_t e = 0; e < ccw.size() && inner.size() == ccw.size(); ++e) {
            if (std::fabs(ccw[e].x - fr.bl.x) > 1e-4 || std::fabs(ccw[e].y - fr.bl.z) > 1e-4) continue;
            const Vec2 a2 = inner[e], b2 = inner[(e + 1) % inner.size()];
            ia = Vec3(a2.x, fr.bl.y, a2.y);
            ib = Vec3(b2.x, fr.bl.y, b2.y);
            break;
        }
    }
    auto q = [&](RenderMesh& m, Real a0, Real b0, Real a1, Real b1,
                 const Vec3& col, const Vec3& off) {
        if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
        const bool atIn = (off - in).lengthSquared() < 1e-12;
        Vec3 A = fr.at(a0, b0) + off, B = fr.at(a1, b0) + off;
        if (atIn && a0 <= 1e-9) A = Vec3(ia.x, A.y, ia.z);
        if (atIn && a1 >= fr.width - 1e-9) B = Vec3(ib.x, B.y, ib.z);
        const Vec3 up(0, b1 - b0, 0);
        MeshBuilder::emitQuad(m, A, B, B + up, A + up, nIn, col);
        MeshBuilder::emitQuad(m, A, B, B + up, A + up, fr.n, col);
    };
    for (const BayOpening& o : L.open) {
        q(wall, o.x0, 0, o.wx0, fr.height, icol, in);         // left pier
        q(wall, o.wx1, 0, o.x1, fr.height, icol, in);         // right pier
        q(wall, o.wx0, 0, o.wx1, o.sill, icol, in);           // apron
        q(wall, o.wx0, o.head, o.wx1, fr.height, icol, in);   // over the apex
        // THE SAME HEAD AS THE FACADE. With an arch the wall fills the
        // spandrels between the arc and the apex line, the pane stops at the
        // springline and fans to the arc, and the head reveal follows it.
        Vec2 arc[9];
        Vec2 arcC;
        const int narc = openingArc(o, arc, 8, &arcC);
        const Real ysp = o.head - o.rise;
        for (int k = 0; k + 1 < narc; ++k) {
            const Vec3 A = fr.at(arc[k].x, arc[k].y) + in, B = fr.at(arc[k + 1].x, arc[k + 1].y) + in;
            const Vec3 A2 = fr.at(arc[k].x, o.head) + in, B2 = fr.at(arc[k + 1].x, o.head) + in;
            // TRIANGLES, not a quad. At the apex the arc sample sits exactly
            // at the head, so the spandrel collapses to a sliver: emitQuad
            // picks one winding for both halves of a quad, and the degenerate
            // half then faces the wrong way (lot_building_parts_wind_to_the_
            // engine_convention, 2026-09-15). emitTri orients each on its own.
            for (const Vec3& nrm : {nIn, fr.n}) {
                MeshBuilder::emitTri(wall, A, B, B2, nrm, icol);
                MeshBuilder::emitTri(wall, A, B2, A2, nrm, icol);
            }
        }
        if (!o.entrance) {
            const bool lit = litWindow(fr.at(o.wx0, o.sill));
            RenderMesh& pane = lit ? glassLit : glass;
            const std::size_t pv0 = pane.vertices.size();
            const Vec3 pcol = lit ? litPaneColour(glassGrey(), fr.at(o.wx0, o.sill), curtainWall)
                                  : glassGrey();
            if (!o.balcony) q(pane, o.wx0, o.sill, o.wx1, narc > 0 ? ysp : o.head, pcol, in + fr.n * 0.02);   // (a balcony's doors are hung, not drawn)
            if (narc > 0) {
                const Vec3 off = in + fr.n * 0.02;
                const Vec3 S = fr.at(arcC.x, ysp) + off;
                for (int k = 0; k + 1 < narc; ++k) {
                    const Vec3 A = fr.at(arc[k].x, arc[k].y) + off;
                    const Vec3 B = fr.at(arc[k + 1].x, arc[k + 1].y) + off;
                    MeshBuilder::emitTri(pane, S, A, B, nIn, pcol);
                    MeshBuilder::emitTri(pane, S, B, A, fr.n, pcol);
                }
            }
            roomUV(pane, pv0, fr);
            // REVEALS (Glenn's walk, 2026-09-14: "a gap between the exterior
            // and interior — no geo there"): the two jambs, the sill top and
            // the head underside between the facade sheet and this skin, so
            // the wall has a thickness at the window instead of an open slot
            // into the cavity.
            // They START where the exterior's own reveals stop (the pane
            // inset, `revealFrom`): the full facade emitter already closes
            // the recess from the wall face to its glass, and doubling that
            // depth z-fought at every jamb (Glenn's third walk, 2026-09-15).
            if (revealFrom < thick - 0.01) {
                const Vec3 from = fr.n * -revealFrom;
                const Real jambTop = narc > 0 ? ysp : o.head;
                const Vec3 P00 = fr.at(o.wx0, o.sill) + from, P10 = fr.at(o.wx1, o.sill) + from;
                const Vec3 P01 = fr.at(o.wx0, jambTop) + from, P11 = fr.at(o.wx1, jambTop) + from;
                const Vec3 to = fr.n * -(thick - revealFrom);
                MeshBuilder::emitQuad(wall, P00, P00 + to, P01 + to, P01, fr.h, icol);              // left jamb
                MeshBuilder::emitQuad(wall, P10, P10 + to, P11 + to, P11, fr.h * -1.0, icol);       // right jamb
                MeshBuilder::emitQuad(wall, P00, P10, P10 + to, P00 + to, Vec3(0, 1, 0), icol);     // sill
                if (narc > 0) {
                    for (int k = 0; k + 1 < narc; ++k) {   // the arch SOFFIT, segment by segment
                        const Vec3 A = fr.at(arc[k].x, arc[k].y) + from;
                        const Vec3 B = fr.at(arc[k + 1].x, arc[k + 1].y) + from;
                        const Real mx = (arc[k].x + arc[k + 1].x) * 0.5;
                        const Real my = (arc[k].y + arc[k + 1].y) * 0.5;
                        const Vec3 nrm = normalize(fr.h * (arcC.x - mx) + fr.v * (arcC.y - my));
                        MeshBuilder::emitQuad(wall, A, B, B + to, A + to, nrm, icol);
                    }
                } else {
                    MeshBuilder::emitQuad(wall, P01, P11, P11 + to, P01 + to, Vec3(0, -1, 0), icol);   // flat head
                }
            }
        }
    }
    appendToPart(out, PartId::Interior, wall);
    appendGlassParts(out, glass, glassLit, clearPanes);
}

// 2 cm proud (no reveal, no z-fight), the door as a dark quad. No surrounds,
// frames, muntins, sills, hoods, pilasters. ~2 triangles per opening instead
// of ~40; the wall is 2 instead of ~10 per bay.
static void emitFlatFacadeRect(BuildingMesh& out, const Face& fr, FacadeMode mode,
                               const BuildingParams& p, const Vec3& wallColor) {
    RenderMesh wall, glass, glassLit, door;
    const FacadeMode layoutMode = mode;   // Rear lays its back door out, and is Residential otherwise
    if (mode == FacadeMode::Rear) mode = FacadeMode::Residential;
    if (mode == FacadeMode::StairDoor) mode = FacadeMode::Solid;
    MeshBuilder::emitQuad(wall, fr.at(0, 0), fr.at(fr.width, 0),
             fr.at(fr.width, fr.height), fr.at(0, fr.height), fr.n, wallColor);
    const Vec3 proud = fr.n * 0.02;
    const Vec3 gcol = glassGrey();
    const Vec3 dcol = materialFor(PartId::Door, wallColor).albedo;
    for (const BayOpening& o : facadeLayout(fr, layoutMode, p).open) {
        // Same anchor as the full emitter's pane (fr.at(wx0, sill)), so a
        // window keeps its lit/dark choice across the LOD swap.
        if (!o.entrance && o.head - o.sill < 1e-3) continue;   // a BLANK bay (facadeLayout): the wall quad has it
        const bool litPane = !o.entrance && litWindow(fr.at(o.wx0, o.sill));
        RenderMesh& dst = o.entrance ? door : (litPane ? glassLit : glass);
        const std::size_t pv0 = dst.vertices.size();
        const Vec3 fcol = o.entrance ? dcol
                                     : (litPane ? litPaneColour(gcol, fr.at(o.wx0, o.sill), p.curtainWall) : gcol);
        Vec2 farc[9];
        Vec2 farcC;
        const int fn = openingArc(o, farc, 8, &farcC);       // the middle tier arches too
        const Real fysp = o.head - o.rise;
        MeshBuilder::emitQuad(dst, fr.at(o.wx0, o.sill) + proud, fr.at(o.wx1, o.sill) + proud,
                 fr.at(o.wx1, fn > 0 ? fysp : o.head) + proud,
                 fr.at(o.wx0, fn > 0 ? fysp : o.head) + proud, fr.n, fcol);
        for (int k = 0; k + 1 < fn; ++k)
            MeshBuilder::emitTri(dst, fr.at(farcC.x, fysp) + proud,
                                 fr.at(farc[k].x, farc[k].y) + proud,
                                 fr.at(farc[k + 1].x, farc[k + 1].y) + proud, fr.n, fcol);
        if (!o.entrance) roomUV(dst, pv0, fr);
    }
    // VERTICALS on the middle tier (M3): the dark spandrel bands and the pier fronts -- the stripe that carries
    // the tower's look across the street.
    const FacadeLayout FL = facadeLayout(fr, mode, p);
    if (p.verticals && mode == FacadeMode::Residential && !FL.retailish) {
        const int g = windowGroupOf(p, mode, FL.retailish);
        const Vec3 sp = fr.n * 0.01, sc = wallColor * 0.62;
        for (std::size_t b = 0; b < FL.open.size(); ++b) {
            const BayOpening& o = FL.open[b];
            if (o.entrance || o.rise > 0) continue;
            const bool first = g <= 1 || b % g == 0, last = g <= 1 || static_cast<int>(b % g) == g - 1 || b + 1 == FL.open.size();
            const Real sx0 = first ? o.wx0 : o.x0, sx1 = last ? o.wx1 : o.x1;
            MeshBuilder::emitQuad(wall, fr.at(sx0, 0) + sp, fr.at(sx1, 0) + sp, fr.at(sx1, o.sill) + sp, fr.at(sx0, o.sill) + sp, fr.n, sc);
            MeshBuilder::emitQuad(wall, fr.at(sx0, o.head) + sp, fr.at(sx1, o.head) + sp, fr.at(sx1, fr.height) + sp,
                     fr.at(sx0, fr.height) + sp, fr.n, sc);
        }
        for (int b = 0; b <= FL.bays; b += g) {
            const Real pw = 0.6, x = std::min(std::max(std::min(b, FL.bays) * FL.bw, pw * 0.5), fr.width - pw * 0.5);
            const Vec3 o3 = fr.n * 0.24, al = fr.h * (pw * 0.5);
            MeshBuilder::emitQuad(wall, fr.at(x, 0) - al + o3, fr.at(x, 0) + al + o3, fr.at(x, fr.height) + al + o3,
                     fr.at(x, fr.height) - al + o3, fr.n, wallColor * 1.05);
            if (b == FL.bays) break;
        }
    }
    appendToPart(out, p.wallPart, wall);
    appendToPart(out, PartId::Glass, glass);
    appendToPart(out, PartId::GlassLit, glassLit);
    appendToPart(out, PartId::Door, door);
}

void emitFacadeRect(BuildingMesh& out, const Face& fr, FacadeMode mode,
                    const BuildingParams& p, const Vec3& wallColor, bool clearPanes = false) {
    // Accumulate into locals, then append once each — never hold a part reference
    // across a partMesh() that could reallocate out.parts.
    // surround = sill/hood trim courses; frame = window frames + muntin lights.
    RenderMesh wall, glass, glassLit, door, surround, frame;

    // The splitter's decisions come from the SHARED layout (see facadeLayout):
    // this function only decides how much detail to draw them with.
    const FacadeLayout L = facadeLayout(fr, mode, p);
    if (mode == FacadeMode::Rear) mode = FacadeMode::Residential;   // the layout has its back door
    if (mode == FacadeMode::StairDoor) mode = FacadeMode::Solid;    // ...as does the stair wall's
    const int bays = L.bays;
    const Real bw = L.bw;
    const Real fh = fr.height;
    const bool retailish = L.retailish;

    for (const BayOpening& bay : L.open) {
        const Real x0 = bay.x0, x1 = bay.x1;
        const bool entrance = bay.entrance;
        const Real wx0 = bay.wx0, wx1 = bay.wx1;
        const Real openSill = bay.sill;
        const Real openHead = bay.head;

        // Wall surround: bottom band, top band, left pier, right pier.
        auto wallQuad = [&](Real a0, Real a1, Real b0, Real b1) {
            if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
            MeshBuilder::emitQuad(wall, fr.at(a0, b0), fr.at(a1, b0), fr.at(a1, b1), fr.at(a0, b1),
                     fr.n, wallColor);
        };
        // The opening ELEMENT (building-grammar-plan.md P2): its head may be an
        // ARCH — a real arc cut into the wall, not a square hole. Arches apply
        // to punched residential windows only (storefronts, clerestories and
        // doors stay flat) and only when the opening can carry the rise.
        OpeningStyle st = p.window;
        if (entrance || mode != FacadeMode::Residential)
            st.head = OpeningStyle::Head::Flat;
        const Real span = wx1 - wx0;
        const Real rise = bay.rise;   // decided once, in facadeLayout
        const Real ysp = openHead - rise;                    // springline
        const Real cx = (wx0 + wx1) * 0.5;
        // Arc samples, left springer -> right springer (face space).
        const int NARC = 8;
        Real R = 0, Cy = 0;
        Vec2 arc[NARC + 1];
        if (rise > 0) {
            R = (rise * rise + span * span * 0.25) / (2 * rise);
            Cy = openHead - R;
            const Real thL = std::atan2(ysp - Cy, wx0 - cx);
            const Real thR = std::atan2(ysp - Cy, wx1 - cx);
            for (int k = 0; k <= NARC; ++k) {
                Real th = thL + (thR - thL) * (Real(k) / NARC);
                arc[k] = Vec2(cx + R * std::cos(th), Cy + R * std::sin(th));
            }
        }

        // Wall surround: below, piers to the springline, above the apex — and
        // for an arch, the SPANDRELS between the arc and the apex line.
        if (p.verticals && !entrance && !retailish && rise <= 0 && mode == FacadeMode::Residential) {
            // VERTICALS (M3): the spandrel under and over the window set back and darker, running across the
            // group's inner mullions; the broad piers stay on the wall plane (and wear the proud pier below).
            const int g = windowGroupOf(p, mode, retailish);
            const int bi = static_cast<int>(std::lround(x0 / std::max(bw, Real(1e-6))));
            const bool first = g <= 1 || bi % g == 0, last = g <= 1 || bi % g == g - 1 || bi == bays - 1;
            const Real sx0 = first ? wx0 : x0, sx1 = last ? wx1 : x1;
            const Real sd = 0.10;
            const Vec3 in = fr.n * -sd, sc = wallColor * 0.62;
            wallQuad(x0, sx0, 0, openSill); wallQuad(sx1, x1, 0, openSill);
            wallQuad(x0, sx0, openHead, fh); wallQuad(sx1, x1, openHead, fh);
            for (const auto& [b0, b1] : {std::pair<Real, Real>{0, openSill}, std::pair<Real, Real>{openHead, fh}}) {
                if (b1 - b0 < 1e-3) continue;
                MeshBuilder::emitQuad(wall, fr.at(sx0, b0) + in, fr.at(sx1, b0) + in, fr.at(sx1, b1) + in, fr.at(sx0, b1) + in,
                         fr.n, sc);
                if (first) MeshBuilder::emitQuad(wall, fr.at(sx0, b0), fr.at(sx0, b0) + in, fr.at(sx0, b1) + in, fr.at(sx0, b1),
                                    fr.h, wallColor * 0.8);
                if (last) MeshBuilder::emitQuad(wall, fr.at(sx1, b0) + in, fr.at(sx1, b0), fr.at(sx1, b1), fr.at(sx1, b1) + in,
                                   fr.h * -1, wallColor * 0.8);
            }
        } else {
            wallQuad(x0, x1, 0, openSill);                   // below opening
            wallQuad(x0, x1, openHead, fh);                  // above apex
        }
        wallQuad(x0, wx0, openSill, ysp);                    // left pier
        wallQuad(wx1, x1, openSill, ysp);                    // right pier
        if (rise > 0) {
            wallQuad(x0, wx0, ysp, openHead);                // pier strips beside the arch
            wallQuad(wx1, x1, ysp, openHead);
            for (int k = 0; k < NARC; ++k) {                 // spandrel fill over the arc
                // At the APEX one arc point touches the openHead line — a quad
                // there has a degenerate first triangle, which breaks emitQuad's
                // winding pick (the zero-area cross can't vote). Emit the
                // surviving piece as a triangle instead.
                const Real h0 = openHead - arc[k].y, h1 = openHead - arc[k + 1].y;
                Vec3 A = fr.at(arc[k].x, arc[k].y), B = fr.at(arc[k + 1].x, arc[k + 1].y);
                Vec3 TB = fr.at(arc[k + 1].x, openHead), TA = fr.at(arc[k].x, openHead);
                if (h0 < 1e-4 && h1 < 1e-4) continue;
                if (h1 < 1e-4)      MeshBuilder::emitTri(wall, A, B, TA, fr.n, wallColor);
                else if (h0 < 1e-4) MeshBuilder::emitTri(wall, A, B, TB, fr.n, wallColor);
                else                MeshBuilder::emitQuad(wall, A, B, TB, TA, fr.n, wallColor);
            }
        }

        if (!entrance && openHead - openSill < 1e-3) continue;   // a BLANK bay: all wall (facadeLayout)
        if (entrance) {
            // The DOOR element: a recessed doorway. Closed like the windows —
            // jambs + lintel + threshold connect the wall opening back to the
            // door leaf, so you can't see through the gap into the hollow
            // shell. With openDoorway (enterable buildings, ADR-0080) the
            // leaf and frame are DROPPED and the reveal deepens to
            // wallThickness: the aperture is a real hole through a real wall
            // section, and the interior shell behind it closes the views.
            const Real revealDepth = p.openDoorway ? interiorInset(p) : 0.18;
            Vec3 in = fr.n * -revealDepth;
            Vec3 oBL = fr.at(wx0, 0), oBR = fr.at(wx1, 0);
            Vec3 oTL = fr.at(wx0, openHead), oTR = fr.at(wx1, openHead);
            Vec3 dBL = oBL + in, dBR = oBR + in, dTL = oTL + in, dTR = oTR + in;
            Vec3 rev = wallColor * 0.7;
            MeshBuilder::emitQuad(wall, oTL, oTR, dTR, dTL, fr.v * -1, rev);   // lintel (faces down)
            MeshBuilder::emitQuad(wall, oBL, oBR, dBR, dBL, fr.v, rev);        // threshold (faces up)
            MeshBuilder::emitQuad(wall, oBL, oTL, dTL, dBL, fr.h, rev);        // left jamb
            MeshBuilder::emitQuad(wall, oBR, oTR, dTR, dBR, fr.h * -1, rev);   // right jamb
            if (!p.openDoorway)
                MeshBuilder::emitQuad(door, dBL, dBR, dTR, dTL, fr.n,
                         materialFor(PartId::Door, wallColor).albedo);  // leaf
            // DOORFRAME (device feedback): painted stiles + head rail seated in
            // the recess around the leaf — the same joinery the windows wear.
            if (!p.openDoorway) {
                const Vec3 fp = fr.n * -0.09;
                const Real dfw = 0.10;
                auto dfQuad = [&](Real a0, Real b0, Real a1, Real b1) {
                    if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
                    MeshBuilder::emitQuad(frame, fr.at(a0, b0) + fp, fr.at(a1, b0) + fp,
                             fr.at(a1, b1) + fp, fr.at(a0, b1) + fp,
                             fr.n, p.window.frameColor);
                };
                dfQuad(wx0, 0, wx0 + dfw, openHead);              // left stile
                dfQuad(wx1 - dfw, 0, wx1, openHead);              // right stile
                dfQuad(wx0 + dfw, openHead - dfw, wx1 - dfw, openHead);   // head rail
            }
            // ARCHITRAVE: a proud trim surround on the wall face around the
            // opening — jamb casings + a head band.
            {
                RenderMesh& srd = surround;
                auto caseQuad = [&](Real a0, Real b0, Real a1, Real b1) {
                    Vec3 ov = fr.n * 0.05;
                    MeshBuilder::emitQuad(srd, fr.at(a0, b0) + ov, fr.at(a1, b0) + ov,
                             fr.at(a1, b1) + ov, fr.at(a0, b1) + ov, fr.n, p.trimColor);
                };
                const Real cw = 0.12;
                caseQuad(wx0 - cw, 0, wx0, openHead + cw);        // left casing
                caseQuad(wx1, 0, wx1 + cw, openHead + cw);        // right casing
                caseQuad(wx0, openHead, wx1, openHead + cw);      // head band
            }
            // AWNING over the DOOR (device: it was centred on the face, not the
            // door — it belongs to the door grammar): a projecting ledge just
            // above the opening, spanning a little wider than the leaf.
            if (p.awning && !bay.backDoor) {
                const Real aw = std::min((wx1 - wx0) + 1.2, fr.width - 0.4);
                const Real ac = (wx0 + wx1) * 0.5;
                Vec3 c0 = fr.at(ac - aw * 0.5, openHead + 0.22);
                Vec3 across = normalize(fr.h);
                Scope a;
                a.axis[0] = across; a.axis[1] = Vec3(0, 1, 0); a.axis[2] = fr.n;
                a.size = Vec3(aw, 0.16, 1.25);
                a.origin = c0;
                emitBox(out, a, PartId::Detail, p.trimColor);
            }
            // The entrance attach point sits at the DOOR's foot (not the face
            // centre — off by half a bay on even bay counts), and carries the
            // aperture: the lot layer turns it into a DoorSpec for colliders,
            // records and the leaf.
            out.attaches.push_back({fr.at((wx0 + wx1) * 0.5, 0), fr.n,
                                    bay.shopDoor ? "shopdoor" : bay.backDoor ? "backdoor" : "entrance", wx1 - wx0, openHead});
        } else {
            const Vec3 in = fr.n * (-p.windowInset);
            const Vec3 rev = wallColor * 0.82;
            const Vec3 gcol = glassGrey();
            // Reveals: close the recess between the wall opening and the inset
            // glass — sill, jambs to the springline, then a flat lintel or the
            // arc SOFFIT (per-segment quads whose normals point at the arc
            // centre, so the underside of the arch shades correctly).
            Vec3 oBL = fr.at(wx0, openSill), oBR = fr.at(wx1, openSill);
            Vec3 oTL = fr.at(wx0, ysp), oTR = fr.at(wx1, ysp);
            MeshBuilder::emitQuad(wall, oBL, oBR, oBR + in, oBL + in, fr.v, rev);      // sill reveal
            MeshBuilder::emitQuad(wall, oBL, oTL, oTL + in, oBL + in, fr.h, rev);      // left jamb
            MeshBuilder::emitQuad(wall, oBR, oTR, oTR + in, oBR + in, fr.h * -1, rev); // right jamb
            if (rise <= 0) {
                MeshBuilder::emitQuad(wall, oTL, oTR, oTR + in, oTL + in, fr.v * -1, rev);   // lintel
            } else {
                for (int k = 0; k < NARC; ++k) {
                    Vec3 A = fr.at(arc[k].x, arc[k].y), B = fr.at(arc[k + 1].x, arc[k + 1].y);
                    Real mx = (arc[k].x + arc[k + 1].x) * 0.5;
                    Real my = (arc[k].y + arc[k + 1].y) * 0.5;
                    Vec3 nrm = normalize(fr.h * (cx - mx) + fr.v * (Cy - my));
                    MeshBuilder::emitQuad(wall, A, B, B + in, A + in, nrm, rev);       // arc soffit
                }
            }

            // FRAME: a painted border seated partway into the reveal — the glass
            // sits INSIDE it (device: "a frame around it and then in that frame
            // sits the actual window"). Rails + stiles, and on an arch a curved
            // head rail following the arc. Muntins split the frame into lights.
            const Vec3 fp = fr.n * (-p.windowInset * 0.45);
            const Real fw = std::max(Real(0.04), st.frameWidth);
            auto frameQuad = [&](Real a0, Real b0, Real a1, Real b1) {
                if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
                MeshBuilder::emitQuad(frame, fr.at(a0, b0) + fp, fr.at(a1, b0) + fp,
                         fr.at(a1, b1) + fp, fr.at(a0, b1) + fp, fr.n, st.frameColor);
            };
            frameQuad(wx0, openSill, wx1, openSill + fw);                 // bottom rail
            frameQuad(wx0, openSill + fw, wx0 + fw, ysp);                 // left stile
            frameQuad(wx1 - fw, openSill + fw, wx1, ysp);                 // right stile
            if (rise <= 0) {
                frameQuad(wx0 + fw, ysp - fw, wx1 - fw, ysp);             // top rail
            } else {
                const Real innerK = (R - fw) / R;
                for (int k = 0; k < NARC; ++k) {                          // curved head rail
                    Vec2 iA(cx + (arc[k].x - cx) * innerK, Cy + (arc[k].y - Cy) * innerK);
                    Vec2 iB(cx + (arc[k + 1].x - cx) * innerK, Cy + (arc[k + 1].y - Cy) * innerK);
                    MeshBuilder::emitQuad(frame, fr.at(iA.x, iA.y) + fp, fr.at(iB.x, iB.y) + fp,
                             fr.at(arc[k + 1].x, arc[k + 1].y) + fp,
                             fr.at(arc[k].x, arc[k].y) + fp, fr.n, st.frameColor);
                }
            }
            // Muntins: the pane grid. On an arch, a TRANSOM bar crosses at the
            // springline (sash below, lunette above — the classic layout) and
            // the vertical muntins CONTINUE into the lunette up to the arc
            // itself (device: "the vertical doesn't reach the top of the arch").
            const Real mw = 0.032;
            const Real pz0 = openSill + fw;
            const Real pz1 = (rise > 0) ? ysp : ysp - fw;
            if (rise > 0) frameQuad(wx0, ysp - 0.045, wx1, ysp + 0.02);   // transom
            for (int k = 1; k < st.lightsX; ++k) {
                Real xk = wx0 + span * (Real(k) / st.lightsX);
                frameQuad(xk - mw, pz0, xk + mw, pz1);
                if (rise > 0) {
                    // Up into the lunette: stop at the arc above this x.
                    Real dx = xk - cx;
                    Real yArc = Cy + std::sqrt(std::max(Real(0), R * R - dx * dx));
                    frameQuad(xk - mw, ysp, xk + mw, yArc - 0.01);
                }
            }
            for (int k = 1; k < st.lightsY; ++k) {
                Real yk = pz0 + (pz1 - pz0) * (Real(k) / st.lightsY);
                frameQuad(wx0 + fw, yk - mw, wx1 - fw, yk + mw);
            }

            // GLASS: the full opening behind the frame — a rectangle to the
            // springline plus (for an arch) a lunette fan to the arc. A third
            // of the panes route to GlassLit (litWindow — same anchor the flat
            // emitter hashes, so LOD swaps keep the same homes lit).
            const bool litPane = litWindow(fr.at(wx0, openSill));
            RenderMesh& pane = litPane ? glassLit : glass;
            const Vec3 pcol = litPane ? litPaneColour(gcol, fr.at(wx0, openSill), p.curtainWall) : gcol;
            const std::size_t pv0 = pane.vertices.size();
            MeshBuilder::emitQuad(pane, oBL + in, oBR + in, oTR + in, oTL + in, fr.n, pcol);
            if (rise > 0) {
                Vec3 S = fr.at(cx, ysp) + in;
                for (int k = 0; k < NARC; ++k)
                    MeshBuilder::emitTri(pane, S, fr.at(arc[k].x, arc[k].y) + in,
                                         fr.at(arc[k + 1].x, arc[k + 1].y) + in,
                                         fr.n, pcol);
            }
            roomUV(pane, pv0, fr);

            // Surrounds (Trim): the projecting SILL course, and a HOOD — a flat
            // header band, or a voussoir band that FOLLOWS the arch (device:
            // "window arches ... should follow the arch to look natural").
            if (!p.curtainWall && mode != FacadeMode::Solid) {
                RenderMesh& srd = surround;
                auto ledge = [&](Real a0, Real b0, Real a1, Real b1, Real proud) {
                    Vec3 ov = fr.n * proud;
                    Vec3 BL = fr.at(a0, b0), BR = fr.at(a1, b0);
                    Vec3 TL = fr.at(a0, b1), TR = fr.at(a1, b1);
                    MeshBuilder::emitQuad(srd, BL + ov, BR + ov, TR + ov, TL + ov, fr.n, p.trimColor);
                    MeshBuilder::emitQuad(srd, TL, TR, TR + ov, TL + ov, fr.v, p.trimColor);        // top ledge
                    MeshBuilder::emitQuad(srd, BL + ov, BR + ov, BR, BL, fr.v * -1, p.trimColor);   // underside
                    MeshBuilder::emitQuad(srd, BL, BL + ov, TL + ov, TL, fr.h * -1, p.trimColor);   // left end
                    MeshBuilder::emitQuad(srd, BR + ov, BR, TR, TR + ov, fr.h, p.trimColor);        // right end
                };
                const Real over = 0.14;                        // oversail past the jambs
                if (st.sill)
                    ledge(std::max(x0, wx0 - over), openSill - 0.13,
                          std::min(x1, wx1 + over), openSill, 0.16);      // sill course
                if (st.hood == OpeningStyle::Hood::Band && rise <= 0)
                    ledge(std::max(x0, wx0 - over), openHead,
                          std::min(x1, wx1 + over), openHead + 0.12, 0.06);   // header
                if (st.hood == OpeningStyle::Hood::Arch && rise > 0) {
                    // Voussoir band: a proud arc course from the extrados out.
                    const Real bw = 0.15, proud = 0.07;
                    const Vec3 hp = fr.n * proud;
                    const Real outerK = (R + bw) / R;
                    auto outerAt = [&](int k) {
                        return Vec2(cx + (arc[k].x - cx) * outerK,
                                    Cy + (arc[k].y - Cy) * outerK);
                    };
                    for (int k = 0; k < NARC; ++k) {
                        Vec3 A = fr.at(arc[k].x, arc[k].y);
                        Vec3 B = fr.at(arc[k + 1].x, arc[k + 1].y);
                        Vec2 oA = outerAt(k), oB = outerAt(k + 1);
                        Vec3 OA = fr.at(oA.x, oA.y), OB = fr.at(oB.x, oB.y);
                        MeshBuilder::emitQuad(srd, A + hp, B + hp, OB + hp, OA + hp, fr.n, p.trimColor);
                        Real mx = (arc[k].x + arc[k + 1].x) * 0.5;
                        Real my = (arc[k].y + arc[k + 1].y) * 0.5;
                        Vec3 dn = normalize(fr.h * (cx - mx) + fr.v * (Cy - my));
                        MeshBuilder::emitQuad(srd, A, B, B + hp, A + hp, dn, p.trimColor);      // intrados lip
                        MeshBuilder::emitQuad(srd, OA + hp, OB + hp, OB, OA, dn * -1, p.trimColor); // extrados
                    }
                    // End CAPS at the springers (device: "the arches ... are
                    // missing the end caps"): close the band's cut face where it
                    // dies onto the wall, on both sides.
                    for (int e : {0, NARC}) {
                        Vec3 A = fr.at(arc[e].x, arc[e].y);
                        Vec2 oE = outerAt(e);
                        Vec3 OE = fr.at(oE.x, oE.y);
                        MeshBuilder::emitQuad(srd, A, OE, OE + hp, A + hp, fr.v * -1, p.trimColor);
                    }
                }
            }
        }
    }

    // Pilasters: thin vertical piers proud of the wall at each bay boundary. Per
    // storey they stack into continuous full-height pillars. A box projecting
    // outward by `proud`, under Trim.
    if (p.pilasters && mode != FacadeMode::Entrance) {
        RenderMesh trim;
        Real proud = 0.18, pw = 0.5;
        Vec3 up = fr.v;
        for (int b = 0; b <= bays; ++b) {
            Real x = std::min(std::max(b * bw, pw * 0.5), fr.width - pw * 0.5);
            Vec3 c0 = fr.at(x, 0), c1 = fr.at(x, fr.height);
            Vec3 along = normalize(fr.h) * (pw * 0.5);
            Vec3 outv = fr.n * proud;
            // Front quad + two returns of the pier (a shallow box face).
            MeshBuilder::emitQuad(trim, c0 - along + outv, c0 + along + outv,
                     c1 + along + outv, c1 - along + outv, fr.n, p.trimColor);
            MeshBuilder::emitQuad(trim, c0 + along, c0 + along + outv, c1 + along + outv,
                     c1 + along, fr.h, p.trimColor);
            MeshBuilder::emitQuad(trim, c0 - along + outv, c0 - along, c1 - along,
                     c1 - along + outv, fr.h * -1, p.trimColor);
            (void)up;
        }
        appendToPart(out, PartId::Trim, trim);
    }

    // VERTICAL PIERS (M3): a pier proud of the wall at every window group's edge, the storey's full height -- the
    // storeys stack them into one unbroken line up the tower.
    if (p.verticals && mode == FacadeMode::Residential && !retailish) {
        const int g = windowGroupOf(p, mode, retailish);
        const Real proud = 0.24;
        for (int b = 0; b <= bays; b += g) {
            const int bb = std::min(b, bays);
            const Real outer = bb < bays ? (L.open[static_cast<std::size_t>(bb)].wx0 - L.open[static_cast<std::size_t>(bb)].x0)
                                         : (L.open.back().x1 - L.open.back().wx1);
            const Real pw = std::clamp(outer * 1.5, Real(0.35), Real(0.9));
            const Real x = std::min(std::max(bb * bw, pw * 0.5), fr.width - pw * 0.5);
            const Vec3 c0 = fr.at(x, 0), c1 = fr.at(x, fh);
            const Vec3 along = fr.h * (pw * 0.5), outv = fr.n * proud;
            const Vec3 pc = wallColor * 1.05;
            MeshBuilder::emitQuad(wall, c0 - along + outv, c0 + along + outv, c1 + along + outv, c1 - along + outv, fr.n, pc);
            MeshBuilder::emitQuad(wall, c0 + along, c0 + along + outv, c1 + along + outv, c1 + along, fr.h, pc * 0.85);
            MeshBuilder::emitQuad(wall, c0 - along + outv, c0 - along, c1 - along, c1 - along + outv, fr.h * -1, pc * 0.85);
            if (b == bays) break;
        }
    }
    // The wall surface goes to the building's chosen facade part (procedural
    // brick/concrete/stucco/metal, or the flat Wall).
    appendToPart(out, p.wallPart, wall);
    appendGlassParts(out, glass, glassLit, clearPanes);
    appendToPart(out, PartId::Door, door);
    appendToPart(out, PartId::Trim, surround);
    appendToPart(out, PartId::Detail, frame);   // frames/muntins read as joinery
}

}  // namespace

// --- Curved (cylindrical) tower -------------------------------------------

// A vertical tube (cylinder wall) y0..y1 at `radius`, `sides` facets, outward
// normals, into part `pid` with vertex colour `col`.
static void emitTube(BuildingMesh& out, const Vec3& cXZ, Real radius, Real y0,
                     Real y1, int sides, PartId pid, const Vec3& col) {
    // an open faceted cylinder: the mesh library's, uncapped
    MeshBuilder::emitCylinder(partMesh(out, pid), cXZ + Vec3(0, y0, 0), radius, y1 - y0, sides, col, true, 0);
}

// A horizontal disc cap at height y (normal up or down): the mesh library's annulus, from the centre
static void emitDisc(BuildingMesh& out, const Vec3& cXZ, Real radius, Real y,
                     int sides, PartId pid, const Vec3& col, bool up) {
    MeshBuilder::emitAnnulus(partMesh(out, pid), MeshFrame::level(cXZ.y + y, up, Vec2(cXZ.x, cXZ.z)), 0,
                             radius, col, sides);
}

// --- Pagoda (the flared, upturned tile roof its tiers wear: pagodaPlan, ADR-0270) ---

// A flared hip roof over a square of half-width `halfW` centred at cXZ, eave at
// `eaveY`: deep eaves (overhang), a concave sweep up to the apex, and the corners
// lifted (`cornerLift`) for the iconic upturned-corner silhouette.
static void emitFlaredRoof(BuildingMesh& out, const Vec3& cXZ, Real eaveY, Real halfW,
                           Real overhang, Real rise, Real cornerLift, const Vec3& tile) {
    RenderMesh m;
    Real e = halfW + overhang;
    auto ring = [&](int k, Real radial, Real frac) {       // k: 0..7 around the square
        Real ang = PI * 0.25 * k;
        Real cx = std::cos(ang), cz = std::sin(ang);
        Real s = 1.0 / std::max(std::fabs(cx), std::fabs(cz));   // project dir onto square
        Vec3 p = cXZ + Vec3(cx, 0, cz) * (e * radial * s);
        bool corner = (k % 2 == 1);
        p.y = eaveY + (radial >= 0.99 ? (corner ? cornerLift : 0.0) : rise * frac);
        return p;
    };
    Vec3 apex = cXZ + Vec3(0, eaveY + rise, 0);
    for (int k = 0; k < 8; ++k) {
        Vec3 e0 = ring(k, 1.0, 0), e1 = ring((k + 1) % 8, 1.0, 0);
        Vec3 m0 = ring(k, 0.42, 0.62), m1 = ring((k + 1) % 8, 0.42, 0.62);
        Vec3 n = normalize(cross(e1 - e0, m0 - e0)); if (n.y < 0) n = n * -1;
        MeshBuilder::emitQuad(m, e0, e1, m1, m0, n, tile);              // eave -> mid (concave skirt)
        Vec3 tn = normalize(cross(m1 - m0, apex - m0)); if (tn.y < 0) tn = tn * -1;
        MeshBuilder::emitTri(m, m0, m1, apex, tn, tile);   // mid -> apex
    }
    appendToPart(out, PartId::Roof, m);
}

// THE GLASS CAPS (issue #105, tops 10-14; mass_stack.h Cap::Kind): the top outline lofted ring by ring in the
// curtain's glass with a rib up every corner, standing on a trim band at the deck's edge; the deck under it is a
// lantern room, the bulkhead's doors open into it. Each kind is a profile -- the ring's scale about the outline's
// centroid and its height, per `t` from the deck (0) to the top (1):
//   DOME     (10, the Gherkin): scale cos, height sin on a quarter circle, closed to a point
//   SPIRE    (11): a concave taper (1 - t)^1.6 twice the plan's half-width tall, closed to a point
//   VAULT    (12): a barrel over the long axis -- the short axis alone scaled by cos, the ridge the last ring
//   APERTURE (13): the dome stopped at two thirds, open to the sky, a rim at the opening
//   FLARED   (14): the outline swelling out by an eighth, closed by a flat glass lid
// Returns the rise.
static Real emitGlassCap(BuildingMesh& out, const Poly2& topIn, Real y, const BuildingParams& p, Cap::Kind kind) {
    Poly2 top = topIn;
    if (top.size() < 3) return 0;
    ensureCCW(top);
    const Vec2 c = centroid(top);
    const OBB2 ob = orientedBoundingBox(top);
    const Real half = std::min(ob.half[0], ob.half[1]);
    Real rise = std::max(Real(3.0), half * 0.8);
    if (kind == Cap::Kind::Spire) rise = std::max(Real(6.0), half * 2.2);
    if (kind == Cap::Kind::Flared) rise = std::max(Real(2.5), half * 0.35);
    const int rings = kind == Cap::Kind::Aperture ? 5 : 7;
    const Real tEnd = kind == Cap::Kind::Aperture ? Real(0.66) : Real(1);   // the aperture's profile stops short
    const bool pointed = kind == Cap::Kind::Dome || kind == Cap::Kind::Spire;
    const Vec3 glassCol = p.curtainWall ? curtainGlassColour(p.glassTint, glassGrey()) : glassGrey();
    const Vec3 ribCol = curtainMullionColour(p.mullionTone);
    RenderMesh glass, ribs, band;
    auto ringAt = [&](int k, Poly2& r, Real& h) {
        const Real t = tEnd * static_cast<Real>(k) / rings;
        Real su = 1, sv = 1, hh = 0;
        switch (kind) {
        case Cap::Kind::Spire:
            su = sv = std::pow(std::max(Real(0), 1 - t), Real(1.6));
            hh = t;
            break;
        case Cap::Kind::Vault:
            sv = std::cos(t * 1.5707963267948966);
            hh = std::sin(t * 1.5707963267948966);
            break;
        case Cap::Kind::Flared:
            su = sv = 1 + 0.12 * std::sin(t * 1.5707963267948966);   // (a quarter read as a lid too wide for its tower)
            hh = t;
            break;
        default:   // Dome, Aperture
            su = sv = std::cos(t * 1.5707963267948966);
            hh = std::sin(t * 1.5707963267948966);
            break;
        }
        r.clear();
        const int la = ob.longAxis();
        for (const Vec2& q : top) {
            const Vec2 d = q - c;
            const Real u = dot(d, ob.axis[la]), v = dot(d, ob.axis[1 - la]);
            r.push_back(c + ob.axis[la] * (u * su) + ob.axis[1 - la] * (v * sv));
        }
        h = y + rise * hh;
    };
    const std::size_t n = top.size();
    for (int k = 0; k < rings; ++k) {
        Poly2 lo, hi;
        Real yl = 0, yh = 0;
        ringAt(k, lo, yl);
        ringAt(k + 1, hi, yh);
        for (std::size_t i = 0; i < n; ++i) {
            const Vec3 A(lo[i].x, yl, lo[i].y), B(lo[(i + 1) % n].x, yl, lo[(i + 1) % n].y);
            const Vec3 C(hi[(i + 1) % n].x, yh, hi[(i + 1) % n].y), D(hi[i].x, yh, hi[i].y);
            Vec3 nrm = cross(B - A, D - A);
            if (nrm.lengthSquared() < 1e-12) nrm = cross(B - A, C - A);
            if (nrm.lengthSquared() < 1e-12) continue;
            nrm = normalize(nrm);
            const Vec2 outward = normalize(((lo[i] + lo[(i + 1) % n]) * 0.5) - c);
            if (nrm.x * outward.x + nrm.z * outward.y + nrm.y * 0.2 < 0) nrm = nrm * -1.0;
            const bool last = k + 1 == rings;
            if (last && pointed) MeshBuilder::emitTri(glass, A, B, D, nrm, glassCol);
            else if ((C - D).lengthSquared() < 1e-8) MeshBuilder::emitTri(glass, A, B, D, nrm, glassCol);   // the vault's ridge
            else MeshBuilder::emitQuad(glass, A, B, C, D, nrm, glassCol);
            // the rib up this corner's meridian
            const Vec3 d = D - A;
            if (d.lengthSquared() > 1e-8) {
                const Vec3 side = normalize(cross(nrm, d)) * 0.07;
                const Vec3 proud = nrm * 0.08;
                MeshBuilder::emitQuad(ribs, A - side + proud, A + side + proud, D + side + proud, D - side + proud, nrm, ribCol);
            }
        }
    }
    Poly2 lid;
    Real yLid = y;
    ringAt(rings, lid, yLid);
    if (kind == Cap::Kind::Flared && lid.size() >= 3) {
        // the flat glass lid, and a rib round its rim
        const Vec3 up(0, 1, 0);
        const Vec3 cc(centroid(lid).x, yLid, centroid(lid).y);
        for (std::size_t i = 0; i < n; ++i)
            MeshBuilder::emitTri(glass, Vec3(lid[i].x, yLid, lid[i].y), Vec3(lid[(i + 1) % n].x, yLid, lid[(i + 1) % n].y), cc, up, glassCol);
        MeshBuilder::emitPlanPrism(band, offsetPlanPublic(lid, -0.1), {}, yLid - 0.12, yLid + 0.12, ribCol);
    }
    if (kind == Cap::Kind::Aperture && lid.size() >= 3)
        MeshBuilder::emitPlanPrism(band, offsetPlanPublic(lid, -0.15), {}, yLid - 0.05, yLid + 0.45, p.trimColor * 0.85);   // the rim
    MeshBuilder::emitPlanPrism(band, top, {}, y - 0.05, y + 0.35, p.trimColor * 0.85);
    appendToPart(out, PartId::Glass, glass);
    appendToPart(out, PartId::Detail, ribs);     // (the ribs read as metal detail, as mullions do)
    appendToPart(out, PartId::Trim, band);
    return (yLid - y) + (kind == Cap::Kind::Aperture ? Real(0.45) : Real(0.35));
}

// The cap a `top` code names (10 dome, 11 spire, 12 vault, 13 aperture, 14 flared); Parapet for every other top.
static Cap::Kind capKindOf(uint8_t top) {
    switch (top) {
    case 10: return Cap::Kind::Dome;
    case 11: return Cap::Kind::Spire;
    case 12: return Cap::Kind::Vault;
    case 13: return Cap::Kind::Aperture;
    case 14: return Cap::Kind::Flared;
    default: return Cap::Kind::Parapet;
    }
}

// Rooftop crown (ADR-0040 Pass B): a mechanical penthouse/bulkhead set back on
// the roof, plus the iconic timber water tank on a leg frame — what makes a top
// read as a real building, not an extruded box. `roofY` is the roof slab level;
// footOrigin/width/depth/r/f describe the (possibly set-back) roof footprint.
static void emitCrown(BuildingMesh& out, const Vec3& footOrigin, Real width,
                      Real depth, const Vec3& r, const Vec3& f, Real roofY,
                      const BuildingParams& p, ProcRng& rng,
                      const Poly2* topPlan = nullptr, const std::vector<Poly2>* keepOut = nullptr) {
    const Vec3 up(0, 1, 0);
    // The roof may be an L / U / courtyard PLAN, not its oriented box — a crown
    // element seated by box coordinates alone can hang over the notch (device:
    // "a giant block that doesn't fit properly with the rooftop"). When the
    // caller passes the top plan, every element proves its corners are ON it.
    // `keepOut` is the core's BULKHEAD (core_plan.h emitCoreBulkhead): the real
    // roof access, which no tank or HVAC unit may stand on or over.
    auto onRoof = [&](const Vec3& o, Real w2, Real d2) {
        Poly2 item;
        for (int cx = 0; cx <= 1; ++cx)
            for (int cz = 0; cz <= 1; ++cz) {
                Vec3 q = o + r * (w2 * cx) + f * (d2 * cz);
                if (topPlan && !pointInPolygon(*topPlan, Vec2(q.x, q.z))) return false;
                if (keepOut)
                    for (const Poly2& k : *keepOut)
                        if (pointInPolygon(k, Vec2(q.x, q.z))) return false;
                item.push_back(Vec2(q.x, q.z));
            }
        if (keepOut) {   // ...nor may the bulkhead's corners land inside the item (the item straddling it)
            std::swap(item[2], item[3]);   // the corner order above is a Z, not a ring
            for (const Poly2& ko : *keepOut)
                for (const Vec2& k : ko) if (pointInPolygon(item, k)) return false;
        }
        return true;
    };
    // ROOF PLANT subgrammar (device: "what is that gray block supposed to
    // represent? ... it would help if it had some definition"). The old mute
    // penthouse box is two readable pieces of equipment now:
    //  - a roof-access BULKHEAD — the stair/elevator overrun: human-scaled,
    //    a capped lid slab, and a dark door facing the open roof;
    //  - a louvred HVAC unit — metal casing, intake bands, fan discs on top.
    // Every element proves its seat is ON the roof polygon before emitting.
    const Vec3 darkPanel(0.16, 0.17, 0.18);

    // ---- ROOF PLAN (device: "partition the rooftop space so the water tower,
    // HVAC unit(s) and roof access aren't sitting on top of one another").
    // The roof is planned like a tiny city block: recursive longest-axis
    // bisection (the same technique the street grid uses to cut blocks into
    // lots) carves the parapet-inset rect into cells, and every piece of
    // equipment gets its OWN cell — roof access exactly 1, water tanks 1-2,
    // HVAC units 1-4 by roof size. Items centre in their cell with jitter.
    struct CrownItem { int kind; Real w, d, minW, minD; };   // 0 access, 1 tank, 2 hvac, 3.. kSmallRoof
    struct SmallRoof { const char* kind; Real w, d, h; };    // roof_things.lua's, and the deck each takes
    static const SmallRoof kSmallRoof[4] = {{"vent", 0.6, 0.6, 0.86}, {"stack", 1.3, 0.7, 2.6}, {"condenser", 1.0, 0.6, 0.8}, {"skylight", 2.5, 1.5, 0.75}};
    struct RoofCell { Real u, v, w, d; };
    const Real inset = 0.7;                                 // parapet clearance
    const Real uw = width - 2 * inset, ud = depth - 2 * inset;
    if (uw < 3.5 || ud < 3.5) return;
    const Real roofArea = uw * ud;

    std::vector<CrownItem> items;
    if (p.floors >= 4 && width > 5 && depth > 5 && !keepOut) {   // roof access: 1, unless the core's bulkhead IS it
        const Real bw = std::min(std::max(width * 0.28, Real(3.0)), Real(5.0));
        const Real bd = std::min(std::max(depth * 0.24, Real(2.4)), Real(3.8));
        items.push_back({0, bw, bd, Real(2.4), Real(2.0)});
    }
    if (p.floors >= 3 && p.floors <= 20 && !p.curtainWall && width > 4 &&
        depth > 4 && (rng.next() < 0.65 || (facadeKit(p.facadeKit) != nullptr && !facadeKit(p.facadeKit)->plant.empty()))) {                   // water tanks: 1-2
        const int nTank = (roofArea > 170.0 && rng.next() < 0.35) ? 2 : 1;
        for (int i = 0; i < nTank; ++i) {
            const Real tr = std::min(rng.in(1.2, 1.7),
                                     std::min(width, depth) * 0.22);
            items.push_back({1, 2 * tr + 1.0, 2 * tr + 1.0, Real(2.4), Real(2.4)});
        }
    }
    // SMALL FITTINGS (Glenn, 2026-12-22): a turbine vent, a pair of flues, a split unit, a rooflight -- a roof under three
    // storeys had nothing on it at all. Glass towers keep theirs in the plant room.
    if (!p.curtainWall) {
        const int nSmall = std::max(1, std::min(4, static_cast<int>(roofArea / 55.0)));
        for (int i = 0; i < nSmall; ++i) {
            const int k = 3 + static_cast<int>(rng.next() * 4.0) % 4;
            const Real sw = kSmallRoof[k - 3].w, sd = kSmallRoof[k - 3].d;
            items.push_back({k, sw, sd, sw, sd});
        }
    }
    if (p.floors >= 4 && width > 6 && depth > 5 && rng.next() < 0.85) {
        // HVAC units: 1-4 based on the size of the roof
        const int nHvac =
            std::max(1, std::min(4, static_cast<int>(roofArea / 70.0)));
        for (int i = 0; i < nHvac; ++i) {
            const Real aw = std::min(std::max(width * 0.26, Real(2.6)), Real(5.2));
            const Real ad = std::min(std::max(depth * 0.20, Real(2.0)), Real(3.2));
            items.push_back({2, aw, ad, Real(2.2), Real(1.8)});
        }
    }

    // --- emitters (verbatim geometry from the old placement code, seated at a
    // planned cell instead of a rejection-sampled spot) ---
    auto emitAccess = [&](Real u, Real v, Real bw, Real bd) -> Real {
        const Real bh = rng.in(2.8, 3.3);
        Vec3 po = footOrigin + r * u + f * v;
        emitBox(out, Scope{Vec3(po.x, roofY, po.z), {r, up, f}, Vec3(bw, bh, bd)},
                PartId::Trim, p.trimColor * 0.85);
        emitBox(out, Scope{Vec3(po.x, roofY + bh, po.z) - r * 0.15 - f * 0.15,
                           {r, up, f}, Vec3(bw + 0.3, 0.14, bd + 0.3)},
                PartId::Trim, p.trimColor * 0.6);
        Vec3 bc = po + r * (bw * 0.5) + f * (bd * 0.5);
        Vec3 rc = footOrigin + r * (width * 0.5) + f * (depth * 0.5);
        Vec3 to = rc - bc;
        const Real dr = dot(to, r), df = dot(to, f);
        const bool alongR = std::fabs(dr) >= std::fabs(df);
        Vec3 n2 = alongR ? r * (dr > 0 ? 1.0 : -1.0) : f * (df > 0 ? 1.0 : -1.0);
        Vec3 tang = alongR ? f : r;
        Vec3 fc = bc + n2 * ((alongR ? bw : bd) * 0.5);
        Vec3 doorO = fc - tang * 0.5;
        emitBox(out, Scope{Vec3(doorO.x, roofY, doorO.z), {tang, up, n2},
                           Vec3(1.0, 2.1, 0.06)},
                PartId::Detail, darkPanel);
        return bh;
    };
    // a kit's own roof plant (facade_kits.lua `plant`): the named kind of its recipe, scaled to the cell
    const FacadeKit* kit = facadeKit(p.facadeKit);
    const bool kitPlant = kit != nullptr && !kit->plant.empty();
    auto emitPlant = [&](const char* kind, Real u, Real v, Real w2, Real d2, Real size) {
        const Vec3 at = footOrigin + r * (u + w2 * 0.5) + f * (v + d2 * 0.5);
        appendKitPiece(out, kitPlant ? kit->plant : std::string(kRoofPlantRecipe),
                       {{"kind", kind}, {"size", std::round(size * 10.0) / 10.0}, {"baked", true}},
                       KitFrame{Vec3(at.x, roofY, at.z), r, up, cross(r, up)});
    };
    auto emitHvac = [&](Real u, Real v, Real aw, Real ad) -> Real {
        if (kitPlant) {   // (the unit is 2.4 x 1.4 m at size 1)
            const Real size = std::clamp(std::min(aw / 2.6, ad / 1.8), Real(0.7), Real(1.6));
            emitPlant("hvac", u, v, aw, ad, size);
            return 1.6 * size;
        }
        const Real ah = rng.in(1.5, 2.1);
        const Vec3 casing(0.60, 0.62, 0.63);   // galvanised, whatever the walls are
        const Vec3 louvre(0.30, 0.31, 0.33);
        Vec3 po = footOrigin + r * u + f * v;
        emitBox(out, Scope{Vec3(po.x, roofY, po.z), {r, up, f}, Vec3(aw, ah, ad)},
                PartId::Utility, casing);
        for (int side = 0; side < 2; ++side) {
            Vec3 lo = po + r * 0.25 + f * (side ? ad : Real(-0.04));
            const Real pw = aw - 0.5, ph = ah * 0.6, py = roofY + ah * 0.18;
            const std::size_t vv0 = partMesh(out, PartId::Vent).vertices.size();
            emitBox(out, Scope{Vec3(lo.x, py, lo.z), {r, up, f}, Vec3(pw, ph, 0.04)},
                    PartId::Vent, louvre);
            RenderMesh& vm = partMesh(out, PartId::Vent);
            for (std::size_t vi = vv0; vi < vm.vertices.size(); ++vi) {
                Vertex& vt = vm.vertices[vi];
                const Vec3 rel = vt.position - Vec3(lo.x, py, lo.z);
                vt.u = static_cast<float>(dot(rel, r) / pw);
                vt.v = static_cast<float>(rel.y / ph);
            }
        }
        const int nf = aw > 4.2 ? 2 : 1;
        for (int k2 = 0; k2 < nf; ++k2) {
            const Real fu = aw * (nf == 1 ? 0.5 : (k2 == 0 ? 0.3 : 0.7));
            Vec3 fcen = po + r * fu + f * (ad * 0.5);
            fcen.y = 0;
            const Real frad = std::min(Real(0.6), std::min(aw, ad) * 0.22);
            emitTube(out, fcen, frad, roofY + ah, roofY + ah + 0.22, 12,
                     PartId::Utility, casing * 0.9);
            const std::size_t v0 = partMesh(out, PartId::Fan).vertices.size();
            emitDisc(out, fcen, frad, roofY + ah + 0.22, 12, PartId::Fan,
                     darkPanel, true);
            RenderMesh& fanMesh = partMesh(out, PartId::Fan);
            for (std::size_t vi = v0; vi < fanMesh.vertices.size(); ++vi) {
                Vertex& vv = fanMesh.vertices[vi];
                vv.u = static_cast<float>(0.5 + (vv.position.x - fcen.x) /
                                                    (2.0 * frad) * 0.92);
                vv.v = static_cast<float>(0.5 + (vv.position.z - fcen.z) /
                                                    (2.0 * frad) * 0.92);
            }
        }
        return ah;
    };
    auto emitTank = [&](Real u, Real v, Real w2, Real d2) -> Real {
        const Real tr = std::max(Real(0.9), (std::min(w2, d2) - 1.0) * 0.5);
        // the one water tower (roof_things.lua): a timber tank with its floor, hoops and roof on a braced stand. It was
        // an open tube on four posts here, and from the roof you looked up into it (Glenn, 2026-12-22). 1.5 m in radius
        // and 6.8 m to its peak at size 1.
        const Real size = std::clamp(tr / 1.5, Real(0.7), Real(1.3));
        emitPlant("water_tower", u, v, w2, d2, size);
        return 6.8 * size;
    };

    // THE HELIPAD: a 1 m pad with a white ring and an H, four lamps at its corners, and a RAMP down to the deck
    // on the side facing the roof's middle. Records its own two items: the pad (a floor a metre up) and the ramp
    // (a slope from its foot edge on the deck to its top edge on the pad).
    auto emitHelipad = [&](Real u, Real v, Real w2, Real d2, const Vec3& n2) {
        const Real ph = 1.0;
        const Vec3 po = footOrigin + r * u + f * v;
        const Vec3 padCol(0.30, 0.31, 0.33), mark(0.92, 0.92, 0.90);
        emitBox(out, Scope{Vec3(po.x, roofY, po.z), {r, up, f}, Vec3(w2, ph, d2)}, PartId::Concrete, padCol);
        Vec3 c = po + r * (w2 * 0.5) + f * (d2 * 0.5);
        c.y = 0;
        const Real R = std::min(w2, d2) * 0.36;
        emitDisc(out, c, R, roofY + ph + 0.02, 24, PartId::Detail, mark, true);
        emitDisc(out, c, R - 0.35, roofY + ph + 0.03, 24, PartId::Detail, padCol, true);
        const Real hh = R * 0.9, hw = R * 0.6, bar = 0.3, my = roofY + ph + 0.04;
        const Vec3 hO = c - r * (hw * 0.5) - f * (hh * 0.5);
        emitBox(out, Scope{Vec3(hO.x, my, hO.z), {r, up, f}, Vec3(bar, 0.02, hh)}, PartId::Detail, mark);
        emitBox(out, Scope{Vec3(hO.x, my, hO.z) + r * (hw - bar), {r, up, f}, Vec3(bar, 0.02, hh)}, PartId::Detail, mark);
        emitBox(out, Scope{Vec3(hO.x, my, hO.z) + f * (hh * 0.5 - bar * 0.5), {r, up, f}, Vec3(hw, 0.02, bar)}, PartId::Detail, mark);
        for (int cx = 0; cx <= 1; ++cx)
            for (int cz = 0; cz <= 1; ++cz) {
                const Vec3 q = po + r * (0.3 + (w2 - 0.6) * cx) + f * (0.3 + (d2 - 0.6) * cz);
                out.attaches.push_back({Vec3(q.x, roofY + ph + 0.12, q.z), up, "beacon"});
            }
        // the ramp, down the side `n2` points to
        const bool alongR = std::fabs(dot(n2, r)) > 0.5;
        const Vec3 tang = alongR ? f : r;
        const Vec3 fc = po + r * (w2 * 0.5) + f * (d2 * 0.5) + n2 * ((alongR ? w2 : d2) * 0.5);   // the pad face's middle
        const Real run = 4.0, half = 0.8;
        const Vec3 A = fc + n2 * run - tang * half, B = fc + n2 * run + tang * half, Cc = fc + tang * half, D = fc - tang * half;
        const Vec3 foot[4] = {Vec3(A.x, roofY, A.z), Vec3(B.x, roofY, B.z), Vec3(Cc.x, roofY, Cc.z), Vec3(D.x, roofY, D.z)};
        const Vec3 head[4] = {Vec3(A.x, roofY + 0.03, A.z), Vec3(B.x, roofY + 0.03, B.z), Vec3(Cc.x, roofY + ph, Cc.z), Vec3(D.x, roofY + ph, D.z)};
        MeshBuilder::emitBlock(partMesh(out, PartId::Concrete), foot, head, padCol * 0.9);
        RoofItem pad;
        pad.kind = RoofItem::Kind::Helipad;
        for (const Vec3 q : {po, po + r * w2, po + r * w2 + f * d2, po + f * d2}) pad.footprint.push_back(Vec2(q.x, q.z));
        ensureCCW(pad.footprint);
        pad.y0 = roofY;
        pad.h = ph;
        out.roof.push_back(pad);
        RoofItem ramp;
        ramp.kind = RoofItem::Kind::Ramp;
        ramp.footprint = {Vec2(A.x, A.z), Vec2(B.x, B.z), Vec2(Cc.x, Cc.z), Vec2(D.x, D.z)};   // foot edge first, top edge third
        ramp.y0 = roofY;
        ramp.h = ph;
        out.roof.push_back(ramp);
    };

    // THE HELIPAD takes one END of the roof's long axis, clear of the bulkhead, 10-16 m square across the depth,
    // its ramp down whichever side has the 4 m run (toward the middle first, else across the depth); the plant's
    // cells get the rest of the roof. Always, never, or half of the towers from 18 floors by their seed (no dice:
    // the stream stays as it was for every other roof).
    const bool wantPad = p.helipad == 2 || (p.helipad == 0 && p.floors >= 18 && (((p.seed * 2654435761u) >> 7) & 1u) != 0);
    Real cellU0 = inset, cellU1 = width - inset;
    if (wantPad && ud >= 12.5) {
        Real koU0 = 1e9, koU1 = -1e9;   // the bulkhead's span along r
        if (keepOut)
            for (const Poly2& ko : *keepOut)
                for (const Vec2& q : ko) {
                    const Real du = dot(Vec3(q.x, 0, q.y) - footOrigin, r);
                    koU0 = std::min(koU0, du);
                    koU1 = std::max(koU1, du);
                }
        struct End { Real u0, u1; bool start; };
        const End ends[2] = {{inset, keepOut ? koU0 - 0.5 : width - inset, true}, {keepOut ? koU1 + 0.5 : inset, width - inset, false}};
        bool done = false;
        for (const End& e : ends) {
            if (done) break;
            const Real span = e.u1 - e.u0;
            const Real ps = std::min(Real(16.0), std::min(span - 0.5, ud - 0.5));
            if (ps < 10.0) continue;   // (a compact pad at the least: a 40 m roof round a 12 m bulkhead leaves 11 m ends)
            const Real u0 = e.start ? e.u0 + 0.25 : e.u1 - 0.25 - ps;
            // the ramp: along the roof toward its middle when the end has the run, else across the depth
            struct Try { Vec3 n2; Real v0; bool alongU; };
            std::vector<Try> tries;
            if (span >= ps + 4.5) tries.push_back({r * (e.start ? 1.0 : -1.0), inset + (ud - ps) * 0.5, true});
            // centred across the depth with the ramp down one side (clear of a rounded corner), else hugging the
            // far side with the ramp toward the middle
            if ((ud - ps) * 0.5 >= 4.5) { tries.push_back({f, inset + (ud - ps) * 0.5, false}); tries.push_back({f * -1.0, inset + (ud - ps) * 0.5, false}); }
            if (ud >= ps + 4.5) { tries.push_back({f, inset + 0.25, false}); tries.push_back({f * -1.0, depth - inset - 0.25 - ps, false}); }
            for (const Try& t : tries) {
                const Vec3 po = footOrigin + r * u0 + f * t.v0;
                if (!onRoof(po, ps, ps)) continue;
                // the ramp's foot, 4 m out from the pad's face, 1.6 m wide: on the roof and off the bulkhead too
                const Vec3 face = po + r * (ps * 0.5) + f * (ps * 0.5) + t.n2 * (ps * 0.5);
                const Vec3 tang = t.alongU ? f : r;
                if (!onRoof(face + t.n2 * 4.0 - tang * 0.8, 0.0, 0.0) || !onRoof(face + t.n2 * 4.0 + tang * 0.8, 0.0, 0.0)) continue;
                emitHelipad(u0, t.v0, ps, ps, t.n2);
                if (t.alongU) { if (e.start) cellU0 = u0 + ps + 4.0 + 1.0; else cellU1 = u0 - 4.0 - 1.0; }
                else { if (e.start) cellU0 = u0 + ps + 1.0; else cellU1 = u0 - 1.0; }
                done = true;
                break;
            }
        }
    }
    if (items.empty()) return;
    if (cellU1 - cellU0 < 3.5) return;   // the pad took the roof: no plant

    // (the whole roof when no pad took an end: `uw` itself, bit for bit -- (width - inset) - inset is an ulp off it,
    // and an ulp moved the plant on eighteen roofs)
    const bool padTook = cellU0 != inset || cellU1 != width - inset;
    std::vector<RoofCell> cells{{cellU0, inset, padTook ? cellU1 - cellU0 : uw, ud}};
    while (cells.size() < items.size()) {
        std::size_t bi = 0;                                 // split the biggest cell
        for (std::size_t i = 1; i < cells.size(); ++i)
            if (cells[i].w * cells[i].d > cells[bi].w * cells[bi].d) bi = i;
        RoofCell c = cells[bi];
        if (std::max(c.w, c.d) < 4.5) break;                // roof full: extras skipped
        const Real t = rng.in(0.4, 0.6);
        RoofCell a = c, b = c;
        if (c.w >= c.d) { a.w = c.w * t; b.u = c.u + a.w; b.w = c.w - a.w; }
        else            { a.d = c.d * t; b.v = c.v + a.d; b.d = c.d - a.d; }
        cells[bi] = a;
        cells.push_back(b);
    }
    // Biggest item takes the biggest cell.
    std::sort(items.begin(), items.end(), [](const CrownItem& a, const CrownItem& b) {
        return a.w * a.d > b.w * b.d;
    });
    std::sort(cells.begin(), cells.end(), [](const RoofCell& a, const RoofCell& b) {
        return a.w * a.d > b.w * b.d;
    });

    const std::size_t nPlace = std::min(items.size(), cells.size());
    for (std::size_t i = 0; i < nPlace; ++i) {
        const CrownItem& it = items[i];
        const RoofCell& c = cells[i];
        const Real clear = 0.5;
        const Real w2 = std::min(it.w, c.w - clear);
        const Real d2 = std::min(it.d, c.d - clear);
        if (w2 < it.minW || d2 < it.minD) continue;         // cell too small: skip
        bool placed = false;
        for (int attempt = 0; attempt < 4 && !placed; ++attempt) {
            const Real u = c.u + (c.w - w2) * rng.in(0.2, 0.8);
            const Real v = c.v + (c.d - d2) * rng.in(0.2, 0.8);
            Vec3 po = footOrigin + r * u + f * v;
            if (!onRoof(po, w2, d2)) continue;              // L-plan notch: jitter again
            const Real ih = it.kind == 0 ? emitAccess(u, v, w2, d2) : it.kind == 1 ? emitTank(u, v, w2, d2) : it.kind == 2 ? emitHvac(u, v, w2, d2)
                            : (emitPlant(kSmallRoof[it.kind - 3].kind, u, v, w2, d2, 1.0), kSmallRoof[it.kind - 3].h);
            // THE ROOF ITEM (BuildingMesh::roof): its seat and its height, for the collider and the space graph
            RoofItem ri;
            ri.kind = it.kind == 0 ? RoofItem::Kind::Access : it.kind == 1 ? RoofItem::Kind::Tank : RoofItem::Kind::Hvac;
            for (const Vec3 q : {po, po + r * w2, po + r * w2 + f * d2, po + f * d2}) ri.footprint.push_back(Vec2(q.x, q.z));
            ensureCCW(ri.footprint);
            ri.y0 = roofY;
            ri.h = ih;
            out.roof.push_back(ri);
            placed = true;
        }
    }
}

RenderMesh BuildingMesh::merged() const {
    RenderMesh m;
    for (const RenderMesh& p : parts) MeshBuilder::append(m, p);
    return m;
}


// --- Floorplan buildings (building-grammar-plan.md P3) ----------------------

namespace {

// Offset a CCW plan polygon: d > 0 shrinks (inset), d < 0 grows (outset) — the
// swept-cornice / setback-tier primitive. Same line-intersection construction
// as polygon.h's inset, without its d > 0 guard (cornices need the outset).
Poly2 offsetPlan(const Poly2& poly, Real d) {
    const std::size_t n = poly.size();
    if (n < 3 || d == 0) return poly;
    Poly2 p = poly;
    ensureCCW(p);
    struct Line { Vec2 pt, dir; };
    std::vector<Line> lines(n);
    for (std::size_t i = 0; i < n; ++i) {
        Vec2 a = p[i], b = p[(i + 1) % n];
        Vec2 dir = normalize(b - a);
        Vec2 inward(-dir.y, dir.x);          // interior is LEFT of a CCW edge
        lines[i] = {a + inward * d, dir};
    }
    Poly2 out(n);
    for (std::size_t i = 0; i < n; ++i) {
        const Line& l0 = lines[(i + n - 1) % n];
        const Line& l1 = lines[i];
        Real denom = cross(l0.dir, l1.dir);
        if (std::abs(denom) < 1e-9) { out[i] = l1.pt; continue; }
        Real t = cross(l1.pt - l0.pt, l1.dir) / denom;
        Vec2 q = l0.pt + l0.dir * t;
        // MITER LIMIT: at a near-parallel joint (an arc prow's chords) the
        // line intersection flies arbitrarily far and the ring grows spikes
        // (device: the haywire tower top). Fall back to a bevel-ish offset —
        // the vertex translated by its own edge normal.
        if ((q - p[i]).length() > std::fabs(d) * 4.0 + 0.5) q = l1.pt;
        out[i] = q;
    }
    return out;
}

// One plan edge as a facade rectangle: outward for CCW is the RIGHT of a->b.

// A horizontal SLAB filling the plan: triangulated top + underside, plus a
// side band around the outline — roof decks, cornice tiers, ground pads.
void emitPlanRing(BuildingMesh& out, const Poly2& outer, const Poly2& hole,
                  Real yTop, Real thick, PartId part, const Vec3& col) {
    // a slab with a hole: the mesh library's plan prism (its hole now walled too -- it was open round the well)
    if (outer.size() < 3) return;
    RenderMesh m;
    MeshBuilder::emitPlanPrism(m, outer, {hole}, yTop - thick, yTop, col);
    appendToPart(out, part, m);
}

// `holes`: what it is cut around (a core's shafts, coreSlabHoles), walled.
void emitPlanSlab(BuildingMesh& out, const Poly2& pl, Real yTop, Real thick,
                  PartId part, const Vec3& col, const std::vector<Poly2>& holes = {}) {
    if (pl.size() < 3) return;
    RenderMesh m;
    MeshBuilder::emitPlanPrism(m, pl, holes, yTop - thick, yTop, col);
    appendToPart(out, part, m);
}

// A real LIP around the roof (device: "the roof tops don't really have a lip
// around them"): an upstand RING following the plan outline — outer face on
// the plan line, 0.24 m thick, usually in the facade's own material — capped
// by a slightly oversailing darker coping. Built as MITERED rings (the same
// offset construction the road ribbons use — device: "reuse ... to miter the
// ends together") so the lip is one continuous piece of geometry that turns
// every corner cleanly, instead of overlapping per-edge boxes.
void emitPlanParapet(BuildingMesh& out, const Poly2& pl, Real roofY, Real h,
                     const Vec3& wallCol, PartId wallPart,
                     const Vec3& copingCol) {
    if (h <= 0 || pl.size() < 3) return;
    const Real th = 0.24;    // upstand thickness
    const Real lip = 0.05;   // coping oversail, in and out
    const Real ch = 0.09;    // coping height
    Poly2 O = pl;            // upstand outer ring: ON the plan line
    ensureCCW(O);
    const Poly2 I = offsetPlan(O, th);             // upstand inner ring
    const Poly2 Oc = offsetPlan(O, -lip);          // coping outer ring
    const Poly2 Ic = offsetPlan(O, th + lip);      // coping inner ring
    const std::size_t n = O.size();
    if (I.size() != n || Oc.size() != n || Ic.size() != n) return;
    RenderMesh wall, cop;
    // the upstand: a ring wall, its outer face on the plan line and its inner one facing the roof (the coping's
    // underside closes its top); the coping: an oversailing ring slab
    MeshBuilder::emitPlanPrism(wall, O, {I}, roofY, roofY + h, wallCol, kFaceSides);
    MeshBuilder::emitPlanPrism(cop, Oc, {Ic}, roofY + h, roofY + h + ch, copingCol);
    appendToPart(out, wallPart, wall);
    appendToPart(out, PartId::Trim, cop);
}

}  // namespace

// ---- MESH OPS (the small op library: lathe / steps / array-composed) -------
// The classical vocabulary is lathe-and-array shaped: a column is a lathe
// profile, a colonnade is an array of columns, a dome is a lathe, a rotunda
// is a drum + a radial array + a dome. These ops live here (and mesh.lathe in
// Lua) so recipes COMPOSE them instead of hand-emitting quads.

RenderMesh latheMesh(const Vec3& c, const std::vector<Vec2>& prof, int segs,
                     const Vec3& col) {
    // the mesh library's lathe, faceted (it was a second lathe of its own here)
    std::vector<std::pair<double, double>> p;
    for (const Vec2& q : prof) p.push_back({q.x, q.y});
    LatheStyle st;
    st.faceted = true;
    st.centre = c;
    st.color = col;
    return MeshBuilder::lathe(p, segs, st);
}

namespace {

static void emitLathe(BuildingMesh& out, PartId part, const Vec3& c,
                      const std::vector<Vec2>& prof, int segs, const Vec3& col) {
    appendToPart(out, part, latheMesh(c, prof, segs, col));
}

// A CLASSICAL COLUMN: square plinth, lathe-turned shaft with base rings,
// entasis taper and a flared capital, square abacus. `r3/f3` orient the
// square caps with the facade so rotated buildings stay coherent.
static void emitColumn(BuildingMesh& out, const Vec3& base, Real h, Real r,
                       const Vec3& r3, const Vec3& f3, PartId part,
                       const Vec3& col) {
    if (h < 1.2) return;
    const Vec3 up(0, 1, 0);
    emitBox(out, Scope{base - r3 * (r * 1.35) - f3 * (r * 1.35), {r3, up, f3},
                       Vec3(r * 2.7, 0.16, r * 2.7)}, part, col);
    std::vector<Vec2> prof = {
        {r * 1.20, 0.16},          {r * 1.20, 0.30},
        {r * 1.00, 0.42},          {r * 0.98, h * 0.55},
        {r * 0.84, h - 0.34},      {r * 1.10, h - 0.22},
        {r * 1.14, h - 0.12}};
    emitLathe(out, part, base, prof, 10, col);
    emitBox(out, Scope{base + Vec3(0, h - 0.12, 0) - r3 * (r * 1.3) - f3 * (r * 1.3),
                       {r3, up, f3}, Vec3(r * 2.6, 0.12, r * 2.6)}, part, col);
}

// ENTRANCE STEPS: a porch platform under the door with descending steps —
// centred on `cx` along the face, growing outward from the wall plane.
static void emitEntranceSteps(BuildingMesh& out, const Face& fr, Real cx,
                              Real w, Real platformH, Real platformD,
                              PartId part, const Vec3& col,
                              Real dropBelow = 0) {
    const Vec3 up(0, 1, 0);
    // `dropBelow` extends the run below the storey base to the REAL ground
    // at the entrance (lot layer's sample): the whole stoop grows taller and
    // gains steps, instead of the old fixed platform hovering when the
    // ground fell away (device: "floating steps that aren't reachable").
    const Real total = platformH + std::max(Real(0), dropBelow);
    const int n = std::max(1, static_cast<int>(total / 0.16));
    const Real rise = total / n, run = 0.34;
    Vec3 o = fr.at(cx - w * 0.5, 0) - up * std::max(Real(0), dropBelow);
    // The platform itself (its top hides the door's lowest strip — the
    // threshold reads at platform height).
    emitBox(out, Scope{o, {fr.h, up, fr.n}, Vec3(w, total, platformD)},
            part, col);
    // Steps descend outward: box i tops out one rise lower than the last.
    for (int i = 0; i + 1 < n; ++i) {
        Vec3 so = o + fr.n * (platformD + i * run);
        emitBox(out, Scope{so, {fr.h, up, fr.n},
                           Vec3(w, total - rise * (i + 1), run)},
                part, col);
    }
}

// PORTICO: the columned porch — steps + platform, a colonnade, an
// entablature beam and a triangular pediment. The classical civic front.
static void emitPortico(BuildingMesh& out, const Face& fr,
                        const BuildingParams& bp, int nCols, const Vec3& col) {
    const Vec3 up(0, 1, 0);
    nCols = std::max(2, nCols);
    const Real depth = std::min(Real(3.4), std::max(Real(2.2), fr.width * 0.16));
    Real span = std::min(fr.width * 0.72, (nCols - 1) * 3.4 + 1.0);
    const Real x0 = (fr.width - span) * 0.5;
    const Real platformH = 0.45;
    const Real colH = std::min(fr.height - 1.2, fr.height * 0.82) - platformH;
    if (colH < 2.0) return;
    // Porch platform + steps across the whole colonnade span.
    emitEntranceSteps(out, fr, fr.width * 0.5, span + 1.2, platformH,
                      depth + 0.4, PartId::Concrete, col * 0.92,
                      bp.entranceDropBelow);
    // The colonnade (a linear ARRAY of lathe columns).
    const Real r = std::min(Real(0.30), 0.02 * colH + 0.16);
    for (int i = 0; i < nCols; ++i) {
        const Real x = x0 + span * (Real(i) / (nCols - 1));
        Vec3 cb = fr.at(x, platformH) + fr.n * (depth - r * 1.6);
        emitColumn(out, cb, colH, r, fr.h, fr.n, PartId::Trim, col);
    }
    // Entablature: the beam the columns carry, back to the wall.
    const Real eb = platformH + colH;
    Vec3 eo = fr.at(x0 - 0.5, eb);
    emitBox(out, Scope{eo, {fr.h, up, fr.n}, Vec3(span + 1.0, 0.5, depth + 0.15)},
            PartId::Trim, col);
    // Pediment: a triangular prism — front/back tympanum triangles + two
    // raking roof slopes over the entablature.
    const Real pw = span + 1.0, ph = pw * 0.16, pd = depth + 0.15;
    Vec3 A = fr.at(x0 - 0.5, eb + 0.5), B = A + fr.h * pw;
    Vec3 Af = A + fr.n * pd, Bf = B + fr.n * pd;
    Vec3 apex = A + fr.h * (pw * 0.5) + up * ph;
    Vec3 apexF = apex + fr.n * pd;
    RenderMesh ped;
    MeshBuilder::emitTri(ped, Af, Bf, apexF, fr.n, col);            // front face
    MeshBuilder::emitTri(ped, B, A, apex, fr.n * -1, col);          // back face
    Vec3 nL = normalize(cross(fr.n * -1, apex - A));
    Vec3 nR = normalize(cross(Bf - B, apex - B));
    MeshBuilder::emitQuad(ped, A, Af, apexF, apex, nL, col * 0.96);              // left slope
    MeshBuilder::emitQuad(ped, Bf, B, apex, apexF, nR, col * 0.96);              // right slope
    appendToPart(out, PartId::Trim, ped);
}

// ROTUNDA: drum + radial colonnade + entablature ring + dome + cupola — the
// capitol crown, all lathe-and-array.
static void emitRotunda(BuildingMesh& out, const Vec3& c, Real R, Real roofY,
                        const Vec3& r3, const Vec3& f3, const Vec3& wallCol,
                        const Vec3& trimCol, bool columns) {
    const Real drumH = std::max(Real(2.6), R * 0.85);
    Vec3 cc(c.x, 0, c.z);
    // Solid inner drum.
    emitTube(out, cc, R * 0.82, roofY, roofY + drumH, 20, PartId::Stucco, wallCol);
    emitDisc(out, cc, R * 0.82, roofY + drumH, 20, PartId::Stucco, wallCol, true);
    // The colonnade ring (a RADIAL array of columns).
    const int nCols = std::max(8, static_cast<int>(R * 4));
    const Real tau = 6.283185307179586;
    for (int i = 0; i < nCols && columns; ++i) {
        const Real a = tau * i / nCols;
        Vec3 cb(c.x + std::cos(a) * R, roofY, c.z + std::sin(a) * R);
        emitColumn(out, cb, drumH - 0.5, std::min(Real(0.24), R * 0.09),
                   r3, f3, PartId::Trim, trimCol);
    }
    // Entablature ring over the columns, then the dome + cupola + finial.
    emitTube(out, cc, R + 0.35, roofY + drumH - 0.5, roofY + drumH + 0.1, 20,
             PartId::Trim, trimCol);
    emitDisc(out, cc, R + 0.35, roofY + drumH + 0.1, 20, PartId::Trim, trimCol, true);
    std::vector<Vec2> dome;
    const int DN = 6;
    for (int i = 0; i <= DN; ++i) {
        const Real t = Real(i) / DN * 1.5707963;
        dome.push_back(Vec2(R * 0.86 * std::cos(t),
                            drumH + 0.1 + R * 0.62 * std::sin(t)));
    }
    emitLathe(out, PartId::Roof, Vec3(c.x, roofY, c.z), dome, 20,
              trimCol * 0.9);
    std::vector<Vec2> cupola = {{R * 0.14, drumH + 0.1 + R * 0.60},
                                {R * 0.14, drumH + 0.1 + R * 0.62 + 0.9},
                                {R * 0.02, drumH + 0.1 + R * 0.62 + 1.4},
                                {0.0, drumH + 0.1 + R * 0.62 + 1.6}};
    emitLathe(out, PartId::Trim, Vec3(c.x, roofY, c.z), cupola, 10, trimCol);
}

// BALCONIES: one slab + railing per facade bay, hung at floor level over a
// street-facing edge (the condo / modern-flat vocabulary). Same bay math as
// the facade splitter, so balconies land under their windows.
static void emitBalconyRun(BuildingMesh& out, const Face& fr,
                           const BuildingParams& p) {
    const Vec3 up(0, 1, 0);
    const int bays = std::max(
        1, static_cast<int>(std::lround(fr.width / std::max(p.bayWidth, Real(0.5)))));
    const Real bw = fr.width / bays;
    const Real w = std::min(bw - 0.9, Real(3.2));
    if (w < 1.2) return;
    const Real depth = 1.25, railH = 0.95;
    const Vec3 railCol(0.22, 0.23, 0.25);
    for (int b = 0; b < bays; ++b) {
        if (fr.blind1 > fr.blind0 && b * bw < fr.blind1 && (b + 1) * bw > fr.blind0) continue;   // (no window behind it)
        const Real cx = (b + 0.5) * bw;
        emitBox(out, Scope{fr.at(cx - w * 0.5, -0.07), {fr.h, up, fr.n},
                           Vec3(w, 0.14, depth)},
                PartId::Concrete, p.trimColor);
        emitBox(out, Scope{fr.at(cx - w * 0.5, 0.07) + fr.n * (depth - 0.06),
                           {fr.h, up, fr.n}, Vec3(w, railH, 0.06)},
                PartId::Metal, railCol);
        emitBox(out, Scope{fr.at(cx - w * 0.5, 0.07), {fr.h, up, fr.n},
                           Vec3(0.06, railH, depth)},
                PartId::Metal, railCol);
        emitBox(out, Scope{fr.at(cx + w * 0.5 - 0.06, 0.07), {fr.h, up, fr.n},
                           Vec3(0.06, railH, depth)},
                PartId::Metal, railCol);
    }
}

// The kit's name of the building's own wall material (kitPartNamed reads it back).
static const char* kitWallName(PartId part) {
    switch (part) {
        case PartId::Brick: return "brick";
        case PartId::Stucco: return "stucco";
        case PartId::Concrete: return "concrete";
        case PartId::Siding: return "siding";
        case PartId::Metal: return "sheet";
        default: return "wall";
    }
}
// The building's look, one number for all of its pieces: a kit reads its style and its paint off it.
static int kitLook(const BuildingParams& p) { return static_cast<int>((p.seed ^ (p.seed >> 11)) % 20u); }

// (one piece for every bay of one size)
static Real kitMm(Real v) { return std::round(v * 1000.0) / 1000.0; }
// What every piece of a building's kit is told: its look, its wall's material and its colours.
static nlohmann::json kitDress(const BuildingParams& p, const Vec3& wallColor) {
    nlohmann::json args = {{"look", kitLook(p)}, {"wall", kitWallName(p.wallPart)},
                           {"color", {kitMm(wallColor.x), kitMm(wallColor.y), kitMm(wallColor.z)}},
                           {"trim", {kitMm(p.trimColor.x), kitMm(p.trimColor.y), kitMm(p.trimColor.z)}}};
    if (const KitLook* look = kitLookFor(p); look != nullptr) {
        args["style"] = look->style;
        if (!look->roofs.empty()) {
            const Vec3 c = kitColour(look->roofs, p.seed, 3);
            args["roof"] = {kitMm(c.x), kitMm(c.y), kitMm(c.z)};
        }
    }
    return args;
}

static Real entranceDoorX(const Face& fr, const BuildingParams& p) {
    for (const BayOpening& o : facadeLayout(fr, FacadeMode::Entrance, p).open)
        if (o.entrance && !o.shopDoor) return (o.x0 + o.x1) * 0.5;
    return fr.width * 0.5;
}
// PORCH: the covered timber entrance — platform + steps, corner posts, and a
// flat canopy with a fascia board — centred on the door (bungalow/craftsman).
static void emitPorch(BuildingMesh& out, const Face& fr,
                      const BuildingParams& p, const Vec3& wallColor, Real cx) {
    const Vec3 up(0, 1, 0);
    const Real w = std::min(2 * std::min(cx, fr.width - cx) - 0.4, Real(4.6));   // (as wide either side of the door)
    if (w < 2.2) return;
    const Real depth = 1.9, platH = 0.28;
    const Real roofY = std::min(fr.height - 0.3, Real(2.75));
    const Vec3 wood = materialFor(PartId::Wood, p.wallColor).albedo;
    emitEntranceSteps(out, fr, cx, w, platH, depth, PartId::Concrete,
                      p.trimColor * 0.9, p.entranceDropBelow);
    if (const FacadeKit* kit = facadeKit(p.facadeKit); kit != nullptr && !kit->porch.empty()) {
        nlohmann::json args = kitDress(p, wallColor);
        args.update({{"w", kitMm(w)}, {"depth", kitMm(depth)}, {"plat", kitMm(platH)}, {"top", kitMm(roofY)}, {"wall_top", kitMm(fr.height)}});
        appendKitPiece(out, kit->porch, args, kitFrameOf(fr, cx - w * 0.5));
        return;
    }
    const int posts = w > 3.6 ? 3 : 2;
    for (int i = 0; i < posts; ++i) {
        const Real x = cx - w * 0.5 + 0.12 + (w - 0.38) * (Real(i) / (posts - 1));
        emitBox(out, Scope{fr.at(x, platH) + fr.n * (depth - 0.24),
                           {fr.h, up, fr.n}, Vec3(0.14, roofY - platH, 0.14)},
                PartId::Wood, wood * 0.9);
    }
    emitBox(out, Scope{fr.at(cx - w * 0.5 - 0.25, roofY), {fr.h, up, fr.n},
                       Vec3(w + 0.5, 0.10, depth + 0.35)},
            PartId::Roof, materialFor(PartId::Roof, p.wallColor).albedo);
    emitBox(out, Scope{fr.at(cx - w * 0.5 - 0.25, roofY - 0.16) +
                           fr.n * (depth + 0.29),
                       {fr.h, up, fr.n}, Vec3(w + 0.5, 0.18, 0.06)},
            PartId::Wood, wood);
}

// OPEN PARKING DECK storey: a solid spandrel band below, an open air gap, a
// thin top edge band, and slim piers per bay — plus a guard rail across the
// opening. The caller lays a deck slab per storey so the openings read as
// floors, not holes.
static void emitParkingDeckRect(BuildingMesh& out, const Face& fr,
                                const BuildingParams& p, const Vec3& wallColor) {
    const Vec3 up(0, 1, 0);
    RenderMesh wall;
    const Real spandrel = std::min(Real(1.05), fr.height * 0.35);
    const Real band = 0.30;
    MeshBuilder::emitQuad(wall, fr.at(0, 0), fr.at(fr.width, 0), fr.at(fr.width, spandrel),
             fr.at(0, spandrel), fr.n, wallColor);
    MeshBuilder::emitQuad(wall, fr.at(0, fr.height - band), fr.at(fr.width, fr.height - band),
             fr.at(fr.width, fr.height), fr.at(0, fr.height), fr.n, wallColor);
    appendToPart(out, p.wallPart, wall);
    const int bays = std::max(
        1, static_cast<int>(std::lround(fr.width / std::max(p.bayWidth, Real(0.5)))));
    const Real bw = fr.width / bays;
    for (int b = 0; b <= bays; ++b) {
        const Real x = std::min(std::max(b * bw - 0.14, Real(0)), fr.width - 0.28);
        emitBox(out, Scope{fr.at(x, 0) - fr.n * 0.05, {fr.h, up, fr.n},
                           Vec3(0.28, fr.height, 0.30)},
                PartId::Concrete, wallColor * 0.94);
    }
    emitBox(out, Scope{fr.at(0, spandrel + 0.32) - fr.n * 0.02,
                       {fr.h, up, fr.n}, Vec3(fr.width, 0.05, 0.05)},
            PartId::Metal, Vec3(0.25, 0.26, 0.28));
}

// ART-DECO SPIRE CROWN: stepped setback blocks over the top tier and a
// lathe-turned mast — the skyline finial (replaces the mechanical penthouse).
// Returns the crown's rise above roofY.
// THE TOP of a tower (buildings M2; Glenn, 2026-09-30: "tops ... the skyline is where variety shows most"): what
// stands on the roof against the sky, by BuildingParams::top --
//   2 SCREEN   the curtain wall run on past the roof, a storey and a half of glass hiding the plant;
//   3 SLOPED   a single-pitch glass roof across the short side (Citigroup Center);
//   4 FACETED  a truncated glass pyramid and a mast (Bank of America Plaza), glowing at night on half of them;
//   5 LANTERN  a lit glass box set back on the roof, capped -- the skyline's lamp after dark;
//   6 FRAME    an open frame of posts and beams, a storey and a half tall (the open crowns of the new towers);
//   7 ANTENNAS two masts on the long axis (Sears);
//   8 MAST     one mast on a plinth (One World Trade Center).
// The plan forms (screen, faceted, lantern, frame) take any CONVEX top plan, octagon and drum included; sloped needs a
// rect-ish top. A top that cannot stand on this plan returns 0 and the caller keeps the penthouse. Returns the rise
// above roofY. `bodyH` is the building's height to the roof (the masts scale with it).
static Real emitTowerTop(BuildingMesh& out, const Poly2& topIn, Real roofY, Real bodyH, const BuildingParams& p,
                         const Vec3& /*wallColor*/, bool full, bool rectish, const Vec2* mastAt) {
    if (topIn.size() < 3 || p.top < 2 || p.top > 8) return 0;   // (9: a bare deck)
    Poly2 top = topIn;
    ensureCCW(top);
    bool convex = true;
    for (std::size_t i = 0; i < top.size(); ++i) {
        const Vec2 a = top[i], b = top[(i + 1) % top.size()], c = top[(i + 2) % top.size()];
        if ((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x) < -1e-6) { convex = false; break; }
    }
    const OBB2 obb = orientedBoundingBox(top);
    const Real shortW = 2 * std::min(obb.half[0], obb.half[1]);
    const Real fh = std::max(Real(3.0), p.floorHeight);
    const Vec2 c2 = centroid(top);
    const Vec3 up(0, 1, 0);
    const Vec3 glass = p.curtainWall ? curtainGlassColour(p.glassTint, glassGrey()) : glassGrey();
    const Vec3 metal = curtainMullionColour(p.mullionTone);
    const uint32_t h = positionHash(Vec3(c2.x, roofY, c2.y) + Vec3(0.17, 0.41, 0.83));
    RenderMesh glassM, litM, metalM, roofM;
    auto Y = [](const Vec2& v, Real y) { return Vec3(v.x, y, v.y); };
    // Every face here is wound to the way it FACES, said outright: the corner order said it before, and the walls
    // round a CCW plan came out facing in (2026-10-16, the facade crack audit: a lantern's lit glass and a
    // screen's glass seen only from inside, the dark back shown to the street).
    auto quad = [](RenderMesh& m, const Vec3& a, const Vec3& b, const Vec3& cc, const Vec3& d, const Vec3& facing,
                   const Vec3& col) { MeshBuilder::emitQuad(m, a, b, cc, d, normalize(facing), col); };
    auto outOf = [](const Vec2& a, const Vec2& b) {   // a CCW plan edge's outward normal
        const Vec2 n = normalize(Vec2(b.y - a.y, a.x - b.x));
        return Vec3(n.x, 0, n.y);
    };
    auto awayFrom = [](const Vec3& centre, const Vec3& a, const Vec3& b, const Vec3& d) {   // a convex solid's face
        Vec3 n = normalize(cross(b - a, d - a));
        return dot(n, a - centre) < 0 ? n * -1.0 : n;
    };
    // A vertical box post or beam (metal), centred on a segment's foot.
    auto post = [&](const Vec2& at, Real y0, Real hgt, Real w) {
        emitBox(out, Scope{Vec3(at.x - w * 0.5, y0, at.y - w * 0.5), {Vec3(1, 0, 0), up, Vec3(0, 0, 1)}, Vec3(w, hgt, w)},
                PartId::Detail, metal * 1.1);
    };
    auto beacon = [&](const Vec3& at) {
        emitBox(out, Scope{at - Vec3(0.2, 0, 0.2), {Vec3(1, 0, 0), up, Vec3(0, 0, 1)}, Vec3(0.4, 0.5, 0.4)},
                PartId::Beacon, Vec3(1.0, 0.04, 0.02));
        out.attaches.push_back({at + Vec3(0, 0.25, 0), up, "beacon"});
    };
    // A mast: three stacked, narrowing boxes and a beacon at the tip.
    auto record = [&](RoofItem::Kind kind, Poly2 fp, Real y0, Real hgt) {
        if (fp.size() < 3 || hgt <= 0) return;
        ensureCCW(fp);
        RoofItem ri;
        ri.kind = kind;
        ri.footprint = std::move(fp);
        ri.y0 = y0;
        ri.h = hgt;
        out.roof.push_back(ri);
    };
    auto mast = [&](const Vec2& at, Real y0, Real hgt, Real w, const Vec3& col) {
        record(RoofItem::Kind::Mast, Poly2{at + Vec2(-w * 0.5, -w * 0.5), at + Vec2(w * 0.5, -w * 0.5), at + Vec2(w * 0.5, w * 0.5), at + Vec2(-w * 0.5, w * 0.5)}, y0, hgt);
        Real y = y0;
        const Real seg[3] = {0.45, 0.35, 0.20}, wid[3] = {1.0, 0.7, 0.4};
        for (int k = 0; k < 3; ++k) {
            const Real ww = w * wid[k], hh = hgt * seg[k];
            emitBox(out, Scope{Vec3(at.x - ww * 0.5, y, at.y - ww * 0.5), {Vec3(1, 0, 0), up, Vec3(0, 0, 1)}, Vec3(ww, hh, ww)},
                    PartId::Detail, col);
            y += hh;
        }
        beacon(Vec3(at.x, y, at.y));
        return y - y0;
    };
    const Real mastHeight = std::clamp(bodyH * 0.25, Real(25), Real(120));   // the MAST top's
    const Vec3 mastCol(0.78, 0.79, 0.80);
    // The glass screen around a plan, `H` tall: glass outside, a dark back inside, a mullion every bay, a cap.
    auto screen = [&](const Poly2& pl, Real y0, Real H) {
        record(RoofItem::Kind::Screen, pl, y0, H);
        for (std::size_t e = 0; e < pl.size(); ++e) {
            const Vec2 a = pl[e], b = pl[(e + 1) % pl.size()];
            const Real W = (b - a).length();
            if (W < 0.3) continue;
            quad(glassM, Y(a, y0), Y(b, y0), Y(b, y0 + H), Y(a, y0 + H), outOf(a, b), glass);
            quad(metalM, Y(b, y0), Y(a, y0), Y(a, y0 + H), Y(b, y0 + H), outOf(a, b) * -1.0, Vec3(0.10, 0.10, 0.11));
            const int bays = std::max(1, static_cast<int>(std::lround(W / 3.0)));
            if (full)
                for (int k = 0; k <= bays; ++k) {
                    const Vec2 at = a + (b - a) * (static_cast<Real>(k) / bays);
                    const Vec2 n = normalize(Vec2(b.y - a.y, a.x - b.x));   // outward (CCW)
                    const Vec2 o = at + n * 0.08;
                    quad(metalM, Y(o - normalize(b - a) * 0.06, y0), Y(o + normalize(b - a) * 0.06, y0),
                         Y(o + normalize(b - a) * 0.06, y0 + H), Y(o - normalize(b - a) * 0.06, y0 + H), outOf(a, b), metal);
                }
        }
        emitPlanParapet(out, pl, y0 + H - 0.05, 0.05, metal, PartId::Detail, metal);
    };
    Real rise = 0;
    switch (p.top) {
        case 2: {   // SCREEN
            const Real H = std::clamp(fh * 1.6, Real(5.0), Real(9.0));
            screen(top, roofY, H);
            rise = H;
            if (mastAt != nullptr) {   // the mast of a roof the stairs reach: on the stair head's lid, the deck open round it
                const Real foot = kBulkheadH + 0.15;
                rise = std::max(rise, foot + mast(*mastAt, roofY + foot, mastHeight, 2.2, mastCol));
            }
            break;
        }
        case 3: {   // SLOPED
            if (!rectish) return 0;
            const int la = obb.longAxis(), sa = 1 - la;
            const Vec2 L = obb.axis[la] * obb.half[la], S = obb.axis[sa] * obb.half[sa];
            const Vec2 o = obb.center;
            const Real H = shortW * (0.55 + 0.35 * ((h & 0xffu) / 255.0));
            // Low edge on -S, high edge on +S.
            const Vec3 A = Y(o - L - S, roofY), B = Y(o + L - S, roofY), C = Y(o + L + S, roofY), D = Y(o - L + S, roofY);
            const Vec3 Cu = C + up * H, Du = D + up * H;
            record(RoofItem::Kind::Sloped, Poly2{o - L - S, o + L - S, o + L + S, o - L + S}, roofY, H);
            const Vec3 mid = (A + B + C + D) * 0.25 + up * (H / 3);   // inside the wedge
            const Vec3 slopeOut = awayFrom(mid, A, B, Du);
            quad(glassM, A, B, Cu, Du, slopeOut, glass);                     // the slope
            quad(glassM, C, D, Du, Cu, awayFrom(mid, C, D, Cu), glass);      // the tall back face
            MeshBuilder::emitTri(glassM, B, C, Cu, awayFrom(mid, B, C, Cu), glass);
            MeshBuilder::emitTri(glassM, D, A, Du, awayFrom(mid, D, A, Du), glass);
            if (full) {   // mullion lines down the slope
                const int n = std::max(2, static_cast<int>((obb.half[la] * 2) / 3.0));
                for (int k = 1; k < n; ++k) {
                    const Real t = static_cast<Real>(k) / n;
                    const Vec3 lo = A + (B - A) * t, hi = Du + (Cu - Du) * t;
                    const Vec3 side = normalize(B - A) * 0.07, lift = slopeOut * 0.05;
                    quad(metalM, lo - side + lift, lo + side + lift, hi + side + lift, hi - side + lift, slopeOut, metal);
                }
            }
            rise = H;
            break;
        }
        case 4: {   // FACETED
            if (!convex) return 0;
            const Real H = shortW * (0.55 + 0.25 * ((h & 0xffu) / 255.0));
            Poly2 lo = offsetPlan(top, 0.4), hi = top;
            for (Vec2& v : hi) v = c2 + (v - c2) * 0.14;
            record(RoofItem::Kind::Pyramid, lo, roofY, H);
            const bool glow = ((h >> 8) & 1u) != 0;
            // A masonry tower's pyramid is METAL -- verdigris copper, bright copper or slate -- not glass.
            static const Vec3 kRoofMetal[3] = {{0.45, 0.72, 0.60}, {0.80, 0.45, 0.28}, {0.30, 0.32, 0.36}};
            RenderMesh& faces = glow ? litM : (p.curtainWall ? glassM : metalM);
            const Vec3 faceCol = glow ? Vec3(0.95, 0.90, 0.80) : p.curtainWall ? glass : kRoofMetal[(h >> 12) % 3];
            for (std::size_t e = 0; e < lo.size() && e < hi.size(); ++e) {
                const std::size_t f = (e + 1) % lo.size();
                const Vec3 mid = Y(c2, roofY + H * 0.3);   // inside the pyramid
                const Vec3 faceOut = awayFrom(mid, Y(lo[e], roofY), Y(lo[f], roofY), Y(hi[e], roofY + H));
                quad(faces, Y(lo[e], roofY), Y(lo[f], roofY), Y(hi[f], roofY + H), Y(hi[e], roofY + H), faceOut, faceCol);
                if (full) {   // a metal rib up each arris
                    const Vec3 a = Y(lo[e], roofY), b = Y(hi[e], roofY + H);
                    const Vec3 side = normalize(Y(lo[f], roofY) - a) * 0.09;
                    const Vec3 lift = faceOut * 0.03;   // off the face it lies on
                    quad(metalM, a - side + lift, a + side + lift, b + side * 0.4 + lift, b - side * 0.4 + lift, faceOut, metal);
                }
            }
            emitPlanSlab(out, hi, roofY + H + 0.3, 0.3, PartId::Roof, metal);
            rise = H + 0.3 + mast(c2, roofY + H + 0.3, std::clamp(H * 0.6, Real(6), Real(30)), 0.9, metal * 1.2);
            break;
        }
        case 5: {   // LANTERN
            if (!convex) return 0;
            const Poly2 lan = offsetPlan(top, std::max(Real(2.0), shortW * 0.18));
            if (lan.size() < 3 || std::fabs(area(lan)) < 20) return 0;
            const Real H = fh * 2.0;
            record(RoofItem::Kind::Lantern, lan, roofY, H);
            for (std::size_t e = 0; e < lan.size(); ++e) {
                const Vec2 a = lan[e], b = lan[(e + 1) % lan.size()];
                quad(litM, Y(a, roofY), Y(b, roofY), Y(b, roofY + H), Y(a, roofY + H), outOf(a, b), Vec3(0.95, 0.92, 0.85));
            }
            if (full)
                for (const Vec2& v : lan) post(v, roofY, H, 0.35);
            emitPlanSlab(out, offsetPlan(lan, -0.5), roofY + H + 0.6, 0.6, PartId::Roof, metal);
            rise = H + 0.6;
            break;
        }
        case 6: {   // FRAME
            if (!convex) return 0;
            const Real H = fh * 1.6, w = 0.55;
            const Poly2 ring = offsetPlan(top, 0.3);
            for (std::size_t e = 0; e < ring.size(); ++e) {
                const Vec2 a = ring[e], b = ring[(e + 1) % ring.size()];
                const Real W = (b - a).length();
                const int n = std::max(1, static_cast<int>(std::lround(W / 4.5)));
                for (int k = 0; k < n; ++k) {
                    const Vec2 pq = a + (b - a) * (static_cast<Real>(k) / n);
                    post(pq, roofY, H, w);
                    record(RoofItem::Kind::Frame, Poly2{pq + Vec2(-w * 0.5, -w * 0.5), pq + Vec2(w * 0.5, -w * 0.5), pq + Vec2(w * 0.5, w * 0.5), pq + Vec2(-w * 0.5, w * 0.5)}, roofY, H);
                }
                // The ring beam along the edge.
                const Vec2 d = normalize(b - a), nn(-d.y, d.x);
                const Vec2 a0 = a + nn * (w * 0.5), b0 = b + nn * (w * 0.5), a1 = a - nn * (w * 0.5), b1 = b - nn * (w * 0.5);
                // (nn is the plan's inside: a0/b0 the beam's inner edge, a1/b1 its outer)
                const Vec3 inV(nn.x, 0, nn.y);
                quad(metalM, Y(a1, roofY + H), Y(b1, roofY + H), Y(b0, roofY + H), Y(a0, roofY + H), up, metal * 1.1);
                quad(metalM, Y(a1, roofY + H - w), Y(b1, roofY + H - w), Y(b1, roofY + H), Y(a1, roofY + H), inV * -1.0, metal * 1.1);
                quad(metalM, Y(b0, roofY + H - w), Y(a0, roofY + H - w), Y(a0, roofY + H), Y(b0, roofY + H), inV, metal * 1.1);
                quad(metalM, Y(a0, roofY + H - w), Y(b0, roofY + H - w), Y(b1, roofY + H - w), Y(a1, roofY + H - w), up * -1.0, metal * 1.1);
            }
            rise = H;
            break;
        }
        case 7: {   // ANTENNAS
            const int la = obb.longAxis();
            const Vec2 L = obb.axis[la] * (obb.half[la] * 0.45);
            const Real Hm = std::clamp(bodyH * 0.18, Real(20), Real(90));
            const Vec3 white(0.82, 0.82, 0.80);
            const Real r1 = mast(obb.center - L, roofY, Hm, 1.6, white);
            const Real r2 = mast(obb.center + L, roofY, Hm * (0.88 + 0.12 * ((h & 0xffu) / 255.0)), 1.6, white);
            rise = std::max(r1, r2);
            break;
        }
        case 8: {   // MAST
            if (!convex) return 0;
            const Poly2 plinth = offsetPlan(top, shortW * 0.3);
            if (plinth.size() >= 3) screen(plinth, roofY, fh);
            rise = fh + mast(c2, roofY + fh, mastHeight, 2.2, mastCol);
            break;
        }
        default: return 0;
    }
    appendToPart(out, PartId::Glass, glassM);
    appendToPart(out, PartId::LitBand, litM);
    appendToPart(out, PartId::Detail, metalM);
    appendToPart(out, PartId::Roof, roofM);
    return rise;
}


// THE EXPOSED EDGES of a lower tier (buildings M10): the stretches of its outline that are roof edge, not wall --
// what is left of each edge once the stretches an upper tier's edges run along (collinear, within 5 cm) are taken
// out. A setback tier sits wholly inside the one below and covers nothing: then `covered` is false and the caller
// keeps the closed parapet ring exactly as before. A FLUSH face (a bundled tube that drops out, a feathered step)
// covers part of the outline: only the rest gets a parapet, so no ledge wraps round the tower at the drop-off.
struct ExposedRun { Vec2 a, b; };
static std::vector<ExposedRun> exposedRuns(const Poly2& lowerIn, const Poly2& upperIn, bool& covered) {
    Poly2 lower = lowerIn, upper = upperIn;
    ensureCCW(lower); ensureCCW(upper);
    std::vector<ExposedRun> runs;
    covered = false;
    for (std::size_t i = 0; i < lower.size(); ++i) {
        const Vec2 a = lower[i], b = lower[(i + 1) % lower.size()];
        const Real L = (b - a).length();
        if (L < 1e-6) continue;
        const Vec2 d = (b - a) * (1.0 / L);
        std::vector<std::pair<Real, Real>> cov;
        for (std::size_t j = 0; j < upper.size(); ++j) {
            const Vec2 c = upper[j], e = upper[(j + 1) % upper.size()];
            auto off = [&](const Vec2& q) { return std::fabs(cross(d, q - a)); };
            if (off(c) > 0.05 || off(e) > 0.05) continue;
            Real t0 = dot(c - a, d), t1 = dot(e - a, d);
            if (t0 > t1) std::swap(t0, t1);
            t0 = std::max(t0, Real(0)); t1 = std::min(t1, L);
            if (t1 - t0 > 0.05) cov.push_back({t0, t1});
        }
        if (cov.empty()) { runs.push_back({a, b}); continue; }
        covered = true;
        std::sort(cov.begin(), cov.end());
        Real t = 0;
        for (const auto& [c0, c1] : cov) {
            if (c0 > t + 0.05) runs.push_back({a + d * t, a + d * c0});
            t = std::max(t, c1);
        }
        if (L > t + 0.05) runs.push_back({a + d * t, b});
    }
    return runs;
}

// One straight PARAPET RUN: an upstand `h` tall on the edge a->b of a CCW plan (the interior on its left), its
// coping on top. The open-run sibling of emitPlanParapet's closed ring.
// The pieces of `runs` outside `upper` (an overhanging tier's plate): each run cut into metre pieces, the ones
// whose middle lies inside the plate dropped.
static std::vector<ExposedRun> runsOutside(const std::vector<ExposedRun>& runs, const Poly2& upper) {
    std::vector<ExposedRun> out;
    for (const ExposedRun& r : runs) {
        const Real L = (r.b - r.a).length();
        const int n = std::max(1, static_cast<int>(std::ceil(L)));
        Vec2 start = r.a;
        bool open = false;
        for (int i = 0; i < n; ++i) {
            const Vec2 p0 = r.a + (r.b - r.a) * (static_cast<Real>(i) / n), p1 = r.a + (r.b - r.a) * (static_cast<Real>(i + 1) / n);
            const bool outside = !pointInPolygon(upper, (p0 + p1) * 0.5);
            if (outside && !open) { start = p0; open = true; }
            if (!outside && open) { out.push_back({start, p0}); open = false; }
        }
        if (open) out.push_back({start, r.b});
    }
    return out;
}

static void emitParapetRun(BuildingMesh& out, const Vec2& a, const Vec2& b, Real roofY, Real h, const Vec3& wallCol,
                           PartId wallPart, const Vec3& copingCol) {
    const Real L = (b - a).length();
    if (L < 0.05 || h <= 0) return;
    const Vec2 d = (b - a) * (1.0 / L), in(-d.y, d.x);
    const Real th = 0.24;
    const Vec3 X(d.x, 0, d.y), Z(in.x, 0, in.y);
    emitBox(out, Scope{Vec3(a.x, roofY, a.y), {X, Vec3(0, 1, 0), Z}, Vec3(L, h, th)}, wallPart, wallCol);
    emitBox(out, Scope{Vec3(a.x, roofY + h, a.y) - Z * 0.05, {X, Vec3(0, 1, 0), Z}, Vec3(L, 0.09, th + 0.10)},
            PartId::Trim, copingCol);
}

// A BLANK WALL IN PIECES (ADR-0180): the face either side of the run o0 -> o1 (world XZ on the face's edge), nothing
// across it -- a party wall with a wide opening.
static void emitBlankWallPieces(BuildingMesh& out, const Face& fr, const Vec2& o0, const Vec2& o1, PartId part, const Vec3& col) {
    const Vec2 bl2(fr.bl.x, fr.bl.z), h2(fr.h.x, fr.h.z);
    const Real x0 = std::max(Real(0), dot(o0 - bl2, h2)), x1 = std::min(fr.width, dot(o1 - bl2, h2));
    RenderMesh bw;
    if (x0 > 0.05) MeshBuilder::emitQuad(bw, fr.at(0, 0), fr.at(x0, 0), fr.at(x0, fr.height), fr.at(0, fr.height), fr.n, col);
    if (fr.width - x1 > 0.05) MeshBuilder::emitQuad(bw, fr.at(x1, 0), fr.at(fr.width, 0), fr.at(fr.width, fr.height), fr.at(x1, fr.height), fr.n, col);
    appendToPart(out, part, bw);
}

// A RAILING along a run (issue #105: the plates' edges past the glass, a bridge's sides): a top rail, a mid rail
// and a post every 1.5 m or so, in the balconies' dark metal, `h` high (PARAPET). Posts stand at `a` and before `b`.
static void emitRailingRun(BuildingMesh& out, const Vec2& a, const Vec2& b, Real y, Real h, const Vec3& col) {
    const Real L = (b - a).length();
    if (L < 0.3 || h <= 0) return;
    const Vec2 d = (b - a) * (1.0 / L), in(-d.y, d.x);
    const Vec3 r3(d.x, 0, d.y), f3(in.x, 0, in.y), up(0, 1, 0);
    const Vec3 o(a.x, y, a.y);
    emitBox(out, Scope{o + up * (h - 0.06) - f3 * 0.03, {r3, up, f3}, Vec3(L, 0.06, 0.06)}, PartId::Metal, col);
    emitBox(out, Scope{o + up * (h * 0.5) - f3 * 0.02, {r3, up, f3}, Vec3(L, 0.04, 0.04)}, PartId::Metal, col);
    const int posts = std::max(1, static_cast<int>(std::floor(L / 1.5)));
    for (int i = 0; i < posts; ++i)
        emitBox(out, Scope{o + r3 * (i * (L / posts)) - f3 * 0.03, {r3, up, f3}, Vec3(0.06, h, 0.06)}, PartId::Metal, col);
}

// THE PLATE'S RAILING: every edge of a floor plate whose middle lies past the storey's glass (`glass`, the floor's
// outline) by more than a hand's width is a balcony edge and carries a railing at the plate's top `y`.
static void emitPlateRailings(BuildingMesh& out, const Poly2& plate, const Poly2& glass, Real y) {
    if (plate.size() < 3 || glass.size() < 3) return;
    const Poly2 past = offsetPlan(glass, -0.35);   // (offsetPlan: a negative inset is an outset)
    if (past.size() < 3) return;
    const Vec3 railCol(0.22, 0.23, 0.25);
    const std::size_t n = plate.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2 a = plate[i], b = plate[(i + 1) % n];
        if (pointInPolygon(past, (a + b) * 0.5)) continue;
        emitRailingRun(out, a, b, y, human::PARAPET, railCol);
    }
}

// THE VEIL (envelope.h, ADR-0178): the form's storey outlines (`skin`, indexed as the storeys) as a glass skin,
// each storey's edges ruled up to the next outline's (the outlines share a corner count), floor-to-ceiling glass
// in the building's curtain style; a trim band at its foot on the base storeys' roof, a parapet at its top.
static void emitSkin(BuildingMesh& out, const std::vector<Poly2>& skin, const std::vector<StoreyPlan>& storeys, Real baseY,
                     const BuildingParams& params, FacadeDetail detail) {
    if (skin.empty()) return;
    CurtainStyle cs = curtainStyleOf(params);
    cs.spandrelFrac = 0;                      // floor-to-ceiling: a veil has no floors of its own
    cs.bay = std::max(cs.bay, Real(1.8));
    const Vec3 trim = params.trimColor * 0.85;
    std::size_t first = 0, last = 0;
    for (std::size_t k = 0; k < skin.size() && k < storeys.size(); ++k) {
        if (skin[k].size() < 3) continue;
        if (first == 0) first = k;
        last = k;
        const Real y = baseY + storeys[k].y0, h = storeys[k].h;
        const Poly2* upper = (k + 1 < skin.size() && skin[k + 1].size() == skin[k].size()) ? &skin[k + 1] : nullptr;
        for (std::size_t e = 0; e < skin[k].size(); ++e)
            emitCurtainWallRect(out, upper ? Face::ofEdgeRuled(skin[k], *upper, e, y, h) : Face::ofEdge(skin[k], e, y, h), params.wallColor,
                                detail, false, cs);
    }
    if (first == 0) return;
    emitPlanParapet(out, offsetPlan(skin[first], -0.02), baseY + storeys[first].y0, 0.4, trim, PartId::Trim, trim * 0.9);
    emitPlanParapet(out, offsetPlan(skin[last], -0.02), baseY + storeys[last].y0 + storeys[last].h, 0.55, trim, PartId::Trim, trim * 0.9);
}

// A LINK DOORWAY (shape_grammar.h linkDoors; cells.h, ADR-0179) on a curtain-wall storey: the glass either side and
// over the door, the door framed in the mullion metal -- and, when the link spans a gap, THE SKY BRIDGE out from
// it: a floor slab, glass sides floor to ceiling, a roof slab; the floor and the sides recorded for the collider
// (RoofItem Bridge / BridgeWall) so it is walked across to the neighbour's matching door.
static void emitLinkDoorway(BuildingMesh& out, const Face& fr, const LinkDoor& ld, const BuildingParams& params,
                            const Vec3& wallColor, FacadeDetail detail) {
    const Real W = fr.width, fh = fr.height;
    if (W < 1.0 || fh < 1.0) return;
    const Vec2 bl2(fr.bl.x, fr.bl.z), h2(fr.h.x, fr.h.z);
    const Real x0 = std::max(Real(0.2), dot(ld.a - bl2, h2)), x1 = std::min(W - 0.2, dot(ld.b - bl2, h2));
    if (x1 - x0 < 1.0) return;
    const Real doorH = std::min(fh - 0.3, human::DOOR_HEIGHT);
    const CurtainStyle cs = curtainStyleOf(params);
    auto sub = [&](Real xa, Real xb, Real ya, Real hh) {
        Face r = fr;
        r.bl = fr.at(xa, ya);
        r.width = xb - xa;
        r.height = hh;
        r.ruled = false;
        return r;
    };
    if (x0 > 0.4) emitCurtainWallRect(out, sub(0, x0, 0, fh), wallColor, detail, false, cs);
    if (W - x1 > 0.4) emitCurtainWallRect(out, sub(x1, W, 0, fh), wallColor, detail, false, cs);
    if (fh - doorH > 0.3) emitCurtainWallRect(out, sub(x0, x1, doorH, fh - doorH), wallColor, detail, false, cs);
    const Vec3 up(0, 1, 0);
    const Vec3 metal = curtainMullionColour(params.mullionTone);
    emitBox(out, Scope{fr.at(x0 - 0.1, 0) - fr.n * 0.12, {fr.h, up, fr.n}, Vec3(0.1, doorH + 0.1, 0.3)}, PartId::Detail, metal);
    emitBox(out, Scope{fr.at(x1, 0) - fr.n * 0.12, {fr.h, up, fr.n}, Vec3(0.1, doorH + 0.1, 0.3)}, PartId::Detail, metal);
    emitBox(out, Scope{fr.at(x0 - 0.1, doorH) - fr.n * 0.12, {fr.h, up, fr.n}, Vec3(x1 - x0 + 0.2, 0.1, 0.3)}, PartId::Detail, metal);
    if (ld.len < 0.5 || ld.bridge.size() < 4) return;
    const Real len = ld.len, w = x1 - x0;
    emitBox(out, Scope{fr.at(x0 - 0.15, -0.3), {fr.h, up, fr.n}, Vec3(w + 0.3, 0.3, len)}, PartId::Concrete, Vec3(0.80, 0.79, 0.76));
    emitBox(out, Scope{fr.at(x0 - 0.15, fh - 0.3), {fr.h, up, fr.n}, Vec3(w + 0.3, 0.3, len)}, PartId::Roof, materialFor(PartId::Roof, wallColor).albedo);
    CurtainStyle side = cs;
    side.spandrelFrac = 0;
    side.bay = std::max(Real(1.2), std::min(cs.bay, Real(2.0)));
    Face right;
    right.bl = fr.at(x1, 0);
    right.h = fr.n;
    right.v = up;
    right.n = fr.h;
    right.width = len;
    right.height = fh - 0.3;
    Face left;
    left.bl = fr.at(x0, 0) + fr.n * len;
    left.h = fr.n * -1.0;
    left.v = up;
    left.n = fr.h * -1.0;
    left.width = len;
    left.height = fh - 0.3;
    emitCurtainWallRect(out, right, wallColor, detail, false, side);
    emitCurtainWallRect(out, left, wallColor, detail, false, side);
    RoofItem floor;
    floor.kind = RoofItem::Kind::Bridge;
    floor.footprint = ld.bridge;
    floor.y0 = ld.y0 - 0.3;
    floor.h = 0.3;
    out.roof.push_back(floor);
    const Vec2 d2 = normalize(ld.b - ld.a);
    for (int sd = 0; sd < 2; ++sd) {
        const Vec2 e0 = sd == 0 ? ld.a : ld.b;
        const Vec2 off = d2 * (sd == 0 ? -0.12 : 0.12);
        RoofItem wall;
        wall.kind = RoofItem::Kind::BridgeWall;
        wall.footprint = {e0, e0 + off, e0 + off + ld.n * len, e0 + ld.n * len};
        ensureCCW(wall.footprint);
        wall.y0 = ld.y0;
        wall.h = fh - 0.3;
        out.roof.push_back(wall);
    }
}

static Real emitSpireCrown(BuildingMesh& out, const OBB2& topObb, Real roofY,
                           const BuildingParams& p, const Vec3& wallColor) {
    const Vec3 up(0, 1, 0);
    Vec3 r3(topObb.axis[0].x, 0, topObb.axis[0].y);
    Vec3 f3(topObb.axis[1].x, 0, topObb.axis[1].y);
    const Vec3 c(topObb.center.x, 0, topObb.center.y);
    const Real hw = topObb.half[0], hd = topObb.half[1];
    Real y = roofY;
    for (Real s : {Real(0.62), Real(0.38)}) {
        const Real w2 = hw * s, d2 = hd * s;
        const Real h = std::max(Real(1.2), std::min(hw, hd) * 0.45);
        emitBox(out, Scope{Vec3(c.x, y, c.z) - r3 * w2 - f3 * d2, {r3, up, f3},
                           Vec3(w2 * 2, h, d2 * 2)},
                p.wallPart, wallColor);
        emitBox(out, Scope{Vec3(c.x, y + h, c.z) - r3 * (w2 + 0.12) -
                               f3 * (d2 + 0.12),
                           {r3, up, f3}, Vec3(w2 * 2 + 0.24, 0.14, d2 * 2 + 0.24)},
                PartId::Trim, p.trimColor);
        y += h + 0.14;
    }
    const Real mastH =
        std::min(Real(9.0), std::max(Real(3.0), std::min(hw, hd) * 1.6));
    std::vector<Vec2> prof = {{0.50, 0.0},
                              {0.34, mastH * 0.25},
                              {0.18, mastH * 0.60},
                              {0.06, mastH * 0.90},
                              {0.0, mastH}};
    emitLathe(out, PartId::Metal, Vec3(c.x, y, c.z), prof, 10,
              Vec3(0.55, 0.56, 0.60));
    return (y + mastH) - roofY;
}

// SAWTOOTH ROOF: north-light factory teeth — a slope up, a vertical
// clerestory glass drop, repeated along the top plan's long axis, with
// wall-material end caps. Returns the teeth's rise above y.
static Real emitSawtoothRoof(BuildingMesh& out, const Poly2& topPlan, Real y,
                             const BuildingParams& p, const Vec3& wallColor) {
    OBB2 obb = orientedBoundingBox(topPlan);
    const int la = obb.longAxis(), sa = 1 - la;
    Vec3 r3(obb.axis[la].x, 0, obb.axis[la].y);
    Vec3 f3(obb.axis[sa].x, 0, obb.axis[sa].y);
    Real hw = obb.half[la], hd = obb.half[sa];
    // INSCRIBE the teeth in the actual plan, not its bounding box: a rect-ish
    // plan can still fall 15% short of its OBB (notches, trapezoid ends), and
    // teeth spanning the full box hang past the walls there (device: "the roof
    // extends outwards ... not adhering to the shape of the floorplan").
    // Shrink both extents until all four corners sit inside the plan.
    {
        auto inside = [&](Real s) {
            for (int cu = -1; cu <= 1; cu += 2)
                for (int cv = -1; cv <= 1; cv += 2) {
                    Vec2 q = obb.center + obb.axis[la] * (cu * hw * s) +
                             obb.axis[sa] * (cv * hd * s);
                    if (!pointInPolygon(topPlan, q)) return false;
                }
            return true;
        };
        Real s = 1.0;
        while (s > 0.55 && !inside(s)) s -= 0.05;
        hw *= s; hd *= s;
    }
    const int teeth = std::max(2, static_cast<int>(std::lround(2 * hw / 4.2)));
    const Real tw = 2 * hw / teeth;
    const Real rise = std::min(Real(1.7), std::max(Real(0.9), tw * 0.38));
    const Vec3 C(obb.center.x, 0, obb.center.y);
    const Vec3 up(0, 1, 0);
    const Vec3 roofCol = materialFor(PartId::Roof, wallColor).albedo;
    const Vec3 glassCol = glassGrey();
    RenderMesh roof, glass, wallM;
    const Real y0 = y + 0.03;
    for (int k = 0; k < teeth; ++k) {
        const Real u0 = -hw + k * tw, u1 = u0 + tw;
        Vec3 A0 = C + r3 * u0 - f3 * hd + up * y0;         // low eave, near
        Vec3 A1 = C + r3 * u0 + f3 * hd + up * y0;         // low eave, far
        Vec3 B0 = C + r3 * u1 - f3 * hd + up * (y0 + rise);
        Vec3 B1 = C + r3 * u1 + f3 * hd + up * (y0 + rise);
        MeshBuilder::emitQuad(roof, A0, A1, B1, B0, normalize(up * tw - r3 * rise), roofCol);
        Vec3 D0 = C + r3 * u1 - f3 * hd + up * y0;
        Vec3 D1 = C + r3 * u1 + f3 * hd + up * y0;
        MeshBuilder::emitQuad(glass, D0, D1, B1, B0, r3, glassCol);     // the clerestory
        MeshBuilder::emitTri(wallM, A0, D0, B0, f3 * -1, wallColor);
        MeshBuilder::emitTri(wallM, D1, A1, B1, f3, wallColor);
    }
    appendToPart(out, PartId::Roof, roof);
    appendToPart(out, PartId::Glass, glass);
    appendToPart(out, p.wallPart, wallM);
    return rise + 0.03;
}

// THE PITCHED ROOF, FITTED TO ITS PLAN (Glenn, 2026-12-22: "Some of the rooftops are covered oddly"). It was laid on the
// plan's bounding rectangle, so on a lot that is not one it hung past the walls or stopped short of them, and its eaves
// went through the neighbour's wall on an attached building. Now every edge of the plan is an EAVE, with a slope rising
// from it, or a GABLE, whose wall runs up to the slopes; the roof at a point is the lowest slope over it, so each slope
// covers the ground nearest its own eave and hips, ridges and valleys fall out where slopes meet. A party wall is
// always a gable, flush with it: no water and no eave on the neighbour's side.
struct PitchedRoof {
    Real rise = 0;          // the ridge over the wall's top
    Vec2 mid, along;        // the ridge's middle and the way it runs
    Real halfRidge = 0;
    Real pitch = 0;         // metres down per metre out
    Poly2 walls;            // the outline it stands on, and per edge how far its eave hangs over (0: a gable, a party wall)
    std::vector<Real> eave;
};
namespace {
struct PitchPlan {
    Poly2 walls;                 // the plan (convex, CCW)
    std::vector<uint8_t> gable;  // per edge
    std::vector<Real> over;      // the overhang past the wall, per edge
    Vec2 along;                  // the ridge
    Real span = 0;               // across it, half
    bool ok = false;
};
PitchPlan pitchPlanOf(const Poly2& plan, const BuildingParams& params) {
    PitchPlan pp;
    pp.walls = convexHull(plan);   // (a notch of a few per cent is roofed over)
    ensureCCW(pp.walls);
    const std::size_t n = pp.walls.size();
    if (n < 3 || area(pp.walls) > 1.06 * area(plan)) return pp;
    const OBB2 ob = orientedBoundingBox(pp.walls);
    std::vector<uint8_t> party(n, 0);
    Real pull[2] = {0, 0};   // metres of party wall facing each axis
    for (std::size_t e = 0; e < n; ++e) {
        party[e] = params.partyWalls > 0 && partyEdge(pp.walls, params, e);
        if (!party[e]) continue;
        const Vec2 d = pp.walls[(e + 1) % n] - pp.walls[e];
        for (int k = 0; k < 2; ++k) pull[k] += std::fabs(cross(d, ob.axis[k]));
    }
    // the ridge runs the long way, or from party wall to party wall: a terrace's roofs fall to the street and the yard
    const int la = pull[0] > pull[1] + 1.0 ? 0 : pull[1] > pull[0] + 1.0 ? 1 : ob.longAxis();
    pp.along = ob.axis[la];
    pp.span = ob.half[1 - la];
    const bool gabled = params.roofStyle == BuildingParams::RoofStyle::Gable;
    int eaves = 0;
    for (std::size_t e = 0; e < n; ++e) {
        const Vec2 d = normalize(pp.walls[(e + 1) % n] - pp.walls[e]);
        const bool end = std::fabs(cross(d, pp.along)) > 0.7;   // it faces along the ridge
        const bool g = party[e] || (gabled && end);
        pp.gable.push_back(g);
        pp.over.push_back(party[e] ? 0.0 : g ? 0.40 : 0.45);
        eaves += !g;
    }
    pp.ok = eaves > 0;
    return pp;
}
}  // namespace

static bool pitchedRoofFits(const Poly2& plan, const BuildingParams& params) { return pitchPlanOf(plan, params).ok; }

// `edges`: the fascias and the undersides too (the far shape goes without: a hand deep, and never seen from below).
static PitchedRoof emitPitchedRoof(BuildingMesh& out, const Poly2& plan, Real y, const BuildingParams& params, const Vec3& wallColor, bool edges) {
    PitchedRoof res;
    const PitchPlan pp = pitchPlanOf(plan, params);
    if (!pp.ok) return res;
    const std::size_t n = pp.walls.size();
    const Poly2 edge = offsetPolygonEdges(pp.walls, pp.over);   // the roof's outline, eaves and rakes and all
    if (edge.size() != n) return res;
    std::vector<Vec2> in(n);     // into the plan from each edge
    std::vector<Real> at(n);
    for (std::size_t e = 0; e < n; ++e) {
        const Vec2 d = normalize(pp.walls[(e + 1) % n] - pp.walls[e]);
        in[e] = Vec2(-d.y, d.x);
        at[e] = dot(edge[e], in[e]);
    }
    // EACH SLOPE'S GROUND: the outline where its eave is the nearest
    std::vector<Poly2> cell(n);
    Real deepest = 0;
    for (std::size_t e = 0; e < n; ++e) {
        if (pp.gable[e]) continue;
        Poly2 c = edge;
        for (std::size_t o = 0; o < n && c.size() >= 3; ++o)
            if (o != e && !pp.gable[o]) c = clipHalfPlane(c, in[e] - in[o], at[e] - at[o]);
        if (c.size() < 3) continue;
        cell[e] = c;
        for (const Vec2& q : c) deepest = std::max(deepest, dot(q, in[e]) - at[e]);
    }
    if (deepest < 1e-6) return res;
    // the pitch asked for, gentler where a slope runs the whole depth (one eave, a party wall opposite)
    const Real most = std::max(Real(0.8), params.roofPitch * (pp.span + 0.45));
    const Real pitch = std::min(std::max(params.roofPitch, Real(0.8) / deepest), most / deepest * (deepest > pp.span * 1.4 ? 1.0 : 1.2));
    const Real thick = 0.18;
    const Real yEave = y + thick + 0.05 - 0.45 * pitch;   // the slab's underside meets the wall's top
    auto over = [&](std::size_t e, const Vec2& q) { return Vec3(q.x, yEave + pitch * (dot(q, in[e]) - at[e]), q.y); };
    // Shingles on the slopes only, tinted per building (picked from the wall's colour, so a street's roofs keep to its
    // palette); courses parallel to the eave whatever the yaw. Every edge and underside is trim.
    static const Vec3 kShingleTint[] = {
        {0.78, 0.78, 0.84},   // slate grey
        {0.94, 0.78, 0.62},   // warm cedar
        {0.72, 0.80, 0.74},   // mossy grey-green
        {0.90, 0.62, 0.52},   // faded terracotta
    };
    const KitLook* look = kitLookFor(params);
    const Vec3 roofCol = look != nullptr && !look->roofs.empty() ? kitColour(look->roofs, params.seed, 3) : kShingleTint[(static_cast<int>(wallColor.x * 255) * 3 + static_cast<int>(wallColor.y * 255) * 5 +
                                       static_cast<int>(wallColor.z * 255) * 7) & 3];
    const Real tile = surfaceWorldTileSize(RenderMaterial::Surface::RoofShingle);
    const Vec3 tc = materialFor(PartId::Trim, wallColor).albedo, drop(0, -thick, 0);
    const Real slant = std::sqrt(1.0 + pitch * pitch);
    RenderMesh roof, trim, gable;
    std::vector<Vec2> ridge;
    Real top = 0;
    for (std::size_t e = 0; e < n; ++e) {
        const Poly2& c = cell[e];
        if (c.size() < 3) continue;
        const Vec3 nUp = normalize(Vec3(-in[e].x * pitch, 1, -in[e].y * pitch));
        const Vec2 dir(in[e].y, -in[e].x);
        auto u = [&](const Vec2& q) { return static_cast<float>(dot(q - edge[e], dir) / tile); };
        auto v = [&](const Vec2& q) { return static_cast<float>((dot(q, in[e]) - at[e]) * slant / tile); };
        for (std::size_t k = 1; k + 1 < c.size(); ++k) {
            MeshBuilder::emitTriUV(roof, over(e, c[0]), over(e, c[k]), over(e, c[k + 1]), nUp, roofCol, u(c[0]), v(c[0]), u(c[k]), v(c[k]),
                                   u(c[k + 1]), v(c[k + 1]));
            if (edges) MeshBuilder::emitTri(trim, over(e, c[0]) + drop, over(e, c[k]) + drop, over(e, c[k + 1]) + drop, nUp * -1.0, tc);
        }
        for (std::size_t k = 0; k < c.size(); ++k) {
            const Vec2 a = c[k], b = c[(k + 1) % c.size()];
            const Real h = over(e, a).y;
            if (h > top + 1e-3 || top == 0) { top = h; ridge.clear(); }
            if (h > top - 1e-3) ridge.push_back(a);
            // THE FASCIA: where this slope ends at the roof's outline -- an eave, a rake, a party wall
            for (std::size_t o = 0; o < n && edges; ++o)
                if (std::fabs(dot(a, in[o]) - at[o]) < 1e-5 && std::fabs(dot(b, in[o]) - at[o]) < 1e-5 && (b - a).length() > 1e-4)
                    MeshBuilder::emitQuad(trim, over(e, a) + drop, over(e, b) + drop, over(e, b), over(e, a), Vec3(-in[o].x, 0, -in[o].y), tc);
        }
        // THE GABLE WALLS under this slope, on the wall's own line
        for (std::size_t g = 0; g < n; ++g) {
            if (!pp.gable[g]) continue;
            const Vec2 a = pp.walls[g], b = pp.walls[(g + 1) % n];
            Real t0 = 0, t1 = 1;
            for (std::size_t o = 0; o < n; ++o) {
                if (o == e || pp.gable[o]) continue;
                const Vec2 nn = in[e] - in[o];
                const Real k0 = dot(a, nn) - (at[e] - at[o]), k1 = dot(b, nn) - (at[e] - at[o]);
                if (k0 > 0 && k1 > 0) { t1 = t0 - 1; break; }
                if (k0 > 0) t0 = std::max(t0, k0 / (k0 - k1));
                else if (k1 > 0) t1 = std::min(t1, k0 / (k0 - k1));
            }
            if (t1 - t0 < 1e-5) continue;
            const Vec2 p = a + (b - a) * t0, q = a + (b - a) * t1;
            const Vec3 P1 = over(e, p) + drop * 0.5, Q1 = over(e, q) + drop * 0.5, nOut(-in[g].x, 0, -in[g].y);
            const Vec3 P0(p.x, y, p.y), Q0(q.x, y, q.y);
            MeshBuilder::emitTri(gable, P0, Q0, Q1, nOut, wallColor);
            MeshBuilder::emitTri(gable, P0, Q1, P1, nOut, wallColor);
        }
    }
    appendToPart(out, PartId::Trim, trim);
    appendToPart(out, PartId::Shingle, roof);
    appendToPart(out, params.wallPart, gable);
    res.rise = top - y;
    res.along = pp.along;
    res.pitch = pitch;
    res.walls = pp.walls;
    for (std::size_t e = 0; e < n; ++e) res.eave.push_back(pp.gable[e] ? Real(0) : pp.over[e]);
    Real lo = 1e30, hi = -1e30;
    Vec2 a = ridge.front(), b = a;
    for (const Vec2& q : ridge) {
        const Real t = dot(q, pp.along);
        if (t < lo) { lo = t; a = q; }
        if (t > hi) { hi = t; b = q; }
    }
    res.mid = (a + b) * 0.5;
    res.halfRidge = (hi - lo) * 0.5;
    return res;
}

// STEEPLE: a square bell tower rising through the pitched roof at the
// entrance end of the ridge — belfry openings on all four faces, a cornice
// cap, a pyramidal spire and a finial. Returns the tower top (world y).
static Real emitSteeple(BuildingMesh& out, const Vec3& cXZ, const Vec3& r3,
                        const Vec3& f3, Real baseYv, Real ridgeY,
                        const BuildingParams& p, const Vec3& wallColor) {
    const Vec3 up(0, 1, 0);
    const Real tw = 1.5;                       // tower half-width
    const Real bodyTop = ridgeY + 2.6;
    emitBox(out, Scope{Vec3(cXZ.x, baseYv, cXZ.z) - r3 * tw - f3 * tw,
                       {r3, up, f3}, Vec3(tw * 2, bodyTop - baseYv, tw * 2)},
            p.wallPart, wallColor);
    // Belfry openings: a dark louvred panel proud of each face near the top.
    const Vec3 dark(0.14, 0.15, 0.16);
    const Real oy = bodyTop - 2.0;
    emitBox(out, Scope{Vec3(cXZ.x, oy, cXZ.z) + r3 * (tw - 0.02) - f3 * 0.45,
                       {f3, up, r3}, Vec3(0.9, 1.3, 0.04)}, PartId::Detail, dark);
    emitBox(out, Scope{Vec3(cXZ.x, oy, cXZ.z) - r3 * (tw + 0.02) - f3 * 0.45,
                       {f3, up, r3}, Vec3(0.9, 1.3, 0.04)}, PartId::Detail, dark);
    emitBox(out, Scope{Vec3(cXZ.x, oy, cXZ.z) + f3 * (tw - 0.02) - r3 * 0.45,
                       {r3, up, f3}, Vec3(0.9, 1.3, 0.04)}, PartId::Detail, dark);
    emitBox(out, Scope{Vec3(cXZ.x, oy, cXZ.z) - f3 * (tw + 0.06) - r3 * 0.45,
                       {r3, up, f3}, Vec3(0.9, 1.3, 0.04)}, PartId::Detail, dark);
    // Cornice cap, then the pyramidal spire + finial.
    emitBox(out, Scope{Vec3(cXZ.x, bodyTop, cXZ.z) - r3 * (tw + 0.15) -
                           f3 * (tw + 0.15),
                       {r3, up, f3}, Vec3(tw * 2 + 0.3, 0.18, tw * 2 + 0.3)},
            PartId::Trim, p.trimColor);
    const Real spireH = 3.2, sy = bodyTop + 0.18;
    const Vec3 apex(cXZ.x, sy + spireH, cXZ.z);
    Vec3 c0 = Vec3(cXZ.x, sy, cXZ.z) - r3 * tw - f3 * tw;
    Vec3 c1 = Vec3(cXZ.x, sy, cXZ.z) + r3 * tw - f3 * tw;
    Vec3 c2 = Vec3(cXZ.x, sy, cXZ.z) + r3 * tw + f3 * tw;
    Vec3 c3 = Vec3(cXZ.x, sy, cXZ.z) - r3 * tw + f3 * tw;
    RenderMesh spire;
    const Vec3 roofCol = materialFor(PartId::Roof, wallColor).albedo;
    MeshBuilder::emitTri(spire, c0, c1, apex, f3 * -1, roofCol);
    MeshBuilder::emitTri(spire, c1, c2, apex, r3, roofCol);
    MeshBuilder::emitTri(spire, c2, c3, apex, f3, roofCol);
    MeshBuilder::emitTri(spire, c3, c0, apex, r3 * -1, roofCol);
    appendToPart(out, PartId::Roof, spire);
    std::vector<Vec2> finial = {{0.06, 0.0}, {0.04, 0.5}, {0.0, 0.85}};
    emitLathe(out, PartId::Trim, apex, finial, 8, p.trimColor);
    return apex.y + 0.85;
}

// The VEHICLE BAY front (fire stations, loading docks, parking entries): the
// entrance edge's ground floor as a row of wide segmented roller doors. Each
// bay is a real recessed opening — jamb + head reveals connect the wall plane
// back to the door plane — and the door panel carries horizontal SLATS so it
// reads as a roller door, with a lintel band across the whole front.
// The bays' layout along a face W wide: how many, their width, the end margin, the pier between two. Shared by the
// facade (emitBayFront) and whoever parks behind the doors (vehicleBayDoors: a fire station's engines).
struct BayRow { int n = 0; Real margin = 1.0, bayW = 0, gap = 0.8; };
static BayRow bayRowFor(Real W, int groundBays, const BuildingParams& p) {
    BayRow r;
    if (bayTakesRollerDoor(p)) r.margin = 0.6;   // (a house's garage: one car's bay between narrow piers)
    r.n = std::max(1, groundBays);
    r.bayW = (W - 2 * r.margin - (r.n - 1) * r.gap) / r.n;
    while (r.n > 1 && r.bayW < 3.2) {   // cramped front: fewer, proper-width bays
        --r.n;
        r.bayW = (W - 2 * r.margin - (r.n - 1) * r.gap) / r.n;
    }
    r.bayW = std::min(r.bayW, Real(4.8));
    if (r.bayW < 2.6) { r.n = 0; return r; }   // no room for even one bay
    r.margin = (W - (r.n * r.bayW + (r.n - 1) * r.gap)) * 0.5;
    return r;
}

void emitBayFront(BuildingMesh& out, const Face& fr,
                  const BuildingParams& p, const Vec3& wallColor, bool inside) {
    RenderMesh wall, detail, trim, inner;
    const Real W = fr.width, H = fr.height;
    const BayRow row = bayRowFor(W, p.groundBays, p);
    const int n = row.n;
    const Real gap = row.gap, bayW = row.bayW, margin = row.margin;
    if (n == 0) {   // no room for even one bay: plain wall face
        MeshBuilder::emitQuad(wall, fr.at(0, 0), fr.at(W, 0), fr.at(W, H), fr.at(0, H),
                 fr.n, wallColor);
        appendToPart(out, p.wallPart, wall);
        if (inside) {
            const Vec3 back = fr.n * -interiorInset(p);
            MeshBuilder::emitQuad(inner, fr.at(0.3, 0) + back, fr.at(W - 0.3, 0) + back, fr.at(W - 0.3, H) + back, fr.at(0.3, H) + back,
                                  fr.n * -1.0, interiorPaintFor(p));
            appendToPart(out, PartId::Interior, inner);
        }
        return;
    }
    const Real bayH = std::min(H - 0.8, Real(3.8));
    auto wallQuad = [&](Real a0, Real a1, Real b0, Real b1) {
        if (a1 - a0 < 1e-4 || b1 - b0 < 1e-4) return;
        MeshBuilder::emitQuad(wall, fr.at(a0, b0), fr.at(a1, b0), fr.at(a1, b1),
                 fr.at(a0, b1), fr.n, wallColor);
        // ...and the wall's INSIDE: a hall behind bay doors looked out through its own front (the one-sided skin)
        if (!inside) return;
        const Vec3 back = fr.n * -interiorInset(p);
        const Real i0 = std::max(a0, Real(0.3)), i1 = std::min(a1, W - 0.3);
        if (i1 - i0 > 1e-4)
            MeshBuilder::emitQuad(inner, fr.at(i0, b0) + back, fr.at(i1, b0) + back, fr.at(i1, b1) + back, fr.at(i0, b1) + back,
                                  fr.n * -1.0, interiorPaintFor(p));
    };
    wallQuad(0, margin, 0, H);                 // end piers
    wallQuad(W - margin, W, 0, H);
    wallQuad(margin, W - margin, bayH, H);     // over the doors
    const Vec3 in = fr.n * -0.35;              // door plane, well recessed
    const Vec3 panel(0.36, 0.37, 0.39), slat(0.28, 0.29, 0.31);
    for (int b = 0; b < n; ++b) {
        const Real x0 = margin + b * (bayW + gap), x1 = x0 + bayW;
        if (b + 1 < n) wallQuad(x1, x1 + gap, 0, bayH);   // pier between bays
        Vec3 tL = fr.at(x0, bayH), tR = fr.at(x1, bayH);
        Vec3 bL = fr.at(x0, 0), bR = fr.at(x1, 0);
        MeshBuilder::emitQuad(wall, bL, bL + in, tL + in, tL, fr.h, wallColor);        // jamb
        MeshBuilder::emitQuad(wall, bR + in, bR, tR, tR + in, fr.h * -1, wallColor);   // jamb
        MeshBuilder::emitQuad(wall, tL, tL + in, tR + in, tR, fr.v * -1, wallColor);   // head
        if (inside) {   // the reveal on from the door's plane to the inner face
            const Vec3 back = fr.n * -interiorInset(p), paint = interiorPaintFor(p);
            MeshBuilder::emitQuad(inner, bL + in, bL + back, tL + back, tL + in, fr.h, paint);
            MeshBuilder::emitQuad(inner, bR + back, bR + in, tR + in, tR + back, fr.h * -1, paint);
            MeshBuilder::emitQuad(inner, tL + in, tL + back, tR + back, tR + in, fr.v * -1, paint);
        }
        if (bayTakesRollerDoor(p)) {
            // A GARAGE'S BAY: the opening alone, its jambs and head -- the garage_door prefab stands in it (a lot
            // piece: drawn near and far, solid, raised and lowered by its use)
            out.attaches.push_back({fr.at((x0 + x1) * 0.5, 0), fr.n, "baydoor", x1 - x0, bayH});
            continue;
        }
        if (baysStandOpen(p)) {
            // A FIRE STATION's bays stand OPEN (a factory's and a warehouse's loading bays too) (Glenn, 2026-10-13: "a fire truck should be an actual truck" -- the
            // engines are seen from the street, and driven out): the roller door rolled up on its drum under the
            // head, the bay a way in (an open door: the collider's gap, no leaf).
            const Real dh = 0.42;
            const Vec3 d0 = fr.at(x0 + 0.05, bayH - dh) + in, d1 = fr.at(x1 - 0.05, bayH - dh) + in;
            MeshBuilder::emitQuad(detail, d0, d1, d1 + fr.v * dh, d0 + fr.v * dh, fr.n, panel);           // the drum's face
            MeshBuilder::emitQuad(detail, d0 + fr.n * -0.45, d1 + fr.n * -0.45, d1, d0, fr.v * -1, slat);   // its underside
            const Vec3 foot = fr.at((x0 + x1) * 0.5, 0);
            out.attaches.push_back({foot, fr.n, "baydoor", x1 - x0, bayH - dh});
            continue;
        }
        MeshBuilder::emitQuad(detail, bL + in, bR + in, tR + in, tL + in, fr.n, panel);
        if (inside) MeshBuilder::emitQuad(detail, bL + in, bR + in, tR + in, tL + in, fr.n * -1.0, panel);
        const Vec3 proud = fr.n * 0.03;
        for (Real sy = 0.5; sy < bayH - 0.3; sy += 0.55) {
            Vec3 sL = fr.at(x0 + 0.12, sy) + in + proud;
            Vec3 sR = fr.at(x1 - 0.12, sy) + in + proud;
            MeshBuilder::emitQuad(detail, sL, sR, sR + fr.v * 0.16, sL + fr.v * 0.16,
                     fr.n, slat);
        }
    }
    // Lintel band across the whole front above the doors.
    const Vec3 ov = fr.n * 0.10;
    const Real ly0 = bayH + 0.05, ly1 = std::min(H - 0.1, bayH + 0.5);
    if (ly1 > ly0)
        MeshBuilder::emitQuad(trim, fr.at(margin * 0.4, ly0) + ov,
                 fr.at(W - margin * 0.4, ly0) + ov,
                 fr.at(W - margin * 0.4, ly1) + ov,
                 fr.at(margin * 0.4, ly1) + ov, fr.n, p.trimColor);
    appendToPart(out, p.wallPart, wall);
    appendToPart(out, PartId::Detail, detail);
    appendToPart(out, PartId::Trim, trim);
    appendToPart(out, PartId::Interior, inner);
}

// Wood-grain frame (ADR-0080; device: "proper wood grain uv direction"):
// planks run along the plan's LONGEST edge — u follows the boards, v crosses
// them, in world metres over the WoodSiding tile so seams read at real size.
// Deterministic; shared by the lobby overlay and every storey slab so the
// grain is continuous up the building.
static void plankFrame(const Poly2& plan, Vec2& d, Vec2& perp) {
    d = Vec2(1, 0);
    Real bestLen = -1;
    for (std::size_t i = 0; i < plan.size(); ++i) {
        const Vec2 e = plan[(i + 1) % plan.size()] - plan[i];
        const Real len = e.length();
        if (len > bestLen) { bestLen = len; d = e * (1.0 / len); }
    }
    perp = Vec2(-d.y, d.x);
}

}  // namespace

// Which floor finish a building has (floorFinishFor's cases): its kit's (facade_kit.h), or one its seed picks.
static uint32_t floorFinishIndex(const BuildingParams& params) {
    if (const FacadeKit* kit = facadeKit(params.facadeKit); kit != nullptr && kit->floorFinish >= 0)
        return static_cast<uint32_t>(kit->floorFinish);
    // Bits 6-8 ONLY (& 7 before % 5): without the mask, %5 consumes every
    // upper bit and the stair/paint picks LEAK into the floor pick (the
    // stair-axis census caught the correlation). 8 values % 5 biases the
    // woods 2:1 over marble/carpet -- accents, not defaults, by design.
    return ((params.seed >> 6) & 7u) % 5u;
}

RenderMaterial floorFinishFor(const BuildingParams& params) {
    // Five finishes, seed-picked per building (device ask for variety,
    // then for MORE materials): two woods, stone tile, marble, carpet.
    RenderMaterial m = materialFor(PartId::InteriorFloor, params.wallColor);
    if (params.bigBox == 6) return materialFor(PartId::InteriorFloorMarble, params.wallColor);   // a mall's polished floors
    if (params.civicRooms == kGarageCivicRooms) return materialFor(PartId::InteriorFloorTile, params.wallColor);   // a garage's concrete
    switch (floorFinishIndex(params)) {
        case 0:   // dark walnut (the base recipe)
            break;
        case 1:   // light oak
            m.albedo = {0.66, 0.52, 0.36};
            m.roughness = 0.5f;
            m.emission = m.albedo * 0.06;
            break;
        case 2:   // stone tile (single source: the part material)
            m = materialFor(PartId::InteriorFloorTile, params.wallColor);
            break;
        case 3:   // marble
            m = materialFor(PartId::InteriorFloorMarble, params.wallColor);
            break;
        default:  // carpet
            m = materialFor(PartId::InteriorFloorCarpet, params.wallColor);
            break;
    }
    return m;
}

PartId floorFinishPartFor(const BuildingParams& params) {
    if (params.bigBox == 6) return PartId::InteriorFloorMarble;   // (as floorFinishFor)
    if (params.civicRooms == kGarageCivicRooms) return PartId::InteriorFloorTile;
    switch (floorFinishIndex(params)) {
        case 2:  return PartId::InteriorFloorTile;
        case 3:  return PartId::InteriorFloorMarble;
        case 4:  return PartId::InteriorFloorCarpet;
        default: return PartId::InteriorFloor;
    }
}

Vec3 interiorPaintFor(const BuildingParams& params) {
    if (const FacadeKit* kit = facadeKit(params.facadeKit); kit != nullptr && kit->painted) return kit->paint;
    // THE STYLE'S OWN FIELD COLOUR, when the facade implies one (room_plan.h
    // interiorFinishFor: concrete is brutalist, stucco with round heads is
    // spanish, and so on). Only a painted facade, which implies nothing,
    // falls through to the free palette below — so a building's rooms are
    // the colour its outside says they are (Glenn, 2026-09-15).
    if (const WallFinish f = interiorFinishFor(params); f.kind != WallFinishKind::Accent)
        return f.base;
    // Interior paints, round 7: the first cut had FOUR white-family
    // washes and gentle tints -- the device read "most buildings ...
    // still white". Now exactly ONE white and seven colours saturated
    // enough to read under the warm room light. Channels stay >= 0.45
    // (census-pinned): the ceiling keeps the drywall bounce, and the
    // walls' own emission rides the part material, so a mid-tone wall
    // cannot cave-darken a room.
    static const Vec3 kPaints[8] = {
        {0.87, 0.85, 0.80},   // warm white (the drywall; the ONE white)
        {0.62, 0.76, 0.58},   // sage
        {0.55, 0.68, 0.84},   // cornflower blue
        {0.88, 0.64, 0.58},   // blush terracotta
        {0.82, 0.70, 0.48},   // ochre tan
        {0.90, 0.83, 0.48},   // butter yellow
        {0.66, 0.72, 0.74},   // slate grey-blue
        {0.78, 0.62, 0.74},   // mauve
    };
    return kPaints[(params.seed >> 11) & 7u];
}

RenderMaterial stairFinishFor(const BuildingParams& params) {
    switch ((params.seed >> 9) & 3u) {   // bits 9-10 only, disjoint from the floor/paint picks
        case 0:   // matched set: the stair follows the floor
            return floorFinishFor(params);
        case 1: { // light oak stair
            RenderMaterial m =
                materialFor(PartId::InteriorFloor, params.wallColor);
            m.albedo = {0.66, 0.52, 0.36};
            m.roughness = 0.5f;
            m.emission = m.albedo * 0.06;
            return m;
        }
        case 2:   // dark walnut stair
            return materialFor(PartId::InteriorFloor, params.wallColor);
        default:  // stone stair
            return materialFor(PartId::InteriorFloorTile, params.wallColor);
    }
}

PartId stairFinishPartFor(const BuildingParams& params) {
    switch ((params.seed >> 9) & 3u) {   // bits 9-10 only, disjoint from the floor/paint picks
        case 0:  return floorFinishPartFor(params);
        case 3:  return PartId::InteriorFloorTile;
        default: return PartId::InteriorFloor;
    }
}

std::size_t entranceEdgeFor(const Poly2& plan, const BuildingParams& params) {
    // The longest edge whose outward normal points most toward faceDir.
    std::size_t entranceEdge = 0;
    Real bestScore = -1e30;
    for (std::size_t i = 0; i < plan.size(); ++i) {
        Vec2 a = plan[i], b = plan[(i + 1) % plan.size()];
        Vec2 d = b - a;
        Real len = d.length();
        if (len < human::DOOR_WIDTH + 1.2) continue;
        Vec2 nrm(d.y / len, -d.x / len);
        Real score = nrm.x * params.faceDir.x + nrm.y * params.faceDir.z + len * 0.01;
        if (score > bestScore) { bestScore = score; entranceEdge = i; }
    }
    return entranceEdge;
}

namespace {
// A tier inset that EXPLODES must not become the next tier (see the exterior
// loop's history: "one of the triangle skyscrapers went haywire when building
// the top"): valid only if it truly shrank, every vertex stayed inside the
// tier below, and no edge flipped direction.
// No part of the plate thinner than a floor: opened by half of kTierArmMin (shrunk, then grown back) it keeps nearly all
// its area. Its box's short side cannot tell: an L inset storey after storey keeps a wide box while its arms thin to
// 2 m, floors no stair reaches (ADR-0265: a glass tower's storeys 25-33).
constexpr Real kTierArmMin = 6.0;
bool tierArmsOk(const Poly2& p) {
    namespace G = roads::lanes;
    const Real a = std::fabs(area(p));
    if (a < 1e-6) return false;
    const G::PolySet opened = G::offsetSet(G::offsetSet(G::fromRing(p), -kTierArmMin * 0.5), kTierArmMin * 0.5);
    return G::setArea(opened) >= 0.9 * a;
}

bool tierInsetOk(const Poly2& outer, const Poly2& inner) {
    if (inner.size() != outer.size()) return false;
    const Real ai = area(inner);
    if (ai < 60.0 || ai >= area(outer)) return false;
    if (!tierArmsOk(inner)) return false;
    for (std::size_t k = 0; k < inner.size(); ++k) {
        if (!pointInPolygon(outer, inner[k])) return false;
        Vec2 d0 = outer[(k + 1) % outer.size()] - outer[k];
        Vec2 d1 = inner[(k + 1) % inner.size()] - inner[k];
        if (dot(d0, d1) <= 0) return false;   // edge flipped
    }
    return true;
}

}  // namespace

// ---- the NYC-variety envelopes' plan vocabulary (skyscrapers NYC variety M1) ----------------------------
// The narrowest a tier may get (kCoreTierMin, shape_grammar.h): the core (a hoistway bank, two stairs and a
// corridor round them, ~12.3 x 10.5 m) is placed in the TOP tier and must fit every tier, or the building loses
// its door.
Real tierShortSide(const Poly2& p) { const OBB2 b = orientedBoundingBox(p); return 2 * std::min(b.half[0], b.half[1]); }
// `inner` stands on `outer`: every vertex inside it (nudged 2% to its centroid, so a shared edge counts),
// smaller, and big enough to be a floor at all.
bool tierNestedIn(const Poly2& outer, const Poly2& inner) {
    if (inner.size() < 3) return false;
    const Real ai = area(inner);
    if (ai < 60.0 || ai >= area(outer) * 0.999) return false;
    const Vec2 c = centroid(inner);
    for (const Vec2& q : inner) if (!pointInPolygon(outer, q + (c - q) * 0.02)) return false;
    return true;
}
// A box on `ob`'s axes: half extents hw (axis 0) x hd (axis 1), its centre moved `shift` along the axes, its
// corners chamfered by `cut` (an octagon; < 0.3 m none).
Poly2 tierBox(const OBB2& ob, Real hw, Real hd, Real cut, Vec2 shift) {
    const Vec2 c = ob.center + ob.axis[0] * shift.x + ob.axis[1] * shift.y, a0 = ob.axis[0], a1 = ob.axis[1];
    Poly2 p;
    if (cut < 0.3) {
        p = {c - a0 * hw - a1 * hd, c + a0 * hw - a1 * hd, c + a0 * hw + a1 * hd, c - a0 * hw + a1 * hd};
    } else {
        cut = std::min(cut, std::min(hw, hd) * 0.9);
        p = {c - a0 * (hw - cut) - a1 * hd, c + a0 * (hw - cut) - a1 * hd, c + a0 * hw - a1 * (hd - cut), c + a0 * hw + a1 * (hd - cut),
             c + a0 * (hw - cut) + a1 * hd, c - a0 * (hw - cut) + a1 * hd, c - a0 * hw + a1 * (hd - cut), c - a0 * hw - a1 * (hd - cut)};
    }
    ensureCCW(p);
    return p;
}
// The biggest box on the plan's own axes that stands inside it (the plan's OBB, shrunk until it fits).
bool tierBoxInside(const Poly2& plan, const OBB2& ob, Real& hw, Real& hd) {
    hw = ob.half[0]; hd = ob.half[1];
    for (int k = 0; k < 14; ++k) {
        const Poly2 b = tierBox(ob, hw, hd);
        bool in = true;
        for (const Vec2& q : b) if (!pointInPolygon(plan, q + (ob.center - q) * 0.02)) { in = false; break; }
        if (in) return true;
        hw *= 0.93; hd *= 0.93;
    }
    return false;
}

// THE PAGODA (a stack preset, ADR-0270): a square inscribed in the lot's rectangle at 0.78 of its short half, its
// tiers stepping in from the second floor (envelopeTiers), a flared tile eave round every tier's top and a gold
// finial on the last (growPlanBuilding). Empty when the lot cannot hold `floors` tiers.
bool pagodaFits(Real shortSide, int floors) {
    // the square is 0.78 of the rectangle's short side; room for every tier to step in (at least 2% a side) and the
    // top one to keep the stair (envelopeTiers)
    return shortSide * Real(0.78) * std::pow(Real(0.98), std::max(0, floors - 1)) >= kCoreTierMin + Real(0.02);
}

Poly2 pagodaPlan(const Poly2& lot, int floors) {
    const OBB2 ob = orientedBoundingBox(lot);
    Real hw = 0, hd = 0;
    if (!tierBoxInside(lot, ob, hw, hd)) return {};
    if (!pagodaFits(2 * std::min(hw, hd), floors)) return {};
    const Real s = std::min(hw, hd) * 0.78;
    return tierBox(ob, s, s);
}

// A pagoda tier's eave: the flared roof over a square tier's outline, sized as the old box pagoda sized it.
static Real emitPagodaEave(BuildingMesh& out, const Poly2& tier, Real y, const Vec3& tile) {
    const OBB2 ob = orientedBoundingBox(tier);
    const Real w = std::min(ob.half[0], ob.half[1]);
    emitFlaredRoof(out, Vec3(ob.center.x, 0, ob.center.y), y, w, w * 0.55, w * 0.62, w * 0.16, tile);
    return w * 0.62;
}
static Vec3 pagodaTile(uint32_t seed) {
    ProcRng rng(seed ^ 0x9a60da5u);
    return rng.next() < 0.4 ? Vec3(0.16, 0.28, 0.46)    // imperial blue
                            : Vec3(0.13, 0.40, 0.25);   // jade green
}

// THE STACK IS THE SOURCE (issue #105 step 4a, mass_stack.h): the tiers and the storey stack are the stack's
// entries and slices; with identity transforms they are what the two functions below produced until today.
static bool samePlan(const Poly2& a, const Poly2& b);

// THE WAVE (implicit.h) is in the FLOOR PLATES, not the storeys (Glenn, 2026-10-15: "the interior of those offices
// should just be a straight edge versus the exterior which can be wavy"): the storeys are the plan as drawn, the
// glass straight on it, and each plate's edge is the field's contour at its floor line, running past the glass --
// Aqua Tower. wavePlates gives the plate per storey (empty below the base storeys).
std::vector<MassTier> massStack(const Poly2& plan, const BuildingParams& params) {
    // THE SKIN (envelope.h, ADR-0178): a form worn as a skin leaves the floors straight -- the plan's prism, the
    // inner plan nested above the base; the form is drawn round them (emitSkin, the plates) and never sliced here.
    {
        Stack floors;
        if (skinFloorsStack(plan, params, floors)) return floors.tiers();
    }
    if (params.envelope == BuildingParams::Envelope::Mesh) {
        // the artist's form: one tier per storey whose outline differs from the last (the core's fit asks each)
        std::vector<MassTier> out;
        const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
        for (std::size_t k = 0; k < storeys.size(); ++k)
            if (k == 0 || !samePlan(storeys[k].plan, out.back().plan)) out.push_back({storeys[k].plan, k == 0 ? 0 : static_cast<int>(k) - 1});
        return out;
    }
    return stackOf(plan, params).tiers();
}

std::vector<StoreyPlan> storeyPlans(const Poly2& plan, const BuildingParams& params) {
    {
        Stack floors;
        if (skinFloorsStack(plan, params, floors)) return sliceStoreys(floors, params);
    }
    if (params.envelope == BuildingParams::Envelope::Mesh) return sliceStoreys(meshOf(plan, params), params);
    return sliceStoreys(stackOf(plan, params), params);
}

std::vector<Poly2> wavePlates(const Poly2& plan, const BuildingParams& params) {
    std::vector<Poly2> out;
    if (params.envelope != BuildingParams::Envelope::Wave) return out;
    const ImplicitMass im = implicitOf(plan, params);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    out.resize(storeys.size());
    for (std::size_t k = 0; k < storeys.size(); ++k) {
        if (static_cast<int>(k) <= im.baseStoreys || !im.field) continue;
        out[k] = sliceSdf(im.field, storeys[k].y0, im.box, im.cell, im.tol);
    }
    return out;
}

std::vector<MassTier> envelopeTiers(const Poly2& planIn, const BuildingParams& params) {
    std::vector<MassTier> out;
    Poly2 plan = planIn;
    if (plan.size() < 3) return out;
    ensureCCW(plan);
    out.push_back({plan, 0});
    Poly2 cur = plan;
    if (params.envelope == BuildingParams::Envelope::StreetWallSetback &&
        params.floors > params.baseFloors + 1 && params.baseFloors > 0) {
        // The street wall, then the first (big) setback on every side.
        int f = params.baseFloors;
        {
            Poly2 next = offsetPlan(cur, params.setback1);
            if (tierInsetOk(cur, next)) { out.push_back({next, f}); cur = next; }
        }
        // Later steps, every stepFloors, until the shaft takes over.
        if (params.stepFloors > 0 && params.stepDepth > 0)
            for (int g = f + params.stepFloors; g < params.floors; g += params.stepFloors) {
                if (params.towerFloor > 0 && params.towerFrac > 0 && g >= params.towerFloor) break;
                Poly2 next = offsetPlan(cur, params.stepDepth);
                if (!tierInsetOk(cur, next)) break;
                out.push_back({next, g});
                cur = next;
            }
        // The SHAFT: a rectangle on the current tier's box axes covering towerFrac
        // of the base plan, centred, shrunk until it sits inside the tier below.
        if (params.towerFrac > 0 && params.towerFloor > 0 && params.towerFloor < params.floors) {
            const Real want = area(plan) * params.towerFrac;
            if (want < area(cur) * 0.95) {
                const OBB2 ob = orientedBoundingBox(cur);
                const Real box = std::max(Real(1), 4 * ob.half[0] * ob.half[1]);
                Real hw = ob.half[0] * std::sqrt(want / box), hd = ob.half[1] * std::sqrt(want / box);
                const int floor0 = std::max(params.towerFloor, out.back().floor0 + 1);
                for (int attempt = 0; attempt < 5 && std::min(hw, hd) >= 4.0; ++attempt) {
                    Poly2 shaft{ob.center - ob.axis[0] * hw - ob.axis[1] * hd,
                                ob.center + ob.axis[0] * hw - ob.axis[1] * hd,
                                ob.center + ob.axis[0] * hw + ob.axis[1] * hd,
                                ob.center - ob.axis[0] * hw + ob.axis[1] * hd};
                    ensureCCW(shaft);
                    bool inside = true;
                    for (const Vec2& q : shaft)
                        if (!pointInPolygon(cur, q + (ob.center - q) * 0.02)) { inside = false; break; }
                    if (inside && floor0 < params.floors) { out.push_back({shaft, floor0}); cur = shaft; break; }
                    hw *= 0.9;
                    hd *= 0.9;
                }
            }
        }
        // Above the shaft, the uniform steps (setbackFloors/setbackEvery)
        // keep a tall tower tiered — the podium tower's shaft kept them —
        // but only while the tier stays wide enough for a core: the core
        // (one hoistway, two stairs, a corridor round it) needs ~12.3 x
        // 10.5 m and must fit EVERY tier, so a tower stepped down to a
        // 10 m cap would have no core and no door at all (the lab metro's
        // podium towers lost theirs the first time). 14 m keeps a margin.
        if (out.size() > 1 && params.setbackFloors > 0 && params.setbackEvery > 0) {
            constexpr Real kMinCoreTier = 14.0;
            for (int i = out.back().floor0 + params.setbackFloors; i < params.floors; i += params.setbackFloors) {
                Poly2 next = offsetPlan(cur, params.setbackEvery);
                if (!tierInsetOk(cur, next)) break;
                const OBB2 nb = orientedBoundingBox(next);
                if (2.0 * std::min(nb.half[0], nb.half[1]) < kMinCoreTier) break;
                cur = next;
                out.push_back({cur, i});
            }
        }
        return out;
    }
    using Env = BuildingParams::Envelope;
    // THE PAGODA'S TIERS: square, a tier a floor from the second floor, each 0.8 of the one below where the lot
    // has the room -- less where it has not, so the top tier still holds the stair (kCoreTierMin): it is a
    // building you walk up, not a model of one
    if (params.shape == BuildingShape::Pagoda) {
        const OBB2 ob = orientedBoundingBox(cur);
        Real s = std::min(ob.half[0], ob.half[1]);
        const int steps = params.floors - 1;
        const Real f = steps > 0 ? std::clamp(std::pow((kCoreTierMin + Real(0.02)) * Real(0.5) / s, Real(1) / steps), Real(0.8), Real(0.98)) : Real(1);
        for (int g = 1; g < params.floors; ++g) {
            s *= f;
            if (2 * s < kCoreTierMin - 1e-6) break;
            const Poly2 next = tierBox(ob, s, s);
            out.push_back({next, g});
            cur = next;
        }
        return out;
    }
    // THE SKY EXPOSURE PLANE: the street wall, then a step every `stepFloors` along the plane (skyRatio up per
    // metre back), the first at least setback1, until the mass covers towerFrac of the lot; the tower above
    // rises straight.
    if (params.envelope == Env::SkyExposure && params.baseFloors > 0 && params.floors > params.baseFloors + 1) {
        const int sf = std::max(1, params.stepFloors);
        const Real run = sf * params.floorHeight / std::max(Real(0.5), params.skyRatio);
        const Real towerArea = area(plan) * std::clamp(params.towerFrac, Real(0.15), Real(0.6));
        bool first = true;
        for (int g = params.baseFloors; g < params.floors - 1; g += sf) {
            if (area(cur) <= towerArea) break;
            const Poly2 next = offsetPlan(cur, first ? std::max(run, params.setback1) : run);
            if (!tierInsetOk(cur, next) || tierShortSide(next) < kCoreTierMin) break;
            out.push_back({next, g});
            cur = next;
            first = false;
        }
        return out;
    }
    // THE TOWER ON ITS LOT'S RECTANGLE: Taper (narrowing, chamfering), Slab (a thin slab on the long axis) and
    // Feathered (a pencil stepping back one face at a time near the top), from `baseFloors` (the floors below
    // are the lot plan -- a base when the rectangle is smaller than the lot).
    if (params.envelope == Env::Taper || params.envelope == Env::Slab || params.envelope == Env::Feathered) {
        const OBB2 ob = orientedBoundingBox(plan);
        Real hw = 0, hd = 0;
        if (!tierBoxInside(plan, ob, hw, hd)) return out;
        const int f0 = std::max(1, params.baseFloors);
        if (f0 >= params.floors) return out;
        auto stand = [&](const Poly2& next, int floor0) {   // a tier on the one below, or (equal to it) nothing new
            if (area(next) >= area(cur) * 0.999) return true;
            if (!tierNestedIn(cur, next) || tierShortSide(next) < kCoreTierMin) return false;
            out.push_back({next, floor0});
            cur = next;
            return true;
        };
        if (params.envelope == Env::Taper) {
            if (!stand(tierBox(ob, hw, hd), f0)) return out;
            const int span = params.floors - f0;
            const int sf = std::max(1, span / 16);   // ~16 steps over the height: a taper, not a staircase
            for (int g = f0 + sf; g < params.floors; g += sf) {
                const Real t = Real(g - f0) / span;
                const Real sc = 1 - (1 - std::clamp(params.taperTop, Real(0.3), Real(1))) * t;
                const Real cut = std::clamp(params.chamferTop, Real(0), Real(0.45)) * t * 2 * std::min(hw, hd) * sc;
                if (!stand(tierBox(ob, hw * sc, hd * sc, cut), g)) break;
            }
            return out;
        }
        if (params.envelope == Env::Slab) {
            const bool longX = hw >= hd;
            const Real shortHalf = longX ? hd : hw, longHalf = longX ? hw : hd;
            const Real sw = std::max(kCoreTierMin * 0.5 + 0.25, shortHalf * std::clamp(params.towerFrac, Real(0.3), Real(1)));
            const Real sl = longHalf * 0.97;
            if (sw >= shortHalf) { stand(tierBox(ob, hw, hd), f0); return out; }
            stand(longX ? tierBox(ob, sl, sw) : tierBox(ob, sw, sl), f0);
            return out;
        }
        // Feathered: the rectangle, then from featherFrom every two floors the BACK face (axis 1, minus side)
        // steps in stepDepth, and from the third step the SIDE face (axis 0, plus side) alternates with it.
        if (!stand(tierBox(ob, hw, hd), f0)) return out;
        Real x0 = -hw, x1 = hw, z0 = -hd, z1 = hd;
        const Real d = std::clamp(params.stepDepth, Real(1.0), Real(4.0));
        const int ff = std::max(f0 + 1, static_cast<int>(params.floors * std::clamp(params.featherFrom, Real(0.3), Real(0.95))));
        int k = 0;
        for (int g = ff; g < params.floors - 1; g += 2, ++k) {
            if (k < 2 || k % 2 == 0) z0 += d; else x1 -= d;
            if (x1 - x0 < kCoreTierMin || z1 - z0 < kCoreTierMin) break;
            if (!stand(tierBox(ob, (x1 - x0) * 0.5, (z1 - z0) * 0.5, 0, Vec2((x0 + x1) * 0.5, (z0 + z1) * 0.5)), g)) break;
        }
        return out;
    }
    // Envelope::None: the uniform offsets, exactly as the storey stack always did.
    for (int i = 1; i < params.floors; ++i) {
        if (params.setbackFloors > 0 && params.setbackEvery > 0 && i % params.setbackFloors == 0) {
            Poly2 next = offsetPlan(cur, params.setbackEvery);
            if (tierInsetOk(cur, next)) { cur = next; out.push_back({cur, i}); }
        }
    }
    return out;
}

// The same outline, point for point (a storey that continues its tier unchanged).
static bool samePlan(const Poly2& a, const Poly2& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i].x != b[i].x || a[i].y != b[i].y) return false;
    return true;
}

std::vector<ColliderTier> colliderTiers(const Poly2& planIn, const BuildingParams& params) {
    std::vector<ColliderTier> out;
    if (params.roofStyle != BuildingParams::RoofStyle::Flat) return out;
    const std::vector<StoreyPlan> sps = storeyPlans(planIn, params);
    if (sps.empty()) return out;
    int tier = -1;
    std::vector<bool> opensTier;   // per collider tier: it begins a new storey tier (a setback), not a turned storey
    for (const StoreyPlan& sp : sps) {
        const bool newTier = sp.tier != tier;
        if (newTier || !samePlan(sp.plan, out.back().plan)) {
            ColliderTier t;
            t.plan = sp.plan;
            t.y0 = out.empty() ? Real(0) : out.back().y1;
            out.push_back(std::move(t));
            opensTier.push_back(newTier);
            tier = sp.tier;
        }
        out.back().y1 = sp.y0 + sp.h;
    }
    // A setback's deck is its slab top 5 cm under the next tier's floor (growPlanBuilding caps the tier below at
    // y - 0.05 with a 0.55 parapet); the main roof's deck is the roof slab's top 5 cm over the last ceiling. A
    // turned storey's top (the next collider tier continues the same storey tier) is no deck: walls meet walls.
    for (std::size_t i = 0; i < out.size(); ++i) {
        const bool last = i + 1 == out.size();
        if (!last && !opensTier[i + 1]) {
            out[i].deck = false;
            out[i].parapet = 0;
            out[i + 1].y0 = out[i].y1;
            continue;
        }
        out[i].y1 += last ? Real(0.05) : Real(-0.05);
        out[i].parapet = last ? params.parapet : Real(0.55);
        if (i + 1 < out.size()) out[i + 1].y0 = out[i].y1;
    }
    return out;
}

namespace {
// The straight stair on a plan, core or no core: interiorLayout's placement (the ground), and a setback tier's
// (stairRuns).
InteriorLayout straightStairOn(const Poly2& planIn, const BuildingParams& params, std::size_t entranceEdge) {
    InteriorLayout il;
    Poly2 plan = planIn;
    if (plan.size() < 3 || params.bigBox >= 6) return il;   // (a mall climbs by its escalators: mallLevel)
    ensureCCW(plan);
    // One full-storey flight, sized by the TALLEST storey it must serve
    // (the ground storey). Riser 0.28 / tread 0.25 (~48 degrees, inside the
    // 50-degree slope limit and 0.55 stepHeight): the 0.18/0.28 first cut
    // read as too long in play -- and round 3's pitch change was silently
    // LOST to a mid-script abort, so this is where it actually lands.
    const int risers =
        std::max(3, static_cast<int>(std::ceil(params.groundHeight / 0.28)));
    il.run = (risers - 1) * il.tread;
    // Candidate edges, longest first, never the entrance edge (the lobby's
    // clear path from the door stays clear).
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < plan.size(); ++i)
        if (i != entranceEdge % plan.size()) order.push_back(i);
    auto elen = [&](std::size_t e) {
        return (plan[(e + 1) % plan.size()] - plan[e]).length();
    };
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return elen(a) > elen(b); });
    // A PASEO's shops (the mall mix on the ground) front the walk AND the street behind: their stair takes an END wall,
    // shortest first -- on the long street wall it blanked every shopfront there
    if (params.shopMix == 3 && params.groundRetail && !params.bigBox)
        std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return elen(a) < elen(b); });
    for (std::size_t e : order) {
        const Vec2 a = plan[e], b = plan[(e + 1) % plan.size()];
        const Real len = elen(e);
        if (len < 4.0) continue;
        const Vec2 u = (b - a) * (1.0 / len);
        const Vec2 nIn(-u.y, u.x);   // CCW plan: inside is left of the edge
        // STRAIGHT flights only (the dog-leg variant is owed: its arrival
        // lands under the slab above unless the hole grows case-by-case).
        // The stair needs its run + a 1.0 m arrival strip along the edge.
        const Real wellLen = il.run + 1.0;
        const Real wellWid = il.width;
        if (len < wellLen + 1.2) continue;
        // Clear of the inner wall skin (interiorInset 0.55) with margin.
        const Real inset = std::max(params.wallThickness + 0.15, Real(0.70));
        const Vec2 s = a + u * ((len - wellLen) * 0.5) + nIn * inset;
        // The FULL stair footprint must sit inside the plan...
        Poly2 fit{s, s + u * wellLen, s + u * wellLen + nIn * wellWid,
                  s + nIn * wellWid};
        bool fits = true;
        for (const Vec2& c : fit)
            if (!pointInPolygon(plan, c)) { fits = false; break; }
        if (!fits) continue;
        il.hasStair = true;
        il.stairDir = u;
        il.stairFoot = s + nIn * (il.width * 0.5);
        il.edge = e;
        // ...but the HOLE cut from ceilings/slabs is only the ascent's upper
        // reach plus a 5 cm lip past the top tread. Floor stays solid beside
        // and beyond it, so walking around the well to the next flight's
        // foot is walking on floor, not falling back down the stairwell.
        // EVERY flight uses this same run (growInterior gives upper storeys
        // the same riser COUNT with shallower risers), so one rect serves
        // every level. The hole must OPEN before the climb runs out of
        // headroom: while it is still closed overhead, the capsule's head
        // plus the NEXT riser must clear the arriving slab (2.2 m rig,
        // r 0.3; the upper storeys' shallow riser is the binding flight,
        // and Jolt's step-up cast is what actually hits first -- the walk
        // gate wedged at EXACTLY the hole edge). "0.25 run" was tuned for
        // the 0.18 pitch and died with it; the start is now DERIVED from
        // the constraint instead of tuned.
        const Real upRiser = human::FLOOR_HEIGHT / risers;
        const Real upSlope = upRiser / il.tread;
        Real holeStart =
            (human::FLOOR_HEIGHT - 2.2 - upRiser - 0.1) / upSlope - 0.3;
        holeStart = std::min(holeStart, il.run * 0.25);
        holeStart = std::max(holeStart, Real(0.3));
        const Vec2 h0 = s + u * holeStart - nIn * 0.05;
        const Vec2 h1 = s + u * (il.run + 0.05) - nIn * 0.05;
        const Vec2 wid = nIn * (wellWid + 0.10);
        il.well = Poly2{h0, h1, h1 + wid, h0 + wid};
        return il;
    }
    return il;
}
}  // namespace

InteriorLayout interiorLayout(const Poly2& planIn, const BuildingParams& params,
                              std::size_t entranceEdge) {
    Poly2 plan = planIn;
    if (plan.size() < 3 || params.bigBox >= 6) return {};
    if (params.floors <= 0 && params.residential && !params.groundRetail) return {};   // (a one-storey house: nothing to climb to)
    ensureCCW(plan);
    // A building with a CORE climbs by its stairwells: no straight stair, no
    // well (the core's shafts are the holes — coreSlabHoles).
    if (coreFor(plan, params, entranceEdge).valid) return {};
    return straightStairOn(plan, params, entranceEdge);
}

std::vector<StairRun> stairRuns(const Poly2& planIn, const BuildingParams& params, std::size_t entranceEdge,
                                const std::vector<StoreyPlan>& storeys) {
    std::vector<StairRun> runs;
    Poly2 plan = planIn;
    if (plan.size() < 3) return runs;
    ensureCCW(plan);
    const int nS = static_cast<int>(storeys.size());
    auto wellFits = [&](const Poly2& tier, const Poly2& well) {
        for (const Vec2& c : well)
            if (!pointInPolygon(tier, c)) return false;
        return true;
    };
    InteriorLayout il = interiorLayout(plan, params, entranceEdge);
    std::size_t sides = plan.size();
    int k0 = 0;
    while (il.hasStair) {
        StairRun r;
        r.il = il;
        r.sides = sides;
        r.k0 = k0;
        r.k1 = k0;
        for (int k = k0 + 1; k < nS; ++k) {
            if (!wellFits(storeys[static_cast<std::size_t>(k)].plan, il.well)) break;
            r.k1 = k;
        }
        if (r.k1 == r.k0 && !runs.empty()) break;   // (a tier no stair climbs into: the runs end here)
        runs.push_back(r);
        if (r.k1 >= nS - 1 || r.k1 == r.k0) break;
        // THE STAIR MOVES INBOARD: the next run laid out on the first storey the well no longer fits, its first
        // flight leaving the last storey of this run (a nested tier: the foot stands inside the storey below too).
        const Poly2& tier = storeys[static_cast<std::size_t>(r.k1) + 1].plan;
        il = straightStairOn(tier, params, entranceEdgeFor(tier, params));
        sides = tier.size();
        k0 = r.k1;
    }
    return runs;
}

const StairRun* runLeaving(const std::vector<StairRun>& runs, int storey) {
    for (const StairRun& r : runs) if (storey >= r.k0 && storey < r.k1) return &r;
    return nullptr;
}

const StairRun* runArriving(const std::vector<StairRun>& runs, int storey) {
    for (const StairRun& r : runs) if (storey > r.k0 && storey <= r.k1) return &r;
    return nullptr;
}

const StairRun* runOn(const std::vector<StairRun>& runs, int storey) {
    if (const StairRun* r = runLeaving(runs, storey)) return r;
    if (const StairRun* r = runArriving(runs, storey)) return r;
    if (runs.size() == 1 && runs[0].k0 == runs[0].k1 && storey == runs[0].k0) return &runs[0];
    return nullptr;
}

Poly2 LobbyPiece::footprint() const {
    Poly2 cs = {c - u * (w * 0.5) - v * (d * 0.5), c + u * (w * 0.5) - v * (d * 0.5),
                c + u * (w * 0.5) + v * (d * 0.5), c - u * (w * 0.5) + v * (d * 0.5)};
    // INSIDE-OUT DESKS (Glenn, 2026-09-17): the ring's winding follows (u, v)'s handedness; force CCW so
    // each side's (dy, -dx) normal points out.
    Real area = 0;
    for (std::size_t i = 0; i < 4; ++i) area += cs[i].x * cs[(i + 1) % 4].y - cs[(i + 1) % 4].x * cs[i].y;
    if (area < 0) std::swap(cs[1], cs[3]);
    return cs;
}

namespace {
// Do two convex polygons overlap (separating axis)?
bool convexOverlap(const Poly2& A, const Poly2& B) {
    for (const Poly2* P : {&A, &B})
        for (std::size_t i = 0; i < P->size(); ++i) {
            const Vec2 e = (*P)[(i + 1) % P->size()] - (*P)[i];
            const Vec2 ax(-e.y, e.x);
            Real a0 = 1e300, a1 = -1e300, b0 = 1e300, b1 = -1e300;
            for (const Vec2& q : A) { const Real t = dot(q, ax); a0 = std::min(a0, t); a1 = std::max(a1, t); }
            for (const Vec2& q : B) { const Real t = dot(q, ax); b0 = std::min(b0, t); b1 = std::max(b1, t); }
            if (a1 < b0 || b1 < a0) return false;
        }
    return true;
}
}  // namespace

std::vector<LobbyPiece> lobbyDressing(const Poly2& plan, std::size_t entranceEdge, const CorePlan& core) {
    std::vector<LobbyPiece> out;
    if (!core.valid || plan.size() < 3) return out;
    const std::size_t e = entranceEdge % plan.size();
    const Vec2 E = (plan[e] + plan[(e + 1) % plan.size()]) * 0.5;
    const Vec2 C = core.frame.toWorld({core.length * 0.5, 0.0});
    if ((E - C).length() <= 7.0) return out;
    // FACING THE DOOR (#60, Glenn: "a flattened reception desk ... clips into the stairs"): the desk's width
    // runs SQUARE to the way it faces. It ran along the core's own axis, and where the door lay along that
    // axis the width and the facing were parallel and the desk collapsed to a line.
    const Vec2 v = normalize(E - C);
    const Vec2 u(v.y, -v.x);
    // the core grown by a walkway: nothing of the lobby's dressing stands in front of a shaft door or a stair
    std::vector<Poly2> coreRects = core.rects();   // (every block: a stairwell placed apart has its doors too)
    for (Poly2& coreRect : coreRects) {
        Vec2 m(0, 0);
        for (const Vec2& q : coreRect) m = m + q;
        m = m * (1.0 / static_cast<Real>(coreRect.size()));
        for (Vec2& q : coreRect) { const Vec2 d = q - m; const Real l = d.length(); if (l > 1e-9) q = q + d * (1.4 / l); }
    }
    const Vec3 wood(0.42, 0.30, 0.20), top(0.62, 0.60, 0.56), pot(0.30, 0.30, 0.32), leaf(0.20, 0.42, 0.22);
    auto group = [&](const Vec2& centre, bool planters) {
        std::vector<LobbyPiece> g;
        g.push_back({centre, u, v, 3.4, 0.9, 0.0, 1.05, wood, true});     // the desk
        g.push_back({centre, u, v, 3.6, 1.0, 1.05, 1.12, top, true});     // its counter top
        if (planters)
            for (Real sgn : {-1.0, 1.0}) {
                const Vec2 pc = centre + u * (sgn * 2.6);
                g.push_back({pc, u, v, 0.7, 0.7, 0.0, 0.62, pot, true});    // planter
                g.push_back({pc, u, v, 0.55, 0.55, 0.62, 1.35, leaf, false});  // its plant
            }
        return g;
    };
    auto fits = [&](const std::vector<LobbyPiece>& g) {
        for (const LobbyPiece& pc : g) {
            const Poly2 fp = pc.footprint();
            for (const Poly2& coreRect : coreRects)
                if (convexOverlap(fp, coreRect)) return false;
            for (const Vec2& q : fp)
                if (!pointInPolygon(plan, q)) return false;
        }
        return true;
    };
    for (const bool planters : {true, false})
        for (Real t = 0.45; t <= 0.80 + 1e-9; t += 0.05) {
            std::vector<LobbyPiece> g = group(C + (E - C) * t, planters);
            if (fits(g)) return g;
        }
    return out;
}

// THE SHOPS of the ground storey (Glenn, 2026-10-01: "I'm still waiting to see these small shops ... I'd also like
// to see that with smaller buildings"): a room behind every shop unit of every storefront edge (facadeLayout's own
// units, so the room sits behind its shopfront and door), from the facade back to a wall that stops short of the
// core or the stair, party walls between. The lobby is whatever is left.
// THE BIG BOX'S FLOOR (Glenn, 2026-10-01): one store. Inside the doors the CHECKOUT lanes (a 10 m band along the
// front), behind them the sales floor in the chain's own stock (furniture.cpp: pallet racks, gondolas, televisions,
// racks of clothes), and across the back the STOCKROOM behind a wall with two doors. Rooms carry the trade:
// Shop styles 7-10 the chain's floor (7 + chain - 1), 11 the checkouts, 12 the stockroom.
static std::vector<ShopFront> mallLevelFronts(const Poly2& plan, const BuildingParams& params, int k);   // (after mallLevel)

Vec2 entranceDoorAt(const Poly2& planIn, const BuildingParams& params) {
    Poly2 plan = planIn;
    ensureCCW(plan);
    const std::size_t e = entranceEdgeFor(plan, params);
    if (e >= plan.size()) return centroid(plan);
    const Face fr = Face::ofEdge(plan, e, 0, params.groundHeight);
    const Vec3 at = fr.at(entranceDoorX(fr, params), 0);
    return Vec2(at.x, at.z);
}

std::vector<ShopFront> shopFrontsOf(const Poly2& planIn, const BuildingParams& params) {
    std::vector<ShopFront> out;
    if (params.bigBox == 6) {   // a mall: its units on every level
        std::vector<ShopFront> all = mallLevelFronts(planIn, params, 0);
        const std::vector<ShopFront> up = mallLevelFronts(planIn, params, 1);
        all.insert(all.end(), up.begin(), up.end());
        return all;
    }
    Poly2 plan = planIn;
    if (plan.size() < 3 || !params.groundRetail || !params.walkableGround) return out;
    ensureCCW(plan);
    const std::size_t entranceEdge = entranceEdgeFor(plan, params);
    for (std::size_t e = 0; e < plan.size(); ++e) {
        const FacadeMode mode = groundModeFor(plan, params, e, entranceEdge);
        if (mode != FacadeMode::Retail && mode != FacadeMode::Entrance) continue;
        const Face fr = Face::ofEdge(plan, e, 0.0, params.groundHeight);
        const FacadeLayout L = facadeLayout(fr, mode, params);
        const Vec2 a = plan[e], d = normalize(plan[(e + 1) % plan.size()] - a), n(d.y, -d.x);
        for (const ShopUnit& u : L.shops) {
            const BayOpening& o0 = L.open[static_cast<std::size_t>(u.b0)];
            const BayOpening& o1 = L.open[static_cast<std::size_t>(u.b1)];
            const BayOpening& od = L.open[static_cast<std::size_t>(u.door)];
            ShopFront f;
            f.a = a + d * o0.x0;
            f.b = a + d * o1.x1;
            f.n = n;
            f.door = a + d * ((od.wx0 + od.wx1) * 0.5);
            f.trade = u.type;
            // (the fascia the facade emits: just above the glazing's head, below the storey's top -- see the shops'
            // fascia in the facade's dressing)
            f.fasciaY0 = std::min(params.groundHeight - 1.0, kShopHead + 0.12);
            f.fasciaY1 = f.fasciaY0 < human::DOOR_HEIGHT + 0.05 ? f.fasciaY0 : f.fasciaY0 + 0.55;
            out.push_back(f);
        }
    }
    return out;
}

// THE AMERICAN MALL (bigBox 6; ~/.claude/plans/malls-v2-and-managed-ground.md; Glenn: "multiple entrances and exits at
// the different wings of the mall ... a two story mall with shops on the second floor ... stairs, an elevator shaft,
// ramps, or escalators"). Its frame: the court's centre, v away from the street, u along it; its wings -- each 40 m
// wide, `arm` metres from the court's centre to its end -- from mallArms and the plan. Along a wing: a 12 m concourse
// with shops both sides on both levels; the upper level open over it (an atrium 6 m wide, bridged every ~28 m) and
// over the court (a 14 m opening the escalators climb through); a wing on the u axis ends in an ANCHOR (a department
// store, both levels), a wing on the v axis in an ENTRANCE (a vestibule below, the food court above); an I-shaped mall
// (no v wings) is entered through the court's front.
// THE BOX MALL is the same mall on ONE level (floors 0; ADR-0271, the old bigBox 5 retired): an I down the long axis,
// a tall skylit storey, its anchor at the -u end and its food court at the +u end, no escalators, no lift, no atria.
struct MallWings {
    bool ok = false;
    bool oneLevel = false;
    Vec2 c, u, v;
    Real arm[4] = {0, 0, 0, 0};   // +u, -u, +v, -v
    static constexpr Real a = 20.0, cw = 6.0;   // the wings' half width; the concourse's half width
    Vec2 dir(int k) const { return k == 0 ? u : k == 1 ? u * -1.0 : k == 2 ? v : v * -1.0; }
    Vec2 lat(int k) const { const Vec2 d = dir(k); return Vec2(-d.y, d.x); }
    Vec2 P(int k, Real s, Real t) const { return c + dir(k) * s + lat(k) * t; }
    bool anchor(int k) const { return k == 1 || (k == 0 && !oneLevel); }   // (one level: the +u end is the food court)
};
static MallWings mallWingsOf(const Poly2& planIn, const BuildingParams& p) {
    MallWings M;
    if (p.bigBox != 6 || !p.mallArms || planIn.size() < 4) return M;
    Poly2 plan = planIn;
    ensureCCW(plan);
    M.c = p.mallCourt;
    M.oneLevel = p.floors <= 0;
    // v: away from the street, snapped to the plan's own edge directions
    const Vec2 fd(p.faceDir.x, p.faceDir.z);
    Real best = -2;
    for (std::size_t e = 0; e < plan.size(); ++e) {
        const Vec2 d = normalize(plan[(e + 1) % plan.size()] - plan[e]);
        for (const Vec2& n : {Vec2(d.y, -d.x), Vec2(-d.y, d.x)})
            if (dot(n, fd * -1.0) > best) { best = dot(n, fd * -1.0); M.v = n; }
    }
    M.u = Vec2(M.v.y, -M.v.x);
    for (int k = 0; k < 4; ++k) {
        if (!(p.mallArms & (1u << k))) continue;
        Real s = MallWings::a;
        while (s < 400 && pointInPolygon(plan, M.c + M.dir(k) * (s + 0.5))) s += 0.5;
        M.arm[k] = s;
    }
    // an anchored wing needs 30 m past the court for its anchor; an OPEN-ENDED one (mallOpenEnds: the anchor is the
    // cell beyond the end wall) 20 m of shops
    auto enough = [&](int k) { return M.arm[k] > MallWings::a + ((p.mallOpenEnds & (1u << k)) ? 20 : 30); };
    M.ok = enough(0) && enough(1);
    return M;
}

Poly2 mallOutline(const Vec2& c, const Vec2& u, const Vec2& v, const Real arm[4]) {
    const Real a = MallWings::a;
    auto P = [&](Real x, Real y) { return c + u * x + v * y; };
    Poly2 q;   // round the cross from the +u wing's street side
    q.push_back(P(a, -a));
    if (arm[0] > 0) { q.push_back(P(arm[0], -a)); q.push_back(P(arm[0], a)); }
    if (arm[2] > 0) { q.push_back(P(a, a)); q.push_back(P(a, arm[2])); q.push_back(P(-a, arm[2])); }
    else if (arm[0] <= 0) q.push_back(P(a, a));
    q.push_back(P(-a, a));
    if (arm[1] > 0) { q.push_back(P(-arm[1], a)); q.push_back(P(-arm[1], -a)); }
    if (arm[3] > 0) { q.push_back(P(-a, -a)); q.push_back(P(-a, -arm[3])); q.push_back(P(a, -arm[3])); }
    else if (arm[1] <= 0) q.push_back(P(-a, -a));
    // a missing front or back wing leaves the court's corner standing on a straight run (the run from one long wing's
    // end to the other's): dropped, or the facade turns a corner mid-wall there
    Poly2 o;
    for (std::size_t i = 0; i < q.size(); ++i) {
        const Vec2 d0 = q[i] - q[(i + q.size() - 1) % q.size()], d1 = q[(i + 1) % q.size()] - q[i];
        if (std::fabs(cross(d0, d1)) > 1e-9 * (d0.length() * d1.length() + 1)) o.push_back(q[i]);
    }
    ensureCCW(o);
    return o;
}

struct MallLevel {
    RoomPlan rp;
    std::vector<ShopFront> fronts;
    std::vector<Poly2> holes;                         // (upper level) the atria
    std::vector<std::pair<Vec2, Vec2>> balustrades;   // (upper level) round the holes, where you could fall
    struct Escalator { Vec2 foot, dir; bool up; };    // foot on the lower level, rising along dir one storey
    std::vector<Escalator> escalators;
    Vec2 liftAt, liftDir;                             // the glass lift's shaft centre and the way its door faces
};
static constexpr Real kEscalatorRun = 9.6;   // 5.5 m at ~30 degrees
static MallLevel mallLevel(const Poly2& planIn, const BuildingParams& params, int k) {
    MallLevel L;
    RoomPlan& rp = L.rp;
    rp.topology = PlateTopology::Ring;
    rp.office = false;
    rp.finish = interiorFinishFor(params);
    const MallWings M = mallWingsOf(planIn, params);
    if (!M.ok || (M.oneLevel && k > 0)) return L;
    const Real a = MallWings::a, cw = MallWings::cw, inset = interiorInset(params);
    // where the wings' shops begin along the spine: past the 40 m court, or on one level past a 16 m entrance hall
    // (a box mall's court is the hall inside its front doors, not the atrium the escalators climb through)
    const Real c0 = M.oneLevel ? Real(8) : a;
    const Real y0 = k == 0 ? 0.0 : params.groundHeight;
    ProcRng h(positionHash(Vec3(M.c.x + 0.41 + k * 7.0, 0.0, M.c.y + 0.17)) ^ static_cast<uint32_t>(params.seed));
    auto next = [&]() { return h.bits(); };
    auto wall = [&](const Vec2& p0, const Vec2& p1, Real doorAt = -1, bool glass = false) {
        RoomWall w; w.a = p0; w.b = p1; w.doorAt = doorAt; w.glass = glass;
        rp.walls.push_back(w);
    };
    auto room = [&](uint8_t style, Poly2 rect) {
        Room r; r.kind = RoomKind::Shop; r.style = style; r.edge = 0; r.rect = std::move(rect);
        rp.rooms.push_back(r);
    };
    for (int wk = 0; wk < 4; ++wk) {
        const Real A = M.arm[wk];
        if (A <= 0) continue;
        // the wing's END: an anchor (u wings, both levels), an entrance vestibule below / the food court above (v wings)
        Real end = A - inset;
        if ((params.mallOpenEnds & (1u << wk)) != 0) {
            // the wing ends OPEN (ADR-0180): the concourse and its shops run to the end wall, a party wall with a wide
            // opening onto the anchor cell beyond
            end = A - inset;
        } else if (M.anchor(wk)) {
            const Real s0 = A - 30.0;
            room(10, {M.P(wk, A - inset, -a + inset), M.P(wk, A - inset, a - inset), M.P(wk, s0, a - inset), M.P(wk, s0, -a + inset)});
            wall(M.P(wk, s0, -a + inset), M.P(wk, s0, -cw));
            wall(M.P(wk, s0, cw), M.P(wk, s0, a - inset));
            end = s0;
        } else if (k == 1 || M.oneLevel) {   // the food court, over the entrance (one level: at the end the anchor is not)
            const Real s0 = A - 26.0;
            room(0, {M.P(wk, A - inset, -a + inset), M.P(wk, A - inset, a - inset), M.P(wk, s0, a - inset), M.P(wk, s0, -a + inset)});
            wall(M.P(wk, s0, -a + inset), M.P(wk, s0, -cw));
            wall(M.P(wk, s0, cw), M.P(wk, s0, a - inset));
            end = s0;
        } else {
            end = A - 9.0;   // the vestibule: open to the doors
        }
        // THE CONCOURSE from the court to the end (lit and furnished below; lit above, over its atrium)
        room(k == 0 ? 21 : 22, {M.P(wk, c0, -cw), M.P(wk, end, -cw), M.P(wk, end, cw), M.P(wk, c0, cw)});
        // THE SHOPS both sides, cut by trade (mall mix), glass fronts on the concourse
        for (int side : {1, -1}) {
            const Real bay = 4.0;
            int left = static_cast<int>((end - c0) / bay);
            Real s = c0;
            while (left >= 2) {
                const uint8_t trade = pickTrade(next(), left, 3);
                const int g = tradeBays(trade, left, next());
                const Real s0 = s, s1 = left - g < 2 ? end : s + g * bay;
                const Real tf = side * cw, tb = side * (a - inset);
                Poly2 r = side > 0 ? Poly2{M.P(wk, s1, tf), M.P(wk, s0, tf), M.P(wk, s0, tb), M.P(wk, s1, tb)}
                                   : Poly2{M.P(wk, s0, tf), M.P(wk, s1, tf), M.P(wk, s1, tb), M.P(wk, s0, tb)};
                room(trade, r);
                wall(M.P(wk, s0, tf), M.P(wk, s1, tf), 0.5, true);
                wall(M.P(wk, s1, tf), M.P(wk, s1, tb));
                if (s0 <= c0 + 1e-3) wall(M.P(wk, s0, tf), M.P(wk, s0, tb));   // the first unit's court-side wall
                ShopFront f;
                f.n = M.lat(wk) * static_cast<Real>(-side);   // into the concourse
                f.a = (side > 0 ? M.P(wk, s1, tf) : M.P(wk, s0, tf)) + f.n * 0.06;
                f.b = (side > 0 ? M.P(wk, s0, tf) : M.P(wk, s1, tf)) + f.n * 0.06;
                f.door = (f.a + f.b) * 0.5;
                f.trade = trade;
                f.fasciaY0 = y0 + 3.4; f.fasciaY1 = y0 + 4.1; f.fasciaProud = 0.02;
                f.indoor = true;
                f.entry = M.P(3, a + 1.5, 0);   // the court's front doors (the mall's own way in)
                L.fronts.push_back(f);
                s = s1;
                left = static_cast<int>((end - s + 1e-6) / bay);
            }
        }
        // THE UPPER LEVEL's ATRIUM down the concourse, bridged every ~28 m, a balustrade along both edges
        if (k == 1) {
            const Real h0 = a + 2.0, h1 = end - 2.0, ht = cw - 3.0;
            Real s = h0;
            while (s < h1 - 4.0) {
                const Real s1 = std::min(h1, s + 25.0);
                L.holes.push_back({M.P(wk, s, -ht), M.P(wk, s1, -ht), M.P(wk, s1, ht), M.P(wk, s, ht)});
                for (Real t : {-ht, ht}) L.balustrades.push_back({M.P(wk, s, t), M.P(wk, s1, t)});
                L.balustrades.push_back({M.P(wk, s, -ht), M.P(wk, s, ht)});
                L.balustrades.push_back({M.P(wk, s1, -ht), M.P(wk, s1, ht)});
                s = s1 + 3.0;   // a bridge
            }
        }
    }
    // THE COURT: open below; above, a 14 m opening the escalators climb through, the glass lift in its corner
    const Real ch = 7.0;
    if (k == 0) room(23, {M.P(3, -a + inset, -c0 + inset), M.P(3, -a + inset, c0 - inset), M.P(3, a - inset, c0 - inset), M.P(3, a - inset, -c0 + inset)});
    else {
        L.holes.push_back({M.c + M.u * -ch + M.v * -ch, M.c + M.u * ch + M.v * -ch, M.c + M.u * ch + M.v * ch, M.c + M.u * -ch + M.v * ch});
        // the balustrade round it, open where the escalators land (the +u edge, v in [-3, 0])
        L.balustrades.push_back({M.c + M.u * -ch + M.v * -ch, M.c + M.u * ch + M.v * -ch});
        L.balustrades.push_back({M.c + M.u * ch + M.v * ch, M.c + M.u * -ch + M.v * ch});
        L.balustrades.push_back({M.c + M.u * -ch + M.v * ch, M.c + M.u * -ch + M.v * -ch});
        L.balustrades.push_back({M.c + M.u * ch + M.v * -ch, M.c + M.u * ch + M.v * -3.2});
        L.balustrades.push_back({M.c + M.u * ch + M.v * 0.2, M.c + M.u * ch + M.v * ch});
    }
    // (both levels know them: the lower one walks onto their feet, the upper one off their heads; one level has none)
    if (!M.oneLevel) {
        L.escalators.push_back({M.c + M.u * (ch - kEscalatorRun) + M.v * -2.4, M.u, true});
        L.escalators.push_back({M.c + M.u * (ch - kEscalatorRun) + M.v * -0.9, M.u, false});
        L.liftAt = M.c + M.u * -(ch - 1.4) + M.v * (ch - 1.4);
        L.liftDir = M.u;
    }
    // an I-shaped mall (no v wings) is entered through the court's front: its doors on the -v face
    if (!(params.mallArms & 0x8)) for (ShopFront& f : L.fronts) f.entry = M.c + M.v * -(a + 1.5);
    else for (ShopFront& f : L.fronts) f.entry = M.P(3, M.arm[3] + 1.5, 0);
    return L;
}

static std::vector<ShopFront> mallLevelFronts(const Poly2& plan, const BuildingParams& params, int k) {
    return mallLevel(plan, params, k).fronts;
}


static RoomPlan bigBoxRoomPlan(const Poly2& planIn, const BuildingParams& params, std::size_t entranceEdge) {
    RoomPlan rp;
    rp.topology = PlateTopology::Ring;
    rp.office = false;
    rp.finish = interiorFinishFor(params);
    Poly2 plan = planIn;
    ensureCCW(plan);
    if (plan.size() != 4 || entranceEdge >= plan.size()) return rp;
    const Real inset = interiorInset(params);
    const Vec2 a = plan[entranceEdge], b = plan[(entranceEdge + 1) % 4];
    const Real W = (b - a).length();
    if (W < 20) return rp;
    const Vec2 d = (b - a) * (1.0 / W), nOut(d.y, -d.x);
    Real D = 0;
    for (const Vec2& v : plan) D = std::max(D, dot(a - v, nOut));
    if (D < 30) return rp;
    auto P = [&](Real x, Real v) { return a + d * x - nOut * v; };
    auto rect = [&](Real v0, Real v1) { return Poly2{P(inset, v0), P(W - inset, v0), P(W - inset, v1), P(inset, v1)}; };
    const Real vc = inset + 10.0, vs = D - inset - 12.0;
    Room checkout, floor, stock;
    checkout.kind = floor.kind = stock.kind = RoomKind::Shop;
    checkout.style = 11;
    floor.style = static_cast<uint8_t>(7 + (std::clamp<int>(params.bigBox, 1, 4) - 1));
    stock.style = 12;
    checkout.rect = rect(inset, vc);
    floor.rect = rect(vc, vs);
    stock.rect = rect(vs, D - inset);
    checkout.edge = floor.edge = stock.edge = entranceEdge;
    rp.rooms = {checkout, floor, stock};
    // the stockroom wall, in two runs, each with a door
    for (int k = 0; k < 2; ++k) {
        RoomWall w;
        w.a = P(k == 0 ? W - inset : W * 0.5, vs);
        w.b = P(k == 0 ? W * 0.5 : inset, vs);
        w.doorAt = 0.5;
        rp.walls.push_back(w);
    }
    return rp;
}

// A shop room's own dice (its wall colour of the trade's three): from its front corner, so the walls (shopRoomPlan)
// and the floor and ceiling (growInterior) agree.
static uint32_t shopRoomDice(const Poly2& rect) {
    return rect.empty() ? 0u : positionHash(Vec3(rect[0].x + 0.37, 0.0, rect[0].y + 0.71));
}
static uint32_t shopRoomDice(const Room& r) { return shopRoomDice(r.rect); }
// EVERY FACE OF A SHOP'S WALLS takes its room's finish (trades.h tradeInterior; Glenn: "white walls for a bar?
// Yikes"): each side of each wall, the shop room just off it. Neighbours each emit the party wall between them, the
// copies coincide -- and get the same two faces, so nothing fights.
static void paintShopRooms(RoomPlan& rp) {
    for (RoomWall& w : rp.walls) {
        const Vec2 dv = w.b - w.a;
        const Real L = dv.length();
        if (L < 0.05) continue;
        const Vec2 d = dv * (1.0 / L), nn(d.y, -d.x), mid = (w.a + w.b) * 0.5;
        for (int k = 0; k < 2; ++k) {
            const Vec2 probe = mid + nn * (k == 0 ? 0.3 : -0.3);
            for (const Room& r : rp.rooms) {
                if (r.kind != RoomKind::Shop || !pointInPolygon(r.rect, probe)) continue;
                const TradeInterior& ti = tradeInterior(r.style);
                RoomWall::Face& f = k == 0 ? w.faceA : w.faceB;
                f.set = true;
                f.paint = ti.walls[shopRoomDice(r) % 3u];
                f.dadoH = ti.dadoH;
                f.dado = ti.dado;
                break;
            }
        }
    }
}

// A ROOM'S OWN FIT-OUT (floor_zones.h RoomFinish): the paint of the side of a finished room a point just inside it is
// nearest -- seen from its door (its frame's side 2, looking toward side 0): the door's wall, the far wall, the left or
// the right -- nullptr when that side keeps the floor's paint.
static const RoomFinish::Paint* finishSideAt(const Room& r, const RoomFinish& f, const Vec2& p) {
    const Poly2& fr = r.frame.size() == 4 ? r.frame : r.rect;
    if (fr.size() != 4) return nullptr;
    const Vec2 U = fr[1] - fr[0], V = fr[3] - fr[0];
    const Real W = U.length(), D = V.length();
    if (W < 1e-6 || D < 1e-6) return nullptr;
    const Vec2 u = U * (1.0 / W), v = V * (1.0 / D), right(v.y, -v.x);   // (looking -v from the door)
    const Real lx = dot(p - fr[0], u), lz = dot(p - fr[0], v);
    const bool rightIsW = dot(right, u) > 0;
    const Real dFar = std::fabs(lz), dDoor = std::fabs(D - lz), d0 = std::fabs(lx), dW = std::fabs(W - lx);
    const RoomFinish::Paint* side = &f.far;
    Real best = dFar;
    if (dDoor < best) { best = dDoor; side = &f.door; }
    if (d0 < best) { best = d0; side = rightIsW ? &f.left : &f.right; }
    if (dW < best) { side = rightIsW ? &f.right : &f.left; }
    return side->set ? side : nullptr;
}
static const RoomFinish* finishOf(const Room& r) { return FloorProgramBook::global().finish(r.finish); }

// EVERY FACE OF A FINISHED ROOM'S PARTITIONS in its side's paint (a Cornell room's red wall, its green one): the room
// just off each side of each wall; a face a shop's finish already took keeps it.
static void paintFinishedRooms(RoomPlan& rp) {
    bool any = false;
    for (const Room& r : rp.rooms) any = any || finishOf(r) != nullptr;
    if (!any) return;
    for (RoomWall& w : rp.walls) {
        const Vec2 dv = w.b - w.a;
        const Real L = dv.length();
        if (L < 0.05) continue;
        const Vec2 d = dv * (1.0 / L), nn(d.y, -d.x), mid = (w.a + w.b) * 0.5;
        for (int k = 0; k < 2; ++k) {
            RoomWall::Face& face = k == 0 ? w.faceA : w.faceB;
            if (face.set) continue;
            const Vec2 probe = mid + nn * (k == 0 ? 0.3 : -0.3);
            for (const Room& r : rp.rooms) {
                const RoomFinish* f = finishOf(r);
                if (!f || r.rect.size() < 3 || !pointInPolygon(r.rect, probe)) continue;
                if (const RoomFinish::Paint* pt = finishSideAt(r, *f, probe)) {
                    face.set = true;
                    face.paint = pt->color;
                }
                break;
            }
        }
    }
}

// ...and ITS OUTSIDE WALLS, FLOOR AND CEILING: a painted lining 1 cm in front of each outside wall it stands against
// (the facade's inner skin, cut round that wall's doors and windows: RoomPlan::openings), a floor and a ceiling just
// proud of the slab's. `plan` the storey's plan, `inset` the outside walls' inner face, `y0` the storey's floor, `h`
// its height; the ground storey's floor is the lobby floor the exterior lays 7 cm up.
static void emitRoomFinishes(RenderMesh& out, const RoomPlan& rp, const Poly2& plan, Real inset, Real y0, Real h,
                             bool ground) {
    const Poly2 inner = offsetPolygonEdges(plan, std::vector<Real>(plan.size(), -inset));
    const Real fy = y0 + (ground ? 0.078 : 0.058), cy = y0 + h - 0.256;
    for (const Room& r : rp.rooms) {
        const RoomFinish* f = finishOf(r);
        if (!f || r.rect.size() < 3) continue;
        Poly2 rect = r.rect;
        ensureCCW(rect);
        for (std::size_t i = 0; i < rect.size(); ++i) {
            const Vec2 p = rect[i], q = rect[(i + 1) % rect.size()];
            const Real L = (q - p).length();
            if (L < 0.1) continue;
            const Vec2 d = (q - p) * (1.0 / L), outN(d.y, -d.x);   // (CCW: the outside is right of the edge)
            const Vec2 mid = (p + q) * 0.5;
            if (pointInPolygon(inner, mid + outN * 0.05)) continue;   // a partition: emitRooms paints its faces
            const RoomFinish::Paint* pt = finishSideAt(r, *f, mid - outN * 0.3);
            if (!pt) continue;
            // the openings on this wall, as spans along it [s0, s1] and up it [sill, head]
            struct Hole { Real s0, s1, v0, v1; };
            std::vector<Hole> holes;
            std::vector<Real> cuts{0, L};
            for (const WallOpening& o : rp.openings) {
                if (distToSegment(o.a, p, q) > 0.6 || distToSegment(o.b, p, q) > 0.6) continue;
                Real s0 = dot(o.a - p, d), s1 = dot(o.b - p, d);
                if (s0 > s1) std::swap(s0, s1);
                s0 = std::max(s0, Real(0));
                s1 = std::min(s1, L);
                if (s1 - s0 < 0.05) continue;
                holes.push_back({s0, s1, o.sill, o.head});
                cuts.push_back(s0);
                cuts.push_back(s1);
            }
            std::sort(cuts.begin(), cuts.end());
            const Vec2 in = outN * -0.01;
            const Vec3 nrm(-outN.x, 0, -outN.y);
            auto quad = [&](Real s0, Real s1, Real ya, Real yb) {
                if (s1 - s0 < 1e-3 || yb - ya < 1e-3) return;
                const Vec2 A = p + d * s0 + in, B = p + d * s1 + in;
                MeshBuilder::emitQuad(out, Vec3(A.x, ya, A.y), Vec3(B.x, ya, B.y), Vec3(B.x, yb, B.y), Vec3(A.x, yb, A.y), nrm,
                                      pt->color);
            };
            for (std::size_t c = 0; c + 1 < cuts.size(); ++c) {
                const Real s0 = cuts[c], s1 = cuts[c + 1];
                if (s1 - s0 < 1e-3) continue;
                std::vector<std::pair<Real, Real>> gaps;   // the openings over this span, up the wall
                for (const Hole& hl : holes)
                    if (hl.s0 <= s0 + 1e-6 && hl.s1 >= s1 - 1e-6) gaps.push_back({y0 + hl.v0, y0 + hl.v1});
                std::sort(gaps.begin(), gaps.end());
                Real y = fy;
                for (const std::pair<Real, Real>& g : gaps) {
                    quad(s0, s1, y, std::max(y, g.first));
                    y = std::max(y, g.second);
                }
                quad(s0, s1, y, cy);
            }
        }
        // the floor and the ceiling over the room's rectangle
        if (rect.size() == 4 && (f->floor.set || f->ceiling.set)) {
            if (f->floor.set) MeshBuilder::emitFill(out, MeshFrame::level(fy), {rect, true}, f->floor.color);
            if (f->ceiling.set) MeshBuilder::emitFill(out, MeshFrame::level(cy, false), {rect, true}, f->ceiling.color);
        }
    }
}

static RoomPlan shopRoomPlan(const Poly2& planIn, const BuildingParams& params, std::size_t entranceEdge, Real y0,
                             Real h, const CorePlan& core, const Poly2& well, const Vec2& stairFoot = Vec2(1e30, 1e30)) {
    // A HOTEL'S LOBBY (Glenn, 2026-10-13: "Okay do that" -- the hotel's ground floor was shops round an open middle,
    // no reception): along the entrance face, from its glass to the lifts (to 1 m short of the core; else 45% of the
    // plate, at most 10 m), as wide as the face less the corner shops of the faces either side. The shops of the other
    // faces stay -- a hotel's bar, its cafe. Added after the walk-through check: it has no walls of its own.
    auto addHotelLobby = [&](RoomPlan& out) {
        if (params.civicRooms != 17 || entranceEdge >= planIn.size()) return;
        Poly2 pl = planIn;
        ensureCCW(pl);
        const std::size_t m = pl.size();
        const Vec2 em = (planIn[entranceEdge] + planIn[(entranceEdge + 1) % planIn.size()]) * 0.5;
        std::size_t e = 0;
        Real best = 1e9;
        for (std::size_t i = 0; i < m; ++i) {
            const Real dd = ((pl[i] + pl[(i + 1) % m]) * 0.5 - em).length();
            if (dd < best) { best = dd; e = i; }
        }
        const Vec2 a = pl[e], dv = pl[(e + 1) % m] - a;
        const Real W = dv.length();
        if (W < 6.0) return;
        const Vec2 d = dv * (1.0 / W), nOut(d.y, -d.x);
        const Real inset = interiorInset(params);
        Real across = 0;
        for (const Vec2& v : pl) across = std::max(across, dot(a - v, nOut));
        Real deep = std::min(Real(10.0), across * 0.45);
        if (core.valid) {
            Real cd = 1e9;
            for (const Poly2& cr : core.rects())
                for (const Vec2& c : cr) cd = std::min(cd, dot(a - c, nOut));
            deep = cd - 1.0;
        }
        if (deep < inset + 4.0) return;
        Real x0 = inset, x1 = W - inset;
        for (const Room& r : out.rooms) {   // the corner shops of the faces either side
            Real s0 = 1e9, s1 = -1e9, t0 = 1e9;
            for (const Vec2& q : r.rect) {
                s0 = std::min(s0, dot(q - a, d)); s1 = std::max(s1, dot(q - a, d)); t0 = std::min(t0, dot(a - q, nOut));
            }
            if (t0 > deep - 0.05 || s1 <= x0 || s0 >= x1) continue;
            if ((s0 + s1) * 0.5 < W * 0.5) x0 = std::max(x0, s1); else x1 = std::min(x1, s0);
        }
        if (x1 - x0 < 6.0) return;
        auto P = [&](Real x, Real v) { return a + d * x - nOut * v; };
        Room lobby;
        lobby.edge = e;
        lobby.kind = RoomKind::HotelLobby;
        lobby.rect = {P(x0, inset), P(x1, inset), P(x1, deep), P(x0, deep)};
        out.rooms.push_back(lobby);
    };
    RoomPlan rp;
    rp.topology = PlateTopology::Ring;
    rp.office = false;
    rp.finish = interiorFinishFor(params);
    if (!params.groundRetail || !params.walkableGround || planIn.size() < 3) return rp;
    Poly2 plan = planIn;
    ensureCCW(plan);
    const std::size_t n = plan.size();
    const Real inset = interiorInset(params);
    const std::vector<Poly2> coreRs = core.valid ? core.rects() : std::vector<Poly2>{well};
    std::vector<Poly2> taken;
    std::vector<std::pair<std::size_t, std::size_t>> wallsOf;   // each shop room's walls: [first, end) in rp.walls
    for (std::size_t e = 0; e < n; ++e) {
        const FacadeMode mode = groundModeFor(plan, params, e, entranceEdge);
        if (mode != FacadeMode::Retail && mode != FacadeMode::Entrance) continue;
        const Face fr = Face::ofEdge(plan, e, y0, h);
        const FacadeLayout L = facadeLayout(fr, mode, params);
        if (L.shops.empty()) continue;
        const Vec2 a = plan[e], dv = plan[(e + 1) % n] - a;
        const Real W = dv.length();
        if (W < 1e-6) continue;
        const Vec2 d = dv * (1.0 / W), nOut(d.y, -d.x);
        // How deep: to 1.5 m short of the core or stair (only where it stands in front), else 45% of the plate.
        Real across = 0;
        for (const Vec2& v : plan) across = std::max(across, dot(a - v, nOut));
        const Real deep = std::min(Real(10.0), across * 0.45);
        // The core's span along this edge and its distance in: a unit IN FRONT of it stops 1.5 m short; the others
        // keep the full depth (the cap used to apply to every unit on the edge: 44 units "too shallow" on the island).
        struct InFront { Real t0 = 1e9, t1 = -1e9, dist = 1e9; };
        std::vector<InFront> cores;   // one a block (a layout's stairwells stand apart from its lifts)
        for (const Poly2& coreR : coreRs) {
            if (coreR.size() < 3) continue;
            InFront f;
            for (const Vec2& c : coreR) {
                f.t0 = std::min(f.t0, dot(c - a, d)); f.t1 = std::max(f.t1, dot(c - a, d));
                f.dist = std::min(f.dist, dot(a - c, nOut));
            }
            cores.push_back(f);
        }
        static const bool why = std::getenv("RT_SHOP_WHY") != nullptr;
        if (deep < inset + 3.0) {
            if (why) std::fprintf(stderr, "[shop why] edge %zu: too shallow (deep %.1f, across %.1f, core %d)\n", e, deep, across, core.valid ? 1 : 0);
            continue;
        }
        auto P = [&](Real x, Real v) { return a + d * x - nOut * v; };
        // The STAIR and its approach stay lobby: a shop that would cover them is cut short of them, or left out.
        Poly2 stairZone;
        if (well.size() >= 3) {
            const Vec2 wc = centroid(well);
            stairZone = well;
            for (Vec2& v : stairZone) v = v + normalize(v - wc) * 2.5;
        }
        for (const ShopUnit& u : L.shops) {
            const Real x0 = L.open[static_cast<std::size_t>(u.b0)].x0, x1 = L.open[static_cast<std::size_t>(u.b1)].x1;
            Real dpt = deep;
            for (const InFront& f : cores)
                if (x1 > f.t0 - 1.0 && x0 < f.t1 + 1.0) dpt = std::min(dpt, f.dist - 1.5);
            if (dpt < inset + 3.0) {
                if (why) std::fprintf(stderr, "[shop why] edge %zu: a unit in front of the core is too shallow (%.1f)\n", e, dpt);
                continue;
            }
            if (stairZone.size() >= 3) {
                for (int tries = 0; tries < 8; ++tries) {
                    const Poly2 r0 = {P(x0, inset), P(x1, inset), P(x1, dpt), P(x0, dpt)};
                    bool hit = false;
                    for (const Vec2& v : stairZone) if (pointInPolygon(r0, v)) hit = true;
                    const Vec2 c0 = centroid(r0);
                    for (const Vec2& v : r0) if (pointInPolygon(stairZone, v + (c0 - v) * 0.02)) hit = true;
                    if (!hit) break;
                    dpt -= 1.0;
                }
                if (dpt < inset + 3.0) {
                    if (why) std::fprintf(stderr, "[shop why] edge %zu: a unit is cut short by the stair to %.1f\n", e, dpt);
                    continue;
                }
            }
            // A corner: the shop on the other edge got there first -- this one is cut shallower until it clears.
            // (separating axes, not corners-inside: two units crossing in a + at a corner have no corner inside the
            // other, and both were furnished -- a bar's counter ran through the pharmacy behind it)
            auto clashes = [&](const Poly2& r) {
                auto apart = [](const Poly2& A, const Poly2& B) {
                    for (const Poly2* P : {&A, &B})
                        for (std::size_t i = 0; i < P->size(); ++i) {
                            const Vec2 ed = (*P)[(i + 1) % P->size()] - (*P)[i];
                            const Vec2 ax(-ed.y, ed.x);
                            Real a0 = 1e30, a1 = -1e30, b0 = 1e30, b1 = -1e30;
                            for (const Vec2& v : A) { a0 = std::min(a0, dot(v, ax)); a1 = std::max(a1, dot(v, ax)); }
                            for (const Vec2& v : B) { b0 = std::min(b0, dot(v, ax)); b1 = std::max(b1, dot(v, ax)); }
                            const Real slack = 0.02 * ax.length();   // touching (a party wall) is not a clash
                            if (a1 <= b0 + slack || b1 <= a0 + slack) return true;
                        }
                    return false;
                };
                for (const Poly2& t : taken) if (!apart(r, t)) return true;
                return false;
            };
            Poly2 r = {P(x0, inset), P(x1, inset), P(x1, dpt), P(x0, dpt)};
            bool clash = clashes(r);
            while (clash && dpt - 1.0 >= inset + 3.0) {
                dpt -= 1.0;
                r = {P(x0, inset), P(x1, inset), P(x1, dpt), P(x0, dpt)};
                clash = clashes(r);
            }
            if (clash) {
                if (why) std::fprintf(stderr, "[shop why] edge %zu: a unit clashes with a corner shop\n", e);
                continue;
            }
            taken.push_back(r);
            Room rm;
            rm.edge = e;
            rm.kind = RoomKind::Shop;
            rm.style = u.type;
            rm.rect = r;
            rp.rooms.push_back(rm);
            const std::size_t firstWall = rp.walls.size();
            // Its walls: the back, and a party wall at each side (not where the side is the plan's own end).
            RoomWall back; back.a = P(x1, dpt); back.b = P(x0, dpt);
            rp.walls.push_back(back);
            for (Real x : {x0, x1}) {
                if (x < inset + 0.05 || x > W - inset - 0.05) continue;
                RoomWall w; w.a = P(x, inset); w.b = P(x, dpt);
                rp.walls.push_back(w);
            }
            wallsOf.push_back({firstWall, rp.walls.size()});
        }
    }
    // The LOBBY must still reach the stair from the building's entrance: walk it (the shops' walls only, a probe
    // room at the stair's foot); a ground floor that would wall the stair off gets no shops.
    if (!rp.rooms.empty() && stairFoot.x < 1e29 && entranceEdge < n) {
        const Vec2 a = plan[entranceEdge], b = plan[(entranceEdge + 1) % n];
        const Vec2 d = normalize(b - a), nOut(d.y, -d.x);
        const Vec2 entry = (a + b) * 0.5 - nOut * (inset + 0.8);
        Room foot;
        foot.rect = {stairFoot + Vec2(-0.3, -0.3), stairFoot + Vec2(0.3, -0.3), stairFoot + Vec2(0.3, 0.3),
                     stairFoot + Vec2(-0.3, 0.3)};
        // ...and when the shops wall it off, they give way ONE AT A TIME, the nearest the stair first, until the lobby
        // walks through -- not all of them: a whole ground floor of shopfronts with no shop behind any (56 of the
        // island's 377 shop buildings) is what the old all-or-nothing rule left
        std::vector<char> keep(rp.rooms.size(), 1);
        auto planWith = [&]() {
            RoomPlan out = rp;
            out.rooms.clear();
            out.walls.clear();
            for (std::size_t k = 0; k < rp.rooms.size(); ++k) {
                if (!keep[k]) continue;
                out.rooms.push_back(rp.rooms[k]);
                for (std::size_t w = wallsOf[k].first; w < wallsOf[k].second; ++w) out.walls.push_back(rp.walls[w]);
            }
            return out;
        };
        for (std::size_t dropped = 0;; ++dropped) {
            RoomPlan probe;
            probe.walls = planWith().walls;
            probe.rooms.push_back(foot);
            if (floorIsWalkable(probe, plan, entry, well)) break;
            if (dropped >= rp.rooms.size()) return RoomPlan{};
            std::size_t worst = rp.rooms.size();
            Real best = 1e30;
            for (std::size_t k = 0; k < rp.rooms.size(); ++k) {
                if (!keep[k]) continue;
                const Real dk = (centroid(rp.rooms[k].rect) - stairFoot).lengthSquared();
                if (dk < best) { best = dk; worst = k; }
            }
            if (worst >= rp.rooms.size()) return RoomPlan{};
            keep[worst] = 0;
        }
        RoomPlan out = planWith();
        paintShopRooms(out);
        addHotelLobby(out);
        return out;
    }
    paintShopRooms(rp);
    addHotelLobby(rp);
    return rp;
}

// THE FIRE ESCAPE (attached buildings; Glenn, 2026-10-01: "different ways up to the second floor"; 2026-12-22: "The fire
// escapes aren't real and you can't climb them"). A steel stair on the REAR face, at the end clear of the back door. At
// every floor a balcony of grating: a strip along the wall under the windows, a FOOT landing at one end where the next
// flight begins and a HEAD landing at the other where the last one arrives. The flights stand in the strip outside,
// all rising the same way, each a storey over the one below. You come up onto the head landing, walk back along the
// wall and step out onto the foot landing, facing the stairs: the flight used to start beside the walk with its steps
// already rising, and nobody could get on it. 45 degrees or so, the steps 0.2 m, a metre of balcony, 0.85 m between
// the flight's rails. A ladder goes on from the top balcony to a flat roof (fireEscapeRoofLadder).
struct EscapePlan {
    Face fr;
    bool flip = false, ok = false;   // built as if to the right of the door; mirrored to its left (x -> W - x)
    Real x0 = 0, x1 = 0;             // the balconies' run along the wall
    Real head = 0.95, foot = 0.95;   // the two landings' lengths
    Real zi0 = 0.05, zi1 = 0.95, zo1 = 1.80;   // the wall strip, the flights' strip
    std::vector<Real> levels;        // the yard, then every floor it serves (over baseY)
    Real mx(Real x) const { return flip ? fr.width - x : x; }
    Real flightEnd() const { return x1 - head; }
    Real flightStart(std::size_t k) const {   // the flight up to levels[k]: about 42 degrees, steeper where the wall is short
        const Real rise = levels[k] - levels[k - 1];
        return std::max(k == 1 ? x0 : x0 + foot, flightEnd() - rise * 1.1);
    }
};
static EscapePlan escapePlanOf(const Poly2& planIn, const BuildingParams& params, Real baseY) {
    EscapePlan E;
    Poly2 plan = planIn;
    if (!params.fireEscape || plan.size() < 3) return E;
    ensureCCW(plan);
    const std::size_t re = rearEdgeOf(plan, params);
    if (re >= plan.size()) return E;
    const std::vector<StoreyPlan> st = storeyPlans(plan, params);
    if (st.size() < 2) return E;
    E.fr = Face::ofEdge(plan, re, baseY, params.groundHeight);
    const Real W = E.fr.width;
    Real doorX0 = W * 0.5, doorX1 = W * 0.5;
    if (params.backDoor)
        for (const BayOpening& o : facadeLayout(E.fr, FacadeMode::Rear, params).open)
            if (o.backDoor) { doorX0 = o.x0; doorX1 = o.x1; }
    E.flip = doorX0 > W - doorX1;   // the side of the door with more room
    const Real room = E.flip ? doorX0 : W - doorX1;
    E.levels.push_back(0);
    Real rise = 0;
    for (std::size_t k = 1; k < st.size() && st[k].plan.size() == plan.size(); ++k) {   // (a setback: stop at the tier)
        E.levels.push_back(st[k].y0);
        if (k > 1) rise = std::max(rise, st[k].y0 - st[k - 1].y0);
    }
    if (E.levels.size() < 2) return E;
    E.x1 = W - 0.3;
    const Real most = room - 0.4;
    const Real want = std::max(E.head + E.foot + rise * 1.1, E.head + E.levels[1] * 1.1);
    const Real span = std::min(want, most);
    if (span < std::max(E.head + E.foot + rise * 0.7, E.head + E.levels[1] * 0.7)) return E;   // steeper than 55 degrees: none
    E.x0 = E.x1 - span;
    E.ok = true;
    return E;
}

// `vis` gets the drawing (Metal), `col` the treads, landings and rails (the FireEscapeSystem's collider); either may be
// null. From the plan and params alone: the two agree.
static void emitFireEscape(BuildingMesh* vis, RenderMesh* col, const Poly2& plan, const BuildingParams& params,
                           Real baseY, bool full) {
    const EscapePlan E = escapePlanOf(plan, params, baseY);
    if (!E.ok) return;
    const Face& fr = E.fr;
    const Vec3 X = fr.h, U(0, 1, 0), N = fr.n;
    const Vec3 iron(0.11, 0.11, 0.12);
    RenderMesh steel;
    enum : int { kSeen = 1, kSolid = 2 };
    // An axis-aligned box in face space (x along the wall, y up from baseY, z out from it).
    auto box = [&](Real x0, Real x1, Real y0, Real y1, Real z0, Real z1, int what) {
        const Real a = std::min(E.mx(x0), E.mx(x1)), b = std::max(E.mx(x0), E.mx(x1));
        if (b - a < 1e-4) return;
        const Scope sc{fr.at(a, 0) + U * y0 + N * z0, {X, U, N}, Vec3(b - a, y1 - y0, z1 - z0)};
        if (vis && (what & kSeen)) MeshBuilder::emitBox(steel, sc.frame(), iron);
        if (col && (what & kSolid)) MeshBuilder::emitBox(*col, sc.frame(), iron);
    };
    // A box sloped up the flight (x0,y0) -> (x1,y1): `lift` above the pitch line, `t` thick, z0..z1.
    auto sloped = [&](Real x0, Real y0, Real x1, Real y1, Real lift, Real t, Real z0, Real z1, int what) {
        const Real dx = E.mx(x1) - E.mx(x0), dy = y1 - y0, len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-6) return;
        const Real sx = dx < 0 ? -1.0 : 1.0;   // the up-normal of the pitch line stays up when mirrored
        const Vec3 a0 = (X * dx + U * dy) * (1.0 / len), a1 = (X * (-dy * sx) + U * (dx * sx)) * (1.0 / len);
        const Scope sc{fr.at(E.mx(x0), 0) + U * y0 + a1 * lift + N * z0, {a0, a1, N}, Vec3(len, t, z1 - z0)};
        if (vis && (what & kSeen)) MeshBuilder::emitBox(steel, sc.frame(), iron);
        if (col && (what & kSolid)) MeshBuilder::emitBox(*col, sc.frame(), iron);
    };
    // GRATING: bars the long way on bearers across (a plate from afar); one flat top to walk on
    auto grate = [&](Real x0, Real x1, Real y, Real z0, Real z1) {
        box(x0, x1, y - 0.05, y, z0, z1, kSolid);
        if (!full) { box(x0, x1, y - 0.05, y, z0, z1, kSeen); return; }
        const int n = std::max(2, static_cast<int>(std::lround((z1 - z0) / 0.11)));
        for (int i = 0; i <= n; ++i) {
            const Real z = z0 + (z1 - z0 - 0.045) * i / n;
            box(x0, x1, y - 0.04, y, z, z + 0.045, kSeen);
        }
        const int m = std::max(1, static_cast<int>(std::lround((x1 - x0) / 1.1)));
        for (int i = 0; i <= m; ++i) {
            const Real x = x0 + (x1 - x0 - 0.05) * i / m;
            box(x, x + 0.05, y - 0.10, y - 0.04, z0, z1, kSeen);
        }
    };
    // A RAIL along x at z, or along z at x: a top bar, a knee bar and posts; solid as a sheet
    auto railX = [&](Real x0, Real x1, Real y, Real z) {
        box(x0, x1, y, y + 1.05, z - 0.02, z + 0.02, kSolid);
        box(x0, x1, y + 1.01, y + 1.05, z - 0.02, z + 0.02, kSeen);
        if (!full) return;
        box(x0, x1, y + 0.52, y + 0.55, z - 0.012, z + 0.012, kSeen);
        const int m = std::max(1, static_cast<int>(std::lround((x1 - x0) / 1.0)));
        for (int i = 0; i <= m; ++i) {
            const Real x = x0 + (x1 - x0 - 0.04) * i / m;
            box(x, x + 0.04, y - 0.05, y + 1.01, z - 0.02, z + 0.02, kSeen);
        }
    };
    auto railZ = [&](Real x, Real y, Real z0, Real z1) {
        box(x - 0.02, x + 0.02, y, y + 1.05, z0, z1, kSolid);
        box(x - 0.02, x + 0.02, y + 1.01, y + 1.05, z0, z1, kSeen);
        if (full) box(x - 0.012, x + 0.012, y + 0.52, y + 0.55, z0, z1, kSeen);
    };
    const Real fe = E.flightEnd();
    for (std::size_t k = 1; k < E.levels.size(); ++k) {
        const Real y0 = E.levels[k - 1], y1 = E.levels[k], rise = y1 - y0, fs = E.flightStart(k);
        // the flight: treads (its risers solid), a stringer each side, a handrail each side
        const int n = std::max(1, static_cast<int>(std::ceil(rise / 0.20)));
        const Real tread = (fe - fs) / n;
        for (int i = k == 1 ? -4 : 0; i < n; ++i) {   // (from the yard: four more below the base, for a yard that lies lower)
            const Real top = y0 + rise * (i + 1) / n, xa = fs + tread * i, xb = xa + tread;
            box(xa - (full ? 0.02 : 0.0), xb, top - 0.035, top, E.zi1 + 0.03, E.zo1 - 0.03, full ? kSeen : 0);
            box(xa, xb, top - rise / n, top, E.zi1, E.zo1, kSolid);
        }
        const Real down = k == 1 ? 4 : 0, xs = fs - tread * down, ys = y0 - rise / n * down;
        sloped(xs, ys, fe, y1, -0.16, 0.2, E.zi1, E.zi1 + 0.03, kSeen);
        sloped(xs, ys, fe, y1, -0.16, 0.2, E.zo1 - 0.03, E.zo1, kSeen);
        sloped(fs, y0 + 0.95, fe, y1 + 0.95, 0, 0.04, E.zo1 - 0.03, E.zo1, kSeen | kSolid);
        sloped(fs, y0 + 0.95, fe, y1 + 0.95, 0, 0.04, E.zi1, E.zi1 + 0.03, kSeen | kSolid);
        if (full)
            for (int i = 1; i < 5; ++i) {   // the handrails' posts
                const Real x = fs + (fe - fs) * i / 5, y = y0 + rise * i / 5;
                for (Real z : {E.zi1, E.zo1 - 0.03}) box(x, x + 0.03, y, y + 0.96, z, z + 0.03, kSeen);
            }
        // the balcony: the strip along the wall, the head landing, and (a flight goes on up) the foot landing
        const bool more = k + 1 < E.levels.size();
        const Real footEnd = more ? E.flightStart(k + 1) : E.x0;
        grate(E.x0, E.x1, y1, E.zi0, E.zi1);
        grate(fe, E.x1, y1, E.zi1, E.zo1);
        if (more) {
            grate(E.x0, footEnd, y1, E.zi1, E.zo1);
            railX(E.x0, footEnd, y1, E.zo1 - 0.02);
        }
        railX(fe, E.x1, y1, E.zo1 - 0.02);
        railX(footEnd, fe, y1, E.zi1 - 0.02);                    // along the well the last flight came up
        railZ(E.x1 - 0.02, y1, E.zi0, E.zo1);
        railZ(E.x0 + 0.02, y1, E.zi0, more ? E.zo1 : E.zi1);
        if (full)
            for (Real x : {E.x0 + 0.1, (E.x0 + E.x1) * 0.5, E.x1 - 0.14}) {   // brackets back to the wall
                box(x, x + 0.04, y1 - 0.16, y1 - 0.10, 0.0, E.zi1, kSeen);
                box(x, x + 0.04, y1 - 0.75, y1 - 0.10, 0.0, 0.04, kSeen);
            }
    }
    if (vis) appendToPart(*vis, PartId::Metal, steel);
}

bool fireEscapeFits(const Poly2& plan, const BuildingParams& params) { return escapePlanOf(plan, params, 0).ok; }

bool fireEscapeTop(const Poly2& plan, const BuildingParams& params, Real baseY, Vec3& at, Vec2& out, Vec2& rise) {
    const EscapePlan E = escapePlanOf(plan, params, baseY);
    if (!E.ok) return false;
    // the foot end of the top balcony, by its end rail: clear of the head landing where the last flight arrives
    at = E.fr.at(E.mx(E.x0 + 0.45), E.levels.back());
    rise = Vec2(E.fr.h.x, E.fr.h.z) * (E.flip ? -1.0 : 1.0);
    out = Vec2(E.fr.n.x, E.fr.n.z);
    return true;
}

std::vector<ShopRoomRect> shopRoomsOf(const Poly2& planIn, const BuildingParams& params, Real baseY) {
    std::vector<ShopRoomRect> out;
    Poly2 plan = planIn;
    if (plan.size() < 3 || params.bigBox || params.campus) return out;
    ensureCCW(plan);
    const std::size_t entranceEdge = entranceEdgeFor(plan, params);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    if (storeys.empty() || (storeys.size() < 2 && !params.groundRetail)) return out;
    const CorePlan core = coreFor(plan, params, entranceEdge);
    const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdge, storeys);   // (a local: the run pointer below is into it)
    const StairRun* r0 = runLeaving(runs, 0);   // (as growInterior: one storey, no stair)
    const RoomPlan rp = shopRoomPlan(storeys[0].plan, params, entranceEdge, baseY + storeys[0].y0, storeys[0].h, core,
                                     r0 ? r0->il.well : Poly2{}, r0 ? r0->il.stairFoot : Vec2(1e30, 1e30));
    for (const Room& r : rp.rooms)
        if (r.kind == RoomKind::Shop) out.push_back({r.rect, r.style});
    return out;
}

// THE DOORS AND WINDOWS OF ONE STOREY'S OUTSIDE WALLS, for the furniture (room_plan.h WallOpening): from the same
// layout the facade and the inner wall are cut with -- the ground storey's modes as its collider gaps read them, the
// upper storeys' as the inner wall reads them (the pilaster-less copy), a curtain wall's glass above its spandrel the
// whole face along. Each span lies on the inner face, `inset` in from the plan edge, where a room's side is.
std::vector<WallOpening> storeyOpenings(const Poly2& splan, const BuildingParams& params, int storey, Real y0, Real h,
                                        std::size_t entranceEdge, const StairRun* on) {
    std::vector<WallOpening> out;
    if (mechanicalStorey(params, storey)) return out;
    const Real inset = interiorInset(params);
    BuildingParams upperP = params;
    upperP.pilasters = false;
    const FacadeMode upMode = params.solidFacade ? FacadeMode::Solid : FacadeMode::Residential;
    for (std::size_t e = 0; e < splan.size(); ++e) {
        const Face fr = storey == 0 ? groundFace(splan, params, e, y0, h, entranceEdge)
                                    : upperFace(splan, params.openDoorway ? on : nullptr, e, y0, h);
        if (fr.width < 1e-6) continue;
        auto at = [&](Real x) { const Vec3 p = fr.at(x, 0) + fr.n * -inset; return Vec2(p.x, p.z); };
        {   // A WIDE OPENING in a party wall (ADR-0180): the run is a doorway, floor to ceiling, kept clear
            Vec2 o0, o1;
            if (partyOpenAt(splan, params, e, storey, o0, o1)) {
                const Vec2 bl2(fr.bl.x, fr.bl.z), h2(fr.h.x, fr.h.z);
                out.push_back({at(dot(o0 - bl2, h2)), at(dot(o1 - bl2, h2)), 0, h, true});
            }
        }
        if (storey > 0 && partyEdge(splan, params, e, storey)) continue;
        if (storey > 0 && params.curtainWall) {
            out.push_back({at(0), at(fr.width), curtainStyleOf(params).spandrelH(h), h, false});
            continue;
        }
        const FacadeLayout L = storey == 0 ? facadeLayout(fr, groundModeFor(splan, params, e, entranceEdge), params)
                                           : facadeLayout(fr, upMode, upperP);
        for (const BayOpening& o : L.open) {
            if (!o.entrance && o.head - o.sill < 1e-3) continue;   // a blank bay: wall
            out.push_back({at(o.wx0), at(o.wx1), o.sill, o.head, o.entrance || o.balcony});
        }
    }
    // A VEHICLE-BAY front's ground floor is its bays (emitBayFront), not the facade layout's: each a door to keep clear
    if (storey == 0 && params.groundBays > 0) {
        Vec2 n(0, 0);
        const auto bays = vehicleBayDoors(splan, params, n);
        if (!bays.empty()) {
            const Vec2 on = bays.front().first;
            out.erase(std::remove_if(out.begin(), out.end(), [&](const WallOpening& o) {
                          return std::fabs(dot(o.a - on, n) + inset) < 0.3 && std::fabs(dot(o.b - on, n) + inset) < 0.3;
                      }), out.end());
            for (const auto& [a, b] : bays) out.push_back({a - n * inset, b - n * inset, 0, std::min(h - 0.8, Real(3.8)), true});
        }
    }
    return out;
}

Real interiorWallInset(const BuildingParams& p) { return interiorInset(p); }

StoreyRooms storeyRooms(const Poly2& plan, const BuildingParams& params, Real baseY,
                        const std::vector<StoreyPlan>& storeys, int ki, const CorePlan& core,
                        const std::vector<StairRun>& runs, std::size_t entranceEdge) {
    StoreyRooms sr;
    const int nS = static_cast<int>(storeys.size());
    if (ki < 0 || ki >= nS) return sr;
    if (mechanicalStorey(params, ki)) return sr;   // the plant room: no partitions
    const StoreyPlan& spk = storeys[static_cast<std::size_t>(ki)];
    RoomPlan& rp = sr.rp;
    // THE STAIR ON THIS STOREY (stairRuns): the well kept clear and the hall picked up at it, the flight's foot
    // kept clear, the stair's wall left blank. A TRANSFER STOREY -- one run arrives, the next leaves -- is an open
    // floor, the sky lobby between the stair that came up and the stair that goes on: no partition over either well.
    const StairRun* leave = runLeaving(runs, ki);
    const StairRun* arrive = runArriving(runs, ki);
    if (leave && arrive && leave != arrive) {
        // ...furnished as the building's LOUNGE: sofas along the glass, clear of both wells and off the stairs' walls
        std::vector<std::size_t> blank;
        if (arrive->sides == spk.plan.size()) blank.push_back(arrive->il.edge);
        if (leave->sides == spk.plan.size()) blank.push_back(leave->il.edge);
        sr.rp = transferLoungePlan(spk.plan, params, interiorInset(params), ki, {arrive->il.well, leave->il.well}, blank);
        return sr;
    }
    const StairRun* on = runOn(runs, ki);
    // A LINK STOREY (cells.h, ADR-0179): a bridge or a doorway to the next cell opens here, onto open floor -- the
    // sky lobby, furnished as the lounge, clear of this storey's stair and off its wall.
    // Each link doorway keeps the floor in front of it clear, 2.5 m in, as a well does: the lounge's strip along that
    // wall stopped at nothing, and the far tower's sofa stood in the doorway (the walker crossed the bridge and met
    // its back, 0.7 m in).
    if (const std::vector<LinkDoor> lds = ki >= 1 ? linkDoors(spk.plan, params, ki, 0) : std::vector<LinkDoor>{}; !lds.empty()) {
        std::vector<Poly2> wells;
        std::vector<std::size_t> blank;
        if (on && nS > 1) {
            wells.push_back(on->il.well);
            if (on->sides == spk.plan.size()) blank.push_back(on->il.edge);
        }
        for (const LinkDoor& ld : lds) wells.push_back({ld.a, ld.b, ld.b - ld.n * 2.5, ld.a - ld.n * 2.5});
        sr.rp = transferLoungePlan(spk.plan, params, interiorInset(params), ki, wells, blank);
        return sr;
    }
    const bool stair = on != nullptr && nS > 1;   // (one storey: no stair)
    const Poly2 well = stair ? on->il.well : Poly2{};
    const Vec2 foot = stair ? on->il.stairFoot : Vec2(1e30, 1e30);
    const std::size_t blankEdge = on && on->sides == spk.plan.size() ? on->il.edge : static_cast<std::size_t>(-1);
    // THE GROUND STOREY'S SHOPS (where the facade has them) take the ground floor; else the floor's plan.
    if (params.bigBox == 6 && ki <= 1) {
        const MallLevel ML = mallLevel(plan, params, ki);
        rp = ML.rp;
        if (ki == 1) sr.holes = ML.holes;
        if (ki == 0 && params.floors > 0) {   // (a one-level mall has no escalators and no lift)
            for (const MallLevel::Escalator& e : ML.escalators) sr.escalators.push_back({e.foot, e.dir, e.up});
            sr.escalatorRun = kEscalatorRun;
            sr.lift = true;
            sr.liftAt = ML.liftAt;
            sr.liftDir = ML.liftDir;
        }
    } else {
        rp = ki == 0 && params.bigBox ? bigBoxRoomPlan(spk.plan, params, entranceEdge)
           : ki == 0 && !params.campus && (!params.civicRooms || params.civicRooms == 17) ? shopRoomPlan(spk.plan, params, entranceEdge, baseY + spk.y0, spk.h, core,
                                    well, foot)
                     : RoomPlan{};
    }
    if (rp.rooms.empty())
        rp = roomPlan(spk.plan, params, core, blankEdge, interiorInset(params), ki, well, entranceEdge, foot,
                      storeyUseOf(plan, params, storeys, ki));
    return sr;
}

// BRICK COURSES on a wall's inside: level, at the wall texture's own scale, turning into the reveals.
static void brickUV(RenderMesh& m, const Face& fr) {
    const Real inv = 1.0 / surfaceWorldTileSize(RenderMaterial::Surface::Brick);
    for (Vertex& v : m.vertices) {
        const Vec3 d = v.position - fr.bl;
        const Real along = dot(d, fr.h), out = dot(d, fr.n);
        const bool jamb = std::fabs(dot(v.normal, fr.h)) > 0.7, flat = std::fabs(v.normal.y) > 0.7;
        v.u = static_cast<float>((jamb ? out : along) * inv);
        v.v = static_cast<float>((flat ? out : v.position.y) * inv);
        v.tangent = jamb ? fr.n : fr.h;
    }
}

// THE PARTS OF A PLAN LINE inside `room` and outside every hole: where a beam may run (distances along `d` from `o`).
static std::vector<std::pair<Real, Real>> lineRuns(const Vec2& o, const Vec2& d, const Poly2& room, const std::vector<Poly2>& holes) {
    std::vector<Real> cuts;
    auto cutBy = [&](const Poly2& pl) {
        for (std::size_t i = 0; i < pl.size(); ++i) {
            const Vec2 a = pl[i] - o, b = pl[(i + 1) % pl.size()] - o;
            const Real sa = cross(d, a), sb = cross(d, b);
            if ((sa > 0) == (sb > 0)) continue;
            cuts.push_back(dot(d, a) + (dot(d, b) - dot(d, a)) * sa / (sa - sb));
        }
    };
    cutBy(room);
    for (const Poly2& h : holes) cutBy(h);
    std::sort(cuts.begin(), cuts.end());
    std::vector<std::pair<Real, Real>> runs;
    for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
        if (cuts[i + 1] - cuts[i] < 0.15) continue;
        const Vec2 mid = o + d * ((cuts[i] + cuts[i + 1]) * 0.5);
        bool in = pointInPolygon(room, mid);
        for (const Poly2& h : holes) in = in && !pointInPolygon(h, mid);
        if (in) runs.push_back({cuts[i], cuts[i + 1]});
    }
    return runs;
}

// THE FRAME'S LINES on one storey's plan: its long axis, its rows of posts and the bays along them.
struct KitGrid {
    Vec2 u, v, c;     // along the rows, across them, the middle
    Real hu = 0, hv = 0;
    int rows = 1, bays = 1;
    Vec2 rowStart(int r) const { return c + v * (-hv + 2 * hv * r / (rows + 1)); }   // rows 1..rows
};
static KitGrid kitGrid(const FacadeKit& kit, const BuildingParams& p, const Poly2& plan) {
    const OBB2 ob = orientedBoundingBox(plan);
    const int lng = ob.half[0] >= ob.half[1] ? 0 : 1;
    KitGrid g;
    g.u = ob.axis[lng];
    g.v = Vec2(-g.u.y, g.u.x);
    g.hu = ob.half[lng];
    g.hv = ob.half[1 - lng];
    g.c = ob.center;
    g.rows = std::max(1, static_cast<int>(std::ceil(2 * g.hv / kit.rowMax)) - 1);
    g.bays = std::max(1, static_cast<int>(std::lround(2 * g.hu / p.bayWidth)));
    return g;
}

// WHERE THE FRAME'S POSTS STAND on a storey: on the facade's bay lines along each row, clear of the shafts and the
// doorways. Worked out once, before the storey is furnished (RoomPlan::posts), and drawn from the same list.
static std::vector<Vec2> kitPosts(const FacadeKit& kit, const BuildingParams& p, const Poly2& plan, const std::vector<Poly2>& shafts,
                                  const std::vector<Doorway>& doors, Real floor) {
    constexpr Real kShaftClear = 1.0, kDoorClear = 0.95;   // (a lift's door and a stair's need the floor before them)
    std::vector<Vec2> posts;
    if (kit.joist <= 0 || kit.post.empty()) return posts;
    const Poly2 room = offsetPolygonEdges(plan, std::vector<Real>(plan.size(), -interiorInset(p)));
    if (room.size() < 3) return posts;
    std::vector<Poly2> keep;
    for (const Poly2& s : shafts) keep.push_back(offsetPlan(s, -kShaftClear));
    const KitGrid g = kitGrid(kit, p, plan);
    for (int r = 1; r <= g.rows; ++r)
        for (int k = 1; k < g.bays; ++k) {
            const Vec2 at = g.rowStart(r) + g.u * (-g.hu + 2 * g.hu * k / g.bays);
            bool clear = pointInPolygon(room, at);
            for (const Poly2& s : keep) clear = clear && !pointInPolygon(s, at);
            for (const Doorway& d : doors)
                clear = clear && (std::fabs(d.at.y - floor) > 1.0 || (Vec2(d.at.x, d.at.z) - at).length() > kDoorClear);
            if (clear) posts.push_back(at);
        }
    return posts;
}

// THE TIMBER FRAME of one storey (facade_kit.h): its posts, a girder along each row of them, the joists across over
// those, all under the boards at `ceiling`. The grammar places; the kit's post and beam are the pieces.
static void emitKitFrame(BuildingMesh& out, RenderMesh* collider, const FacadeKit& kit, const BuildingParams& p, const Poly2& plan,
                         const std::vector<Poly2>& shafts, const std::vector<Vec2>& posts, Real floor, Real ceiling) {
    if (kit.joist <= 0 || kit.beam.empty()) return;
    const Poly2 room = offsetPolygonEdges(plan, std::vector<Real>(plan.size(), -interiorInset(p)));
    if (room.size() < 3) return;
    const KitGrid g = kitGrid(kit, p, plan);
    std::vector<Poly2> keep;
    for (const Poly2& s : shafts) keep.push_back(offsetPlan(s, -0.16));   // (the shaft's own walls)
    auto mm = [](Real x) { return std::round(x * 1000.0) / 1000.0; };
    const nlohmann::json col = {kit.timberColor.x, kit.timberColor.y, kit.timberColor.z};
    auto beam = [&](const Vec2& a, const Vec2& d, Real len, Real w, Real h, Real top, const char* kind) {
        const KitFrame f{Vec3(a.x, top, a.y), Vec3(d.x, 0, d.y), Vec3(0, 1, 0), cross(Vec3(d.x, 0, d.y), Vec3(0, 1, 0))};
        appendKitPiece(out, kit.beam, {{"len", mm(len)}, {"w", w}, {"h", h}, {"kind", kind}, {"color", col}}, f, true);
    };
    const Real girderTop = ceiling - kit.joistH;
    const int nj = static_cast<int>(2 * g.hu / kit.joist);
    for (int i = 0; i <= nj; ++i) {
        const Vec2 o = g.c + g.u * ((i - nj * 0.5) * kit.joist);
        for (const auto& [a, b] : lineRuns(o, g.v, room, keep)) beam(o + g.v * a, g.v, b - a, kit.joistW, kit.joistH, ceiling, "joist");
    }
    for (int r = 1; r <= g.rows; ++r) {
        const Vec2 o = g.rowStart(r);
        for (const auto& [a, b] : lineRuns(o, g.u, room, keep)) beam(o + g.u * a, g.u, b - a, kit.girderW, kit.girderH, girderTop, "girder");
    }
    const Real h = girderTop - kit.girderH - floor;
    for (const Vec2& at : posts) {
        const KitFrame f{Vec3(at.x, floor, at.y), Vec3(g.u.x, 0, g.u.y), Vec3(0, 1, 0), cross(Vec3(g.u.x, 0, g.u.y), Vec3(0, 1, 0))};
        appendKitPiece(out, kit.post, {{"h", mm(h)}, {"w", kit.postW}, {"girder", kit.girderW}, {"color", col}}, f, true);
        if (collider)
            MeshBuilder::emitBox(*collider, Scope::standing(at, floor, g.u, Vec3(kit.postW, h, kit.postW)).frame(), kit.timberColor);
    }
}

BuildingMesh growInterior(const Poly2& planIn, const BuildingParams& params,
                          Real baseY, RenderMesh* colliderOut, int k0, int k1, bool furnitureSolid) {
    BuildingMesh out;
    // (the fire escape's treads and landings are the FireEscapeSystem's collider now, round the player whether the interior
    // is resident or not -- fireEscapeCollider; Glenn, 2026-10-13: "The fire escape stairwells aren't walkable")
    Poly2 plan = planIn;
    if (plan.size() < 3) return out;
    ensureCCW(plan);
    const std::size_t entranceEdge = entranceEdgeFor(plan, params);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdge, storeys);
    // no storeys above ground -- but a BIG BOX is its one tall storey, and that is the store; and a one-storey row of
    // SHOPS is its shops (single-storey shop buildings streamed empty: 56 of 377 on the island)
    const bool shopsOnly = storeys.size() == 1 && params.groundRetail && !params.campus;
    // ...and a one-storey CIVIC HALL is its hall: a church's nave, a cinema, a market hall (room_plan.cpp hallPlan)
    const bool hallOnly = storeys.size() == 1 && (params.civicRooms == 7 || params.civicRooms == 8 || params.civicRooms == 14 ||
                                                  params.civicRooms == kGarageCivicRooms);   // (and a house's garage)
    // ...and a one-storey HOUSE is the whole home (a bungalow, a ranch house)
    const bool homeOnly = storeys.size() == 1 && params.residential && !params.groundRetail;
    if (storeys.size() < 2 && !params.bigBox && !shopsOnly && !hallOnly && !homeOnly) return out;
    // The core (M5) and the storey window [kA, kB).
    const CorePlan core = coreFor(plan, params, entranceEdge);
    const int nS = static_cast<int>(storeys.size());
    const int kA = std::max(0, std::min(k0, nS));
    const int kB = k1 < 0 ? nS : std::max(kA, std::min(k1, nS));
    const Vec3 icol = materialFor(PartId::Interior, params.wallColor).albedo;
    const Real floorTone =
        0.85 + 0.45 * (((params.seed >> 4) & 0xffu) / 255.0);
    const Vec3 wcol = floorFinishFor(params).albedo * floorTone;
    RenderMesh mesh;   // DRYWALL: slab undersides (= ceilings)
    RenderMesh floorMesh;   // WOOD: slab tops, treads, risers, railings
    // One grain direction for the whole building (the ground plan's longest
    // edge), so the boards line up storey over storey.
    Vec2 grainD, grainP;
    plankFrame(plan, grainD, grainP);
    const Real grainTile =
        surfaceWorldTileSize(RenderMaterial::Surface::WoodSiding);
    const Vec2 grainOrigin = plan[0];
    // the boards along the grain, at the wood's tile size, on what was emitted from vertex `from` on
    auto grainUV = [&](std::size_t from) {
        MeshBuilder::projectUV(floorMesh, from, Vec3(grainOrigin.x, 0, grainOrigin.y), Vec3(grainD.x, 0, grainD.y) * (1.0 / grainTile),
                               Vec3(grainP.x, 0, grainP.y) * (1.0 / grainTile));
    };

    // A KIT'S CEILING is the boards of the floor above, laid with the floor's own grain (facade_kits.lua plank_ceiling)
    const FacadeKit* kit = facadeKit(params.facadeKit);
    RenderMesh plankMesh;
    auto plankUnderside = [&](const Poly2& pl, const std::vector<Poly2>& holes, Real yLow, Real yHigh) {
        MeshBuilder::emitPlanPrism(plankMesh, pl, holes, yLow, yHigh, kit->plankColor, kFaceBottom);
    };

    // --- floor slabs (top + underside; the underside IS the ceiling of the
    // storey below; the top storey's ceiling is the roof slab's underside,
    // which the exterior grow always emits) ------------------------------
    for (int ki = std::max(1, kA); ki < kB; ++ki) {
        const std::size_t k = static_cast<std::size_t>(ki);
        std::vector<Poly2> holes;
        if (core.valid) holes = coreSlabHoles(core);   // the shafts' own walls dress these rims
        else if (const StairRun* ar = runArriving(runs, static_cast<int>(k)))
            holes.push_back(ar->il.well);   // the run climbing into this storey
        if (params.bigBox == 6 && k == 1) holes = mallLevel(plan, params, 1).holes;   // the atria
        const Real yTop = baseY + storeys[k].y0 + 0.05;
        // The hole's CUT EDGE: without a skirt the slab is two horizontal
        // faces with an open 0.25 m rim between them — from below, the top
        // face's backface shows through it (the facing view's residual red
        // line along the stairwell). Double-sided vertical quads close it.
        const Real yb = yTop - 0.25;
        if (!core.valid)
            for (const Poly2& hole : holes) {   // both faces
                MeshBuilder::emitSkirt(mesh, hole, yTop, [yb](const Vec2&, const Vec2&) { return Vec2(yb, yb); }, icol, true);
                MeshBuilder::emitSkirt(mesh, hole, yTop, [yb](const Vec2&, const Vec2&) { return Vec2(yb, yb); }, icol);
            }
        const std::size_t w0 = floorMesh.vertices.size();
        // (drawn a little inside the wall: at the plan's own edge its rim showed through the facade's joints)
        const Real back = params.curtainWall ? kCurtainGlassIn + 0.01 : Real(0.06);
        Poly2 deck = offsetPolygonEdges(storeys[k].plan, std::vector<Real>(storeys[k].plan.size(), -back));
        if (deck.size() != storeys[k].plan.size()) deck = storeys[k].plan;
        MeshBuilder::emitPlanPrism(floorMesh, deck, holes, yb, yTop, wcol, kFaceTop);
        grainUV(w0);
        if (kit != nullptr && kit->plankCeiling && k >= 2) plankUnderside(deck, holes, yb, yTop);   // (storey 1's underside is the shops' ceiling)
        else MeshBuilder::emitPlanPrism(mesh, deck, holes, yb, yTop, icol, kFaceBottom);
        if (colliderOut) MeshBuilder::emitPlanPrism(*colliderOut, storeys[k].plan, holes, yb, yTop, icol, kFaceTop);
    }

    // The wood normal-map's groove direction follows TANGENTS, and emitTriUV
    // derives one from each triangle's first edge — arbitrary after ear
    // clipping (device: "the wood grain was oriented differently"). Pin every
    // slab tangent to the grain frame. (Stairs and railing are emitted after
    // this line and keep their own along-the-run tangents.)
    {
        const Vec3 grainT(grainD.x, 0, grainD.y);
        for (Vertex& v : floorMesh.vertices) v.tangent = grainT;
    }

    // --- top-floor ceiling: the top storey looked up at the roof slab's
    // dark underside (device report). A drywall ceiling closes it, with
    // the well hole only if the stair reaches this storey (it never does:
    // stairTop is the last storey's FLOOR -- so no hole).
    if (kB == nS) {
        const StoreyPlan& topSp = storeys.back();
        const Real cy2 = baseY + topSp.y0 + topSp.h - 0.25;
        // ...except where the core's stairs rise through it to the roof (the roof exit, core_plan.h).
        const std::vector<Poly2> topHoles =
            (core.valid && coreReachesRoof(params)) ? coreRoofHoles(core) : std::vector<Poly2>{};
        if (kit != nullptr && kit->plankCeiling) plankUnderside(topSp.plan, topHoles, cy2, cy2 + 0.25);
        else MeshBuilder::emitPlanPrism(mesh, topSp.plan, topHoles, cy2, cy2 + 0.25, icol, kFaceBottom);
    }

    // --- inner-wall COLLIDERS (all storeys, ground included): planes at
    // the inset so a player can never stand inside the visible wall band
    // (device: "I can sometimes slip in between walls" -- the skins were
    // visual-only, so the capsule sank into them against the exterior
    // prism plane). The ground entrance edge keeps a gap at the door bay; every storey keeps one where a wall cut
    // opens the facade -- a sky bridge's link doorway, a wide opening into the next cell (ADR-0179/0180; Glenn,
    // 2026-10-21: "I'm standing in front of a skybridge and I can't cross it!" -- the plane stood 0.55 m inside the
    // bridge's door).
    if (colliderOut) {
        const Real inset = interiorInset(params);
        std::vector<WallCut> cuts = wallCuts(plan, params, baseY);
        for (const BalconyDoor& bd : balconyDoors(plan, params, baseY)) cuts.push_back(bd.cut());
        for (int ki = kA; ki < kB; ++ki) {
            const std::size_t k = static_cast<std::size_t>(ki);
            const StoreyPlan& spk = storeys[k];
            const Real wy0 = baseY + spk.y0;
            // The inset polygon: consecutive inset planes meet at its corners,
            // so the collider closes the corner slot the visible skins close.
            const Poly2 innerPlan = offsetPolygonEdges(spk.plan, std::vector<Real>(spk.plan.size(), -inset));
            for (std::size_t e = 0; e < spk.plan.size(); ++e) {
                const Face fr = Face::ofEdge(spk.plan, e, wy0, spk.h);
                // The ground storey keeps a gap at EVERY door on the edge: the entrance and the shops' doors.
                std::vector<std::pair<Real, Real>> gaps;
                if (k == 0 && params.walkableGround) {
                    const FacadeLayout L = facadeLayout(fr, groundModeFor(spk.plan, params, e, entranceEdge), params);
                    for (const BayOpening& o : L.open)
                        if (o.entrance) gaps.push_back({o.wx0, o.wx1});
                }
                {   // the wall cuts on this edge (found by the line, not the index) that this storey's height meets
                    const Vec2 bl2(fr.bl.x, fr.bl.z), h2(fr.h.x, fr.h.z), n2(fr.n.x, fr.n.z);
                    for (const WallCut& c : cuts) {
                        if (c.y1 <= wy0 + 0.05 || c.y0 >= wy0 + spk.h - 0.05) continue;
                        if (std::fabs(dot(c.a - bl2, n2)) > 0.3 || std::fabs(dot(c.b - bl2, n2)) > 0.3) continue;
                        Real x0 = dot(c.a - bl2, h2), x1 = dot(c.b - bl2, h2);
                        if (x0 > x1) std::swap(x0, x1);
                        x0 = std::max(Real(0), x0);
                        x1 = std::min(fr.width, x1);
                        if (x1 - x0 > 0.3) gaps.push_back({x0, x1});
                    }
                    std::sort(gaps.begin(), gaps.end());
                }
                const Vec3 off = fr.n * -inset;
                // Along the INSET edge (mitred ends), parametrised by the
                // facade's own x so the entrance gap maps unchanged.
                Vec3 ia = fr.at(0, 0) + off, ib = fr.at(fr.width, 0) + off;
                if (innerPlan.size() == spk.plan.size()) {
                    const Vec2 a2 = innerPlan[e], b2 = innerPlan[(e + 1) % innerPlan.size()];
                    ia = Vec3(a2.x, wy0, a2.y);
                    ib = Vec3(b2.x, wy0, b2.y);
                }
                const Vec3 ih = fr.width > 1e-6 ? (ib - ia) * (1.0 / fr.width) : Vec3(0, 0, 0);
                auto wallQuad = [&](Real a0, Real a1) {
                    if (a1 - a0 < 0.05) return;
                    // The ends run to the mitre; an interior span keeps its x.
                    const Vec3 A = a0 <= 0.0 ? ia : fr.at(a0, 0) + off;
                    const Vec3 B = a1 >= fr.width ? ib : fr.at(a1, 0) + off;
                    const Vec3 up(0, fr.height, 0);
                    MeshBuilder::emitQuad(*colliderOut, A, B, B + up, A + up, fr.n * -1.0, icol);
                    (void)ih;
                };
                Real at = 0;
                for (const auto& [g0, g1] : gaps) { wallQuad(at, g0); at = std::max(at, g1); }
                wallQuad(at, fr.width);
            }
        }
    }

    // --- inner walls per storey (same layout truth as the facade) --------
    // The exterior lays its upper storeys out with a copy of the params that
    // drops the pilasters (growPlanBuilding's `upper`): the layout must see
    // the SAME params or its bays shift against the facade's (Glenn's third
    // walk, 2026-09-15: "the interior was not using the same windows").
    const FacadeMode upMode =
        params.solidFacade ? FacadeMode::Solid : FacadeMode::Residential;
    BuildingParams upperP = params;
    upperP.pilasters = false;
    for (int ki = std::max(1, kA); ki < kB; ++ki) {
        const std::size_t k = static_cast<std::size_t>(ki);
        const StoreyPlan& spk = storeys[k];
        // the ceiling's outline where the storey above continues the tier turned or scaled (the glass is ruled
        // to it outside, so the inside leans with it)
        const Poly2* ceilingIn = nullptr;
        if (params.curtainWall && k + 1 < storeys.size() && storeys[k + 1].tier == spk.tier && storeys[k + 1].plan.size() == spk.plan.size() &&
            !samePlan(storeys[k + 1].plan, spk.plan))
            ceilingIn = &storeys[k + 1].plan;
        for (std::size_t e = 0; e < spk.plan.size(); ++e) {
            const Face fr = ceilingIn ? Face::ofEdgeRuled(spk.plan, *ceilingIn, e, baseY + spk.y0, spk.h)
                                          : upperFace(spk.plan, params.openDoorway ? runOn(runs, ki) : nullptr, e, baseY + spk.y0, spk.h);
            if (partyEdge(spk.plan, params, e, static_cast<int>(k))) {   // the party wall: painted plaster, no windows
                emitInsetSkin(out, spk.plan, e, baseY + spk.y0, spk.h,
                              interiorInset(params), interiorPaintFor(params), false);
                continue;
            }
            if (mechanicalStorey(params, ki)) {
                // The plant room: a closed painted wall behind the louvres.
                emitInsetSkin(out, spk.plan, e, baseY + spk.y0, spk.h,
                              interiorInset(params), interiorPaintFor(params) * 0.8, false);
                continue;
            }
            if (params.curtainWall) {
                // The inside of a curtain wall is GLASS above a spandrel band:
                // the pane part, which the interior system draws clear, so a
                // floor looks out over the city; the band is painted.
                // The band is the exterior's spandrel (emitCurtainWallRect:
                // min(0.9, 0.30 fh)), and the grid inside mirrors its bays.
                // DRAWN AGAINST THE OUTER GLASS (Glenn, 2026-09-30: "in the skyscrapers with the steel frames the
                // interior and exterior don't really match up, it feels like there's a gap between the two"): the
                // inner skin sat at the 0.55 m clipping inset, 0.45 m behind the curtain's glass (0.10 in), so a
                // cavity and a second, offset mullion grid showed between. It is drawn 2 cm behind the glass now;
                // the COLLIDER planes keep the 0.55 m inset, so the camera still cannot reach it.
                const Real skin = kCurtainGlassIn + 0.02;
                const CurtainStyle ics = curtainStyleOf(params);
                const Real band = ics.spandrelH(spk.h);
                if (ceilingIn) {
                    emitInsetSkinRuled(out, spk.plan, *ceilingIn, e, baseY + spk.y0, spk.h, 0, band, skin, interiorPaintFor(params));
                    emitInsetSkinRuled(out, spk.plan, *ceilingIn, e, baseY + spk.y0, spk.h, band, spk.h, skin, Vec3(1, 1, 1), PartId::Glass);
                } else {
                    emitInsetSkin(out, spk.plan, e, baseY + spk.y0, band,
                                  skin, interiorPaintFor(params), false);
                    emitInsetSkin(out, spk.plan, e, baseY + spk.y0 + band, spk.h - band,
                                  skin, Vec3(1, 1, 1), false, PartId::Glass);
                }
                emitInnerCurtainGrid(out, fr, skin, band, ics);
            } else {
                const bool brick = kit != nullptr && kit->brickInside;
                BuildingMesh own;   // (a kit's bare brick wall is re-parted: gathered apart first)
                emitInnerWallRect(brick ? own : out, fr, facadeLayout(fr, upMode, upperP),
                                  interiorInset(params), params.wallColor,
                                  spk.plan, brick ? kit->insideColor : interiorPaintFor(params), params.curtainWall, false,
                                  params.windowInset);
                for (RenderMesh& part : own.parts) {
                    const PartId id = static_cast<PartId>(part.materialIndex);
                    if (id == PartId::Interior) brickUV(part, fr);
                    appendToPart(out, id == PartId::Interior ? PartId::Brick : id, part);
                }
            }
        }
    }

    // --- the stair (riser <= 0.18, run 0.28, inside the well) ------------
    // The stair's own mesh and tint: stairFinishFor is an independent
    // axis (device ask), so treads/risers/soffit/stringers/railing land in
    // the STAIR finish's part and carry its albedo.
    RenderMesh stairMesh;
    const Vec3 scol = stairFinishFor(params).albedo * floorTone;
    // RUN BY RUN (stairRuns): each run's flights between its storeys, the next run's from where the last arrived.
    for (const StairRun& stairRun : runs) {
    const InteriorLayout& il = stairRun.il;
    const Vec2 u = il.stairDir;
    auto flight = [&](const Vec2& foot, const Vec2& dir, Real y0f, Real rise,
                      int nR) {
        const Vec2 perp(-dir.y, dir.x);
        const Real riser = rise / nR;
        const Real half = il.width * 0.5;
        for (int j = 0; j < nR; ++j) {
            const Real yT = y0f + riser * (j + 1);
            const Vec2 t0 = foot + dir * (il.tread * j);
            const Vec2 t1 = foot + dir * (il.tread * (j + 1));
            const Vec3 A(t0.x - perp.x * half, yT, t0.y - perp.y * half);
            const Vec3 B(t0.x + perp.x * half, yT, t0.y + perp.y * half);
            const Vec3 C(t1.x + perp.x * half, yT, t1.y + perp.y * half);
            const Vec3 D(t1.x - perp.x * half, yT, t1.y - perp.y * half);
            const Vec3 A0(A.x, yT - riser, A.z), B0(B.x, yT - riser, B.z);
            const float uw = static_cast<float>(il.width / grainTile);
            const float vj0 = static_cast<float>((0.28 * j) / grainTile);
            const float vj1 = static_cast<float>((0.28 * (j + 1)) / grainTile);
            MeshBuilder::emitQuadUV(stairMesh, A, B, C, D, Vec3(0, 1, 0),
                                    scol, 0, vj0, uw, vj0, uw, vj1, 0, vj1);
            MeshBuilder::emitQuadUV(stairMesh, A0, B0, B, A,
                                    Vec3(-dir.x, 0, -dir.y), scol, 0, vj1, uw,
                                    vj1, uw, vj0, 0, vj0);
            if (colliderOut) {
                MeshBuilder::emitQuad(*colliderOut, A, B, C, D, Vec3(0, 1, 0), icol);
                MeshBuilder::emitQuad(*colliderOut, A0, B0, B, A,
                         Vec3(-dir.x, 0, -dir.y), icol);
            }
        }
        // Railing: a slim BOX, not a paper plane (device: "the stairwell
        // wall ... should have some thickness") — two faces 8 cm apart and
        // a top cap, 0.1..1.1 above the slope line, on the open (+perp)
        // side.
        const Vec2 oA = foot + perp * (half + 0.04);
        const Vec2 oB = foot + dir * (il.tread * nR) + perp * (half + 0.04);
        const Vec2 iA = foot + perp * (half - 0.04);
        const Vec2 iB = foot + dir * (il.tread * nR) + perp * (half - 0.04);
        const float ru =
            static_cast<float>((il.tread * nR) / grainTile);   // along the slope
        const float rv = static_cast<float>(1.0 / grainTile);
        // VERTICAL planks on the stairwell wall (device style call) — the
        // corner order makes the tangent vertical; u spans the height, v
        // runs along the slope.
        const float hu = static_cast<float>(1.0 / grainTile);
        auto railFace = [&](const Vec2& a2, const Vec2& b2, const Vec2& n2) {
            const Vec3 A(a2.x, y0f + 0.1, a2.y);
            const Vec3 B(b2.x, y0f + rise + 0.1, b2.y);
            const Vec3 C(b2.x, y0f + rise + 1.1, b2.y);
            const Vec3 D(a2.x, y0f + 1.1, a2.y);
            MeshBuilder::emitQuadUV(stairMesh, A, D, C, B,
                                    Vec3(n2.x, 0, n2.y), scol, 0, 0, hu, 0,
                                    hu, ru, 0, ru);
        };
        railFace(oA, oB, perp);
        railFace(iA, iB, perp * -1.0);
        {   // top cap ...
            const Real runL = 0.28 * nR;
            const Vec3 slopeUp = normalize(
                Vec3(-dir.x * rise, runL, -dir.y * rise));   // true cap normal
            const Vec3 A(iA.x, y0f + 1.1, iA.y), B(oA.x, y0f + 1.1, oA.y);
            const Vec3 C(oB.x, y0f + rise + 1.1, oB.y);
            const Vec3 D(iB.x, y0f + rise + 1.1, iB.y);
            MeshBuilder::emitQuadUV(stairMesh, A, B, C, D, slopeUp,
                                    scol, 0, 0, 0.08f, 0, 0.08f, ru, 0, ru);
            // ...and the BOTTOM cap: without it, from under the slope the
            // top cap's backface showed through the open underside — the
            // "normals are flipped on the stairwell wall" report (the
            // facing debug view drew a red line along the rail's top edge).
            const Vec3 A0(iA.x, y0f + 0.1, iA.y), B0(oA.x, y0f + 0.1, oA.y);
            const Vec3 C0(oB.x, y0f + rise + 0.1, oB.y);
            const Vec3 D0(iB.x, y0f + rise + 0.1, iB.y);
            MeshBuilder::emitQuadUV(stairMesh, A0, B0, C0, D0, slopeUp * -1.0,
                                    scol, 0, 0, 0.08f, 0, 0.08f, ru, 0, ru);
            // ...and the two END caps (the facing re-check still showed a
            // red streak at the head end: the top cap's backface through
            // the open end). Normals along ±dir.
            const Vec3 dn(dir.x, 0, dir.y);
            MeshBuilder::emitQuadUV(stairMesh, A0, B0, B, A, dn * -1.0, scol,
                                    0, 0, 0.08f, 0, 0.08f, 0.04f, 0, 0.04f);
            MeshBuilder::emitQuadUV(stairMesh, D0, C0, C, D, dn, scol, 0, 0,
                                    0.08f, 0, 0.08f, 0.04f, 0, 0.04f);
        }
        if (colliderOut) {
            const Vec3 A(oA.x, y0f + 0.1, oA.y);
            const Vec3 B(oB.x, y0f + rise + 0.1, oB.y);
            const Vec3 C(oB.x, y0f + rise + 1.1, oB.y);
            const Vec3 D(oA.x, y0f + 1.1, oA.y);
            MeshBuilder::emitQuad(*colliderOut, A, B, C, D, Vec3(perp.x, 0, perp.y), icol);
        }
    };
    // UNIFORM flights: every storey's flight uses the ground flight's riser
    // count and run — upper risers just get shallower — so all flights share
    // one XZ footprint, one arrival x, and the single well hole. Mixed runs
    // measured as a trap: the shorter flight's head hit the slab before the
    // shared hole began, and its top opened onto the hole's mid-air.
    const int nR =
        std::max(3, static_cast<int>(std::lround(il.run / il.tread)) + 1);
    for (int k = std::max(kA, stairRun.k0); k < std::min(stairRun.k1, kB); ++k) {
        const Real yk = baseY + storeys[static_cast<std::size_t>(k)].y0 + 0.05;
        const Real rise = storeys[static_cast<std::size_t>(k) + 1].y0 -
                          storeys[static_cast<std::size_t>(k)].y0;
        flight(il.stairFoot, u, yk, rise, nR);
        // SOFFIT: a sloped plane under the flight (foot base to the top
        // tread's underside), facing down — closes the sawtooth so tread
        // backfaces never show from beneath. Visual only; the treads stay
        // the collider truth. STRINGERS: sloped side bands from the soffit
        // line to just above the nosing line, closing the sawtooth's open
        // sides so the flight has real depth (device: "the floors also
        // don't have dimension").
        {
            const Vec2 perp(-u.y, u.x);
            const Real half = il.width * 0.5;
            const Real runLen = il.tread * nR;
            const Real riser = rise / nR;
            const Vec2 f0 = il.stairFoot;
            const Vec2 f1 = il.stairFoot + u * runLen;
            const float su =
                static_cast<float>(runLen / grainTile);
            const float sv = static_cast<float>(il.width / grainTile);
            const Vec3 A(f0.x - perp.x * half, yk, f0.y - perp.y * half);
            const Vec3 B(f0.x + perp.x * half, yk, f0.y + perp.y * half);
            const Vec3 C(f1.x + perp.x * half, yk + rise - riser,
                         f1.y + perp.y * half);
            const Vec3 D(f1.x - perp.x * half, yk + rise - riser,
                         f1.y - perp.y * half);
            const Vec3 soffitN = normalize(
                Vec3(u.x * (rise - riser), -runLen, u.y * (rise - riser)));
            MeshBuilder::emitQuadUV(stairMesh, A, B, C, D, soffitN,
                                    scol, 0, 0, sv, 0, sv, su, 0, su);
            const Real bandH = riser + 0.04;
            const float bu = static_cast<float>(bandH / grainTile);
            auto stringer = [&](const Vec2& side, const Vec2& n2) {
                const Vec3 SA(f0.x + side.x, yk, f0.y + side.y);
                const Vec3 SB(f1.x + side.x, yk + rise - riser,
                              f1.y + side.y);
                const Vec3 SC(f1.x + side.x, yk + rise - riser + bandH,
                              f1.y + side.y);
                const Vec3 SD(f0.x + side.x, yk + bandH, f0.y + side.y);
                MeshBuilder::emitQuadUV(stairMesh, SA, SD, SC, SB,
                                        Vec3(n2.x, 0, n2.y), scol, 0, 0, bu,
                                        0, bu, su, 0, su);
                // ...and its inside: the board stands proud of the treads, and a climber looks down on that face
                MeshBuilder::emitQuadUV(stairMesh, SA, SD, SC, SB,
                                        Vec3(-n2.x, 0, -n2.y), scol, 0, 0, bu,
                                        0, bu, su, 0, su);
            };
            stringer(perp * half, perp);
            stringer(perp * -half, perp * -1.0);
        }
    }
    }   // (the runs)

    // --- ROOMS (M7): a ring of rooms along the outside walls of every
    // storey above the lobby — offices behind a curtain wall, apartments
    // behind masonry (room_plan.h) — with or without a core.
    // From kA, not from storey 1: a house's GROUND floor is living space,
    // and the ring pass returns nothing for a lobby anyway.
    std::vector<std::vector<Vec2>> framePosts(storeys.size());   // a kit's posts, by storey
    auto kitShafts = [&](int ki) {                               // what no beam or post may stand in
        std::vector<Poly2> shafts;
        if (core.valid) shafts = coreSlabHoles(core);
        else if (const StairRun* ar = runArriving(runs, ki)) shafts.push_back(ar->il.well);
        return shafts;
    };
    for (int ki = kA; ki < kB; ++ki) {
        const StoreyPlan& spk = storeys[static_cast<std::size_t>(ki)];
        if (mechanicalStorey(params, ki)) continue;   // the plant room: no partitions
        // The storey's rooms -- the one plan the SPACE GRAPH reads too (storeyRooms; space_graph.h, issue #105).
        RoomPlan rp = storeyRooms(plan, params, baseY, storeys, ki, core, runs, entranceEdge).rp;
        // (RT_FURNITURE_BLIND_OPENINGS=1: the A/B -- furnished as before the outside doors and windows were known)
        static const bool blindOpenings = std::getenv("RT_FURNITURE_BLIND_OPENINGS") != nullptr;
        if (!blindOpenings) rp.openings = storeyOpenings(spk.plan, params, ki, baseY + spk.y0, spk.h, entranceEdge, runOn(runs, ki));
        if (std::getenv("RT_ROOMS_DEBUG")) {   // what this storey was laid as: its rooms by kind
            std::map<std::string, int> kinds;
            for (const Room& room : rp.rooms) ++kinds[cellUseName(room.kind)];
            std::string line;
            for (const std::pair<const std::string, int>& kn : kinds) line += " " + std::to_string(kn.second) + " " + kn.first + ",";
            std::fprintf(stderr, "[rooms] civic %d storey %d: %zu rooms:%s %zu walls\n", params.civicRooms, ki, rp.rooms.size(), line.c_str(), rp.walls.size());
        }
        if (rp.walls.empty() && rp.rooms.empty()) continue;   // (rooms without walls -- an open office's zones -- are furnished)
        paintFinishedRooms(rp);   // (a room's own fit-out: its sides' paint, floor_zones.h RoomFinish)
        RoomMeshes rm;
        emitRooms(rm, colliderOut, rp, baseY + spk.y0, spk.h, interiorPaintFor(params));
        emitRoomFinishes(rm.drywall, rp, spk.plan, interiorInset(params), baseY + spk.y0, spk.h, ki == 0);
        for (const RoomWall& w : rp.walls) {   // (each doorway those walls were cut with, for a door to stand in)
            const Real L = (w.b - w.a).length();
            if (!wallHasDoorway(w.doorAt, L)) continue;
            const Vec2 d = (w.b - w.a) * (Real(1) / L), p = w.a + d * doorwayCentre(w.doorAt, L);
            out.doorways.push_back(Doorway{Vec3(p.x, baseY + spk.y0 + 0.05, p.y), d, kRoomDoorW, kRoomDoorH - Real(0.05), w.glass});
        }
        // A SHOP'S FLOOR AND CEILING in its trade's finish (a checker where it is tiled), just proud of the slab's.
        // (A mall's upper level too: its slab top is the floor there; its concourse is the slab's own marble, holed.)
        if (ki == 0 || (params.bigBox == 6 && ki == 1)) {
            const Real fy = ki == 0 ? baseY + spk.y0 + 0.078   // (the lobby floor the exterior lays is 7 cm up)
                                    : baseY + spk.y0 + 0.05 + 0.008;
            const Real cy = baseY + spk.y0 + spk.h - 0.25 - 0.006;   // (under the ceiling the exterior closes the storey with)
            for (const Room& r : rp.rooms) {
                if (r.kind != RoomKind::Shop || r.rect.size() != 4) continue;
                if (params.bigBox == 6 && ki == 1 && r.style == 22) continue;   // (over the atrium: the slab, holed)
                const TradeInterior& ti = tradeInterior(r.style);
                const Vec2 o = r.rect[0], U = r.rect[1] - o, V = r.rect[3] - o;
                const Real lu = U.length(), lv = V.length();
                if (lu < 0.5 || lv < 0.5) continue;
                const Vec2 u = U * (1.0 / lu), v = V * (1.0 / lv);
                auto at = [&](Real x, Real z, Real y) { const Vec2 p2 = o + u * x + v * z; return Vec3(p2.x, y, p2.y); };
                auto flat = [&](Real x0, Real z0, Real x1, Real z1, Real y, bool up, const Vec3& c) {
                    const Vec3 A = at(x0, z0, y), B = at(x1, z0, y), C = at(x1, z1, y), D = at(x0, z1, y);
                    MeshBuilder::emitQuad(rm.drywall, A, B, C, D, Vec3(0, up ? 1 : -1, 0), c);   // (winds itself by the normal)
                };
                if (ti.tile > 0) {
                    const int nu = std::max(1, static_cast<int>(std::ceil(lu / ti.tile)));
                    const int nv = std::max(1, static_cast<int>(std::ceil(lv / ti.tile)));
                    for (int i = 0; i < nu; ++i)
                        for (int j = 0; j < nv; ++j)
                            flat(i * ti.tile, j * ti.tile, std::min(lu, (i + 1) * ti.tile), std::min(lv, (j + 1) * ti.tile),
                                 fy, true, ((i + j) & 1) ? ti.floorB : ti.floorA);
                } else {
                    flat(0, 0, lu, lv, fy, true, ti.floorA);
                }
                if (!(params.bigBox == 6 && ki == 0)) flat(0, 0, lu, lv, cy, false, ti.ceiling);   // (a mall's: the holed slab)
            }
        }
        appendToPart(out, PartId::Interior, rm.drywall);
        appendToPart(out, PartId::GlassClear, rm.glass);
        appendToPart(out, rp.finish.part, rm.accent);   // brick, concrete or timber
        // FURNITURE (buildings M4b): every named room gets the kit's pieces, placed for instanced drawing.
        // the ceiling's underside: the next storey's floor slab is 0.25 m deep
        const std::size_t firstPiece = out.furniture.size();
        if (kit != nullptr && ki > 0) {
            rp.posts = kitPosts(*kit, params, spk.plan, kitShafts(ki), out.doorways, baseY + spk.y0 + 0.05);
            framePosts[static_cast<std::size_t>(ki)] = rp.posts;
            for (const Vec2& at : rp.posts) out.framePosts.push_back(Vec3(at.x, baseY + spk.y0 + 0.05, at.y));
        }
        // (the furniture stands on the FINISHED floor, the slab's top 5 cm over the storey's level: stood at the level
        // itself, every piece was sunk 5 cm into the floor, which hid a stool's base and a desk's feet. Glenn,
        // 2026-11-21: "the bases of those objects are under the floor")
        emitFurniture(out.furniture, furnitureSolid ? colliderOut : nullptr, rp, baseY + spk.y0 + 0.05, params.seed, baseY + spk.y0 + spk.h - 0.25, &out.roomLights);
        // which SHOP UNIT each new piece furnishes (the room it stands in): whose people sit and serve there
        {
            std::vector<int16_t> unitOf(rp.rooms.size(), -1);
            for (std::size_t ri = 0; ri < rp.rooms.size(); ++ri)
                if (rp.rooms[ri].kind == RoomKind::Shop && rp.rooms[ri].rect.size() >= 3 && out.units.size() < 30000) {
                    unitOf[ri] = static_cast<int16_t>(out.units.size());
                    out.units.push_back({rp.rooms[ri].rect, baseY + spk.y0});
                }
            for (std::size_t i = firstPiece; i < out.furniture.size(); ++i) {
                const Vec2 at(out.furniture[i].xform.m[0][3], out.furniture[i].xform.m[2][3]);
                for (std::size_t ri = 0; ri < rp.rooms.size(); ++ri)
                    if (unitOf[ri] >= 0 && pointInPolygon(rp.rooms[ri].rect, at)) { out.furniture[i].unit = unitOf[ri]; break; }
            }
        }
    }

    // --- the core (M5): shaft walls with doors, the dog-leg flights and
    // landings, on every storey in range — the ground's included.
    if (core.valid) {
        CoreMeshes cm;
        // The shaft walls themselves are the exterior mesh's (permanent, full
        // height — emitCoreShaftWalls in growPlanBuilding); here only their
        // colliders, for the storeys streamed.
        // THE ROOF EXIT (core_plan.h): the top storey's flights climb on to the deck, where the bulkhead's
        // colliders and the roof landings stream with the top storey.
        const bool roofExit = coreReachesRoof(params);
        for (int ki = kA; ki < kB; ++ki)
            emitCoreStorey(cm, colliderOut, core, storeys[static_cast<std::size_t>(ki)], baseY,
                           params, ki + 1 < nS || roofExit, ki >= 1, false);
        if (roofExit && kB == nS) {
            const StoreyPlan& topSp = storeys.back();
            emitCoreBulkhead(cm, colliderOut, core, baseY + topSp.y0 + topSp.h + 0.05, params, false);
        }
        // LOBBY DRESSING (M5; #60): the desk, its top and two planters, placed by lobbyDressing.
        if (kA == 0) {
            const Real yF = baseY + 0.07;   // on the lobby overlay
            for (const LobbyPiece& pc : lobbyDressing(plan, entranceEdge, core)) {
                Poly2 cs = pc.footprint();   // CCW, so (dy, -dx) is each side's outward normal
                for (std::size_t i = 0; i < 4; ++i) {
                    const Vec2 a = cs[i], b = cs[(i + 1) % 4];
                    const Vec2 dd = b - a;
                    const Vec2 n = normalize(Vec2(dd.y, -dd.x));
                    const Vec3 A(a.x, yF + pc.h0, a.y), B(b.x, yF + pc.h0, b.y), Cc(b.x, yF + pc.h1, b.y), D(a.x, yF + pc.h1, a.y);
                    MeshBuilder::emitQuad(cm.drywall, A, B, Cc, D, Vec3(n.x, 0, n.y), pc.colour);
                    if (pc.collide && colliderOut) MeshBuilder::emitQuad(*colliderOut, A, B, Cc, D, Vec3(n.x, 0, n.y), pc.colour);
                }
                const Vec3 T0(cs[0].x, yF + pc.h1, cs[0].y), T1(cs[1].x, yF + pc.h1, cs[1].y),
                    T2(cs[2].x, yF + pc.h1, cs[2].y), T3(cs[3].x, yF + pc.h1, cs[3].y);
                MeshBuilder::emitQuad(cm.drywall, T0, T1, T2, T3, Vec3(0, 1, 0), pc.colour);
                if (pc.collide && colliderOut) MeshBuilder::emitQuad(*colliderOut, T0, T1, T2, T3, Vec3(0, 1, 0), pc.colour);
            }
        }
        appendToPart(out, PartId::Interior, cm.drywall);
        appendToPart(out, floorFinishPartFor(params), cm.floor);
        appendToPart(out, stairFinishPartFor(params), cm.stair);
    }

    if (kit != nullptr) {
        const Real inv = 1.0 / surfaceWorldTileSize(RenderMaterial::Surface::WoodSiding);
        MeshBuilder::projectUV(plankMesh, 0, Vec3(grainOrigin.x, 0, grainOrigin.y), Vec3(grainD.x, 0, grainD.y) * inv, Vec3(grainP.x, 0, grainP.y) * inv);
        for (Vertex& v : plankMesh.vertices) v.tangent = Vec3(grainD.x, 0, grainD.y);
        appendToPart(out, PartId::Wood, plankMesh);
        for (int ki = std::max(1, kA); ki < kB; ++ki) {
            const StoreyPlan& sk = storeys[static_cast<std::size_t>(ki)];
            emitKitFrame(out, colliderOut, *kit, params, sk.plan, kitShafts(ki), framePosts[static_cast<std::size_t>(ki)], baseY + sk.y0 + 0.05, baseY + sk.y0 + sk.h - (ki + 1 < nS ? 0.20 : 0.25));
        }
    }
    appendToPart(out, PartId::Interior, mesh);
    appendToPart(out, floorFinishPartFor(params), floorMesh);
    // THE AMERICAN MALL'S WAYS UP (bigBox 6): glass balustrades round the upper level's atria, the ESCALATORS through
    // the court's opening, the glass LIFT in its corner -- drawn and walkable (each escalator a 30-degree ramp in the
    // collider, its rails solid)
    if (params.bigBox == 6 && nS >= 2 && kA <= 1 && kB >= 1) {
        const MallLevel ML = mallLevel(plan, params, 1);
        const Real yU = baseY + storeys[1].y0 + 0.05, yL = baseY + 0.07;
        RenderMesh glassM, steel, treads, lit;
        const Vec3 up(0, 1, 0), steelC(0.62, 0.64, 0.67), dark(0.10, 0.10, 0.11);
        auto colQuad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& n) {
            if (colliderOut) MeshBuilder::emitQuad(*colliderOut, a, b, c, d, n, icol);
        };
        for (const auto& bl : ML.balustrades) {
            const Vec3 A(bl.first.x, yU, bl.first.y), B(bl.second.x, yU, bl.second.y);
            const Vec3 d = B - A;
            if (d.length() < 0.1) continue;
            const Vec3 n = normalize(cross(d, up));
            MeshBuilder::emitQuad(glassM, A, B, B + up * 1.05, A + up * 1.05, n, Vec3(0.75, 0.82, 0.85));
            MeshBuilder::emitQuad(glassM, B, A, A + up * 1.05, B + up * 1.05, n * -1.0, Vec3(0.75, 0.82, 0.85));
            emitBox(out, Scope{A + up * 1.05 - n * 0.04, {normalize(d), up, n}, Vec3(d.length(), 0.06, 0.08)}, PartId::Metal, steelC);
            colQuad(A, B, B + up * 1.1, A + up * 1.1, n);
            colQuad(B, A, A + up * 1.1, B + up * 1.1, n * -1.0);
        }
        for (const MallLevel::Escalator& e : ML.escalators) {
            const Vec3 D(e.dir.x, 0, e.dir.y), X(-e.dir.y, 0, e.dir.x);   // along, across
            const Vec3 f0(e.foot.x, yL, e.foot.y);
            const Real rise = yU - yL, run = kEscalatorRun, w = 1.0;
            auto at = [&](Real s, Real t, Real hh) { return f0 + D * s + X * t + up * (hh + std::clamp(s - 1.2, Real(0), run - 2.4) * rise / (run - 2.4)); };
            // the steps (a landing at each end, the incline between)
            const int nSteps = 28;
            for (int i = 0; i < nSteps; ++i) {
                const Real s0 = i * run / nSteps, s1 = (i + 1) * run / nSteps;
                const Vec3 a = at(s0, -w * 0.5, 0), b = at(s0, w * 0.5, 0), c = at(s1, w * 0.5, 0), d = at(s1, -w * 0.5, 0);
                const Real hb = a.y, ht = c.y;
                MeshBuilder::emitQuad(treads, Vec3(a.x, ht, a.z), Vec3(b.x, ht, b.z), c, d, up, (i & 1) ? dark * 1.6 : dark * 2.2);
                if (ht > hb + 1e-3) MeshBuilder::emitQuad(treads, a, b, Vec3(b.x, ht, b.z), Vec3(a.x, ht, a.z), D * -1.0, steelC * 0.6);
            }
            // the walkable ramp
            colQuad(at(0, -w * 0.5, 0.02), at(0, w * 0.5, 0.02), at(run, w * 0.5, 0.02), at(run, -w * 0.5, 0.02), up);
            // its sides: a steel truss panel below, glass above with a black rail on top (solid in the collider)
            for (int side : {-1, 1}) {
                const Real t = side * (w * 0.5 + 0.12);
                const Vec3 a = at(0, t, 0), b = at(run, t, 0);
                const Vec3 n = X * static_cast<Real>(side);
                MeshBuilder::emitQuad(steel, at(0, t, -0.9), at(run, t, -0.9), b, a, n, steelC);
                MeshBuilder::emitQuad(steel, at(run, t, -0.9), at(0, t, -0.9), a, b, n * -1.0, steelC * 0.8);
                MeshBuilder::emitQuad(glassM, a, b, b + up * 0.95, a + up * 0.95, n, Vec3(0.75, 0.82, 0.85));
                MeshBuilder::emitQuad(glassM, b, a, a + up * 0.95, b + up * 0.95, n * -1.0, Vec3(0.75, 0.82, 0.85));
                for (int seg = 0; seg < 6; ++seg) {
                    const Real s0 = run * seg / 6, s1 = run * (seg + 1) / 6;
                    const Vec3 p0 = at(s0, t, 0.98), p1 = at(s1, t, 0.98);
                    emitBox(out, Scope{p0 - X * 0.04, {normalize(p1 - p0), up, X}, Vec3((p1 - p0).length(), 0.07, 0.08)}, PartId::Metal, dark);
                }
                MeshBuilder::emitQuad(lit, at(0.3, t - side * 0.01, 0.05), at(run - 0.3, t - side * 0.01, 0.05), at(run - 0.3, t - side * 0.01, 0.12),
                         at(0.3, t - side * 0.01, 0.12), n * -1.0, Vec3(0.55, 0.75, 1.0));   // the skirt light
                colQuad(a, b, b + up * 1.0, a + up * 1.0, n);
                colQuad(b, a, a + up * 1.0, b + up * 1.0, n * -1.0);
            }
        }
        // THE GLASS LIFT: a glass shaft from the court floor to the upper level, its car inside (a box of light) --
        // only where the wings resolved: a mall grown without its arms (the mesh audit's plain rectangle) has no
        // court, and a lift drawn at a zero direction was 384 bad normals.
        if (ML.liftDir.lengthSquared() > 0.5) {
            const Vec3 c(ML.liftAt.x, yL, ML.liftAt.y), D(ML.liftDir.x, 0, ML.liftDir.y), X(-ML.liftDir.y, 0, ML.liftDir.x);
            const Real hw = 1.1, H = yU - yL + 3.0;
            const Vec3 cs[4] = {c - D * hw - X * hw, c + D * hw - X * hw, c + D * hw + X * hw, c - D * hw + X * hw};
            for (int e = 0; e < 4; ++e) {
                const Vec3 a = cs[e], b = cs[(e + 1) % 4];
                const Vec3 n = normalize(cross(b - a, up));
                MeshBuilder::emitQuad(glassM, a, b, b + up * H, a + up * H, n, Vec3(0.75, 0.82, 0.85));
                MeshBuilder::emitQuad(glassM, b, a, a + up * H, b + up * H, n * -1.0, Vec3(0.75, 0.82, 0.85));
                emitBox(out, Scope{a - (b - a) * 0.0, {normalize(b - a), up, n}, Vec3(0.1, H, 0.1)}, PartId::Metal, steelC);
                colQuad(a, b, b + up * H, a + up * H, n);
            }
            emitBox(out, Scope{c - D * (hw - 0.15) - X * (hw - 0.15) + up * 1.0, {D, up, X}, Vec3(2 * hw - 0.3, 2.4, 2 * hw - 0.3)},
                    PartId::LitBand, Vec3(1.0, 0.92, 0.75));
        }
        appendToPart(out, PartId::GlassClear, glassM);
        appendToPart(out, PartId::Metal, steel);
        appendToPart(out, PartId::Metal, treads);
        appendToPart(out, PartId::LitBand, lit);
    }
    appendToPart(out, stairFinishPartFor(params), stairMesh);
    out.height = storeys.back().y0 + storeys.back().h;
    return out;
}

// THE BIG BOX'S FRONT (Glenn, 2026-10-01: "Big box stores like Costco or Bestbuy"): a band in the chain's colour
// round the top of every wall; over the doors a deep canopy on two posts, the glazed entry either side of them,
// and above it the chain's lit sign with its name in letter blocks. The walls and the door are the ordinary
// facade's (one aperture, so the interior and its colliders agree); this only dresses them.
// THE AMERICAN MALL'S OUTSIDE: its ENTRANCES (each v wing's end, or the court's front on an I-shaped mall) -- a
// glazed portal under a canopy, the mall's name board over it; each ANCHOR's own glazed entry and name board at its
// wing's end; the band in the mall's colour round the top; SKYLIGHTS -- a glass ridge down every concourse, a glass
// pyramid over the court. Every entrance is a door (a collider gap, a leaf).
struct MallFace { Vec2 at, n; bool anchor; };
static std::vector<MallFace> mallFacesOf(const MallWings& M, uint8_t arms) {
    std::vector<MallFace> f;
    for (int k = 0; k < 4; ++k)
        if (M.arm[k] > 0) f.push_back({M.P(k, M.arm[k], 0), M.dir(k), M.anchor(k)});
    if (!(arms & 0x8)) f.push_back({M.P(3, MallWings::a, 0), M.v * -1.0, false});
    return f;
}
static void emitMallWingsDress(BuildingMesh& out, const Poly2& plan, Real y, Real H, const BuildingParams& params,
                               bool full) {
    const MallWings M = mallWingsOf(plan, params);
    if (!M.ok) return;
    const Vec3 brand = params.trimColor, up(0, 1, 0);
    for (std::size_t i = 0; i < plan.size(); ++i) {   // the band
        const Face fr = Face::ofEdge(plan, i, y, H);
        if (fr.width < 1.0) continue;
        emitBox(out, Scope{fr.at(0, H - 1.7), {fr.h, up, fr.n}, Vec3(fr.width, 1.0, 0.08)}, PartId::Trim, brand);
    }
    for (const MallFace& mf : mallFacesOf(M, params.mallArms)) {
        const Vec3 N(mf.n.x, 0, mf.n.y), X(-mf.n.y, 0, mf.n.x);
        const Vec3 c(mf.at.x, y, mf.at.y);
        const Real gw = mf.anchor ? 8.0 : 12.0, gh = 4.6, cwid = gw + 2.0;
        // the glazing: dark glass, mullions, a door's attach in the middle
        RenderMesh glass;
        const Vec3 o = N * 0.05;
        MeshBuilder::emitQuad(glass, c - X * (gw * 0.5) + o, c + X * (gw * 0.5) + o, c + X * (gw * 0.5) + up * gh + o,
                 c - X * (gw * 0.5) + up * gh + o, N, glassGrey());
        appendToPart(out, PartId::Glass, glass);
        if (full)
            for (Real t = -gw * 0.5; t <= gw * 0.5 + 1e-6; t += gw / 6)
                emitBox(out, Scope{c + X * (t - 0.05) + N * 0.02, {X, up, N}, Vec3(0.1, gh, 0.08)}, PartId::Metal, Vec3(0.55, 0.57, 0.60));
        // the canopy
        emitBox(out, Scope{c - X * (cwid * 0.5) + up * (gh + 0.3), {X, up, N}, Vec3(cwid, 0.45, 3.5)}, PartId::Trim, brand * 0.85);
        emitBox(out, Scope{c - X * (cwid * 0.5) + up * (gh + 0.25), {X, up, N}, Vec3(cwid, 0.05, 3.5)}, PartId::Trim, Vec3(0.88, 0.88, 0.86));
        // the name board over it (its lettering: the loader, mallSignsOf)
        const Real bw = mf.anchor ? 12.0 : 16.0;
        emitBox(out, Scope{c - X * (bw * 0.5 + 0.3) + up * (gh + 1.3), {X, up, N}, Vec3(bw + 0.6, 2.6, 0.25)}, PartId::Trim,
                Vec3(0.10, 0.10, 0.11));
        out.attaches.push_back({c, N, "shopdoor", 3.2, 2.6});
    }
    // SKYLIGHTS: a glass ridge down each concourse, a pyramid over the court
    if (full) {
        RenderMesh sky;
        const Vec3 g = glassGrey() * 1.15;
        for (int k = 0; k < 4; ++k) {
            if (M.arm[k] <= 0) continue;
            const Real s0 = MallWings::a + 1.0, s1 = M.arm[k] - (M.anchor(k) ? 31.0 : 3.0);
            if (s1 - s0 < 4.0) continue;
            auto W3 = [&](Real s, Real t, Real hh) { const Vec2 q = M.P(k, s, t); return Vec3(q.x, y + H + hh, q.y); };
            const Vec3 l0 = W3(s0, -4.0, 0.05), l1 = W3(s1, -4.0, 0.05), r0 = W3(s0, 4.0, 0.05), r1 = W3(s1, 4.0, 0.05);
            const Vec3 m0 = W3(s0, 0, 1.6), m1 = W3(s1, 0, 1.6);
            const Vec3 nl = normalize(cross(l1 - l0, m0 - l0)), nr = normalize(cross(m0 - r0, r1 - r0));
            MeshBuilder::emitQuad(sky, l0, l1, m1, m0, nl.y > 0 ? nl : nl * -1.0, g);
            MeshBuilder::emitQuad(sky, r1, r0, m0, m1, nr.y > 0 ? nr : nr * -1.0, g);
        }
        const Real ch = 8.0;
        const Vec3 apex(M.c.x, y + H + 4.0, M.c.y);
        const Vec2 cs[4] = {M.c + M.u * -ch + M.v * -ch, M.c + M.u * ch + M.v * -ch, M.c + M.u * ch + M.v * ch, M.c + M.u * -ch + M.v * ch};
        for (int e = 0; e < 4; ++e) {
            const Vec3 a3(cs[e].x, y + H + 0.05, cs[e].y), b3(cs[(e + 1) % 4].x, y + H + 0.05, cs[(e + 1) % 4].y);
            Vec3 n = normalize(cross(b3 - a3, apex - a3));
            if (n.y < 0) n = n * -1.0;
            MeshBuilder::emitQuad(sky, a3, b3, apex, apex, n, g);
        }
        appendToPart(out, PartId::GlassClear, sky);
    }
}

// The highest storey of a tower's MAIN plate (the first floor's tier, before any setback): its restaurant floors end
// there (a setback crown's floors are mostly core and lifts, and grow no rooms).
static int dineTopOf(const std::vector<StoreyPlan>& storeys) {
    if (storeys.size() < 2) return -1;
    int top = 1;
    for (std::size_t k = 1; k < storeys.size(); ++k)
        if (storeys[k].tier == storeys[1].tier) top = static_cast<int>(k);
    return top;
}

std::string storeyUseOf(const Poly2& plan, const BuildingParams& params, const std::vector<StoreyPlan>& storeys, int storey) {
    if (storey < 1 || plan.size() != 4 || (!params.storeFloors && !params.dineFloors)) return std::string();
    if (storey <= params.storeFloors) return "department_store";
    const int top = params.dineFloors > 0 ? dineTopOf(storeys) : -1;
    if (params.dineFloors > 0 && storey <= top && storey > top - params.dineFloors) return "dining";
    return std::string();
}

bool towerSignsOf(const Poly2& planIn, const BuildingParams& params, std::vector<MallSign>& out) {
    if (!params.storeFloors && !params.dineFloors) return false;
    Poly2 plan = planIn;
    if (plan.size() != 4) return false;   // (a round or faceted tower's rooms are not fitted: no store, no restaurants)
    ensureCCW(plan);
    const std::size_t e = entranceEdgeFor(plan, params);
    if (e >= plan.size()) return false;
    const Face fr = Face::ofEdge(plan, e, 0.0, params.groundHeight);
    if (params.storeFloors) {   // the store's name down a vertical board at the facade's corner
        MallSign s;
        const Vec3 c = fr.at(std::min(Real(2.2), fr.width * 0.15), 0) + fr.n * 0.5;
        s.centre = Vec2(c.x, c.z);
        s.n = Vec2(fr.n.x, fr.n.z);
        s.y0 = params.groundHeight + 0.6;
        s.y1 = params.groundHeight + params.storeFloors * params.floorHeight - 0.6;
        s.width = 2.2;
        s.anchor = true;   // (a store: a department store's name)
        s.vertical = true;
        out.push_back(s);
    }
    if (params.dineFloors) {   // the restaurant floors' name across the top of the facade
        MallSign s;
        const Vec3 c = fr.at(fr.width * 0.5, 0) + fr.n * 0.3;
        s.centre = Vec2(c.x, c.z);
        s.n = Vec2(fr.n.x, fr.n.z);
        const int dt = dineTopOf(storeyPlans(plan, params));
        const Real top = params.groundHeight + std::max(dt, 1) * params.floorHeight;
        s.y0 = top - params.dineFloors * params.floorHeight + 0.4;
        s.y1 = s.y0 + 2.2;
        s.width = std::min(fr.width * 0.7, Real(24));
        s.anchor = false;
        s.sky = true;
        out.push_back(s);
    }
    return true;
}

bool mallSignsOf(const Poly2& plan, const BuildingParams& params, std::vector<MallSign>& out) {
    const MallWings M = mallWingsOf(plan, params);
    if (!M.ok) return false;
    for (const MallFace& mf : mallFacesOf(M, params.mallArms)) {
        MallSign s;
        s.centre = mf.at + mf.n * 0.28;
        s.n = mf.n;
        s.y0 = 4.6 + 1.3;
        s.y1 = s.y0 + 2.6;
        s.width = mf.anchor ? 12.0 : 16.0;
        s.anchor = mf.anchor;
        out.push_back(s);
    }
    return !out.empty();
}

static void emitBigBoxDress(BuildingMesh& out, const Poly2& plan, std::size_t entranceEdge, Real y, Real gh,
                            const BuildingParams& params, bool full) {
    if (params.bigBox == 6) {   // the American mall dresses its wings (its height: both storeys)
        emitMallWingsDress(out, plan, y, params.groundHeight + params.floors * params.floorHeight, params, full);
        return;
    }
    const Vec3 brand = params.trimColor;
    for (std::size_t i = 0; i < plan.size(); ++i) {   // the band
        const Face fr = Face::ofEdge(plan, i, y, gh);
        if (fr.width < 1.0) continue;
        emitBox(out, Scope{fr.at(0, gh - 1.7), {fr.h, Vec3(0, 1, 0), fr.n}, Vec3(fr.width, 1.0, 0.08)}, PartId::Trim, brand);
    }
    if (entranceEdge >= plan.size()) return;
    const Face fr = Face::ofEdge(plan, entranceEdge, y, gh);
    const Real cx = fr.width * 0.5;
    const Vec3 X = fr.h, U(0, 1, 0), N = fr.n;
    // the canopy and its posts
    const Real cw = std::min(fr.width - 4.0, Real(18.0)), cd = 4.0, cy = 4.4;
    if (cw > 6) {
        emitBox(out, Scope{fr.at(cx - cw * 0.5, cy), {X, U, N}, Vec3(cw, 0.55, cd)}, PartId::Trim, brand * 0.85);
        emitBox(out, Scope{fr.at(cx - cw * 0.5, cy - 0.06), {X, U, N}, Vec3(cw, 0.06, cd)}, PartId::Trim, Vec3(0.85, 0.85, 0.83));
        for (Real px : {cx - cw * 0.5 + 0.4, cx + cw * 0.5 - 0.8})
            emitBox(out, Scope{fr.at(px, 0) + N * (cd - 0.8), {X, U, N}, Vec3(0.4, cy, 0.4)}, PartId::Metal, Vec3(0.30, 0.31, 0.33));
    }
    // the glazed entry either side of the doors: dark glass panels, mullions
    if (full) {
        RenderMesh glass, mull;
        for (int side = 0; side < 2; ++side) {
            const Real g0 = side == 0 ? cx - 7.0 : cx + 1.2, g1 = side == 0 ? cx - 1.2 : cx + 7.0;
            if (g0 < 0.5 || g1 > fr.width - 0.5) continue;
            const Vec3 o = N * 0.03;
            MeshBuilder::emitQuad(glass, fr.at(g0, 0.1) + o, fr.at(g1, 0.1) + o, fr.at(g1, 3.4) + o, fr.at(g0, 3.4) + o, N, glassGrey());
            for (Real mx = g0; mx <= g1 + 1e-6; mx += (g1 - g0) / 4)
                emitBox(out, Scope{fr.at(mx - 0.05, 0.1), {X, U, N}, Vec3(0.1, 3.3, 0.08)}, PartId::Metal, Vec3(0.55, 0.57, 0.6));
            emitBox(out, Scope{fr.at(g0, 3.4), {X, U, N}, Vec3(g1 - g0, 0.12, 0.08)}, PartId::Metal, Vec3(0.55, 0.57, 0.6));
        }
        appendToPart(out, PartId::Glass, glass);
    }
    // the sign: a dark board, the lit face in the chain's colour, the name in pale letter blocks
    const Real sw = std::min(fr.width * 0.4, Real(24.0));
    // a 2.4 m board just above the canopy -- standing proud of the roofline on a low box, as real ones do
    const Real sy0 = std::max(cy + 0.9, gh - 4.6), sy1 = std::max(sy0 + 2.4, gh - 1.9);
    if (sw > 6 && sy1 - sy0 > 1.2) {
        emitBox(out, Scope{fr.at(cx - sw * 0.5 - 0.3, sy0 - 0.3), {X, U, N}, Vec3(sw + 0.6, sy1 - sy0 + 0.6, 0.25)},
                PartId::Trim, Vec3(0.10, 0.10, 0.11));
        // the board in the chain's colour by day; the NAME is what lights (LitBand, a warm white at night)
        const Vec3 o = N * 0.26;
        emitBox(out, Scope{fr.at(cx - sw * 0.5, sy0) + N * 0.25, {X, U, N}, Vec3(sw, sy1 - sy0, 0.02)}, PartId::Trim, brand);
        const int nL = 5 + static_cast<int>(params.seed % 4u);
        const Real lh = (sy1 - sy0) * 0.62, lw = std::min(lh * 0.75, sw * 0.8 / nL);
        const Real lx0 = cx - (nL * lw * 1.15) * 0.5;
        for (int k = 0; k < nL; ++k)
            emitBox(out, Scope{fr.at(lx0 + k * lw * 1.15, sy0 + (sy1 - sy0 - lh) * 0.5) + o, {X, U, N},
                               Vec3(lw, lh, full ? 0.12 : 0.02)}, PartId::LitBand, Vec3(1.0, 0.96, 0.88));
    }
}

// THE PARKING GARAGE you can drive into (~/.claude/plans/nightlife-and-malls.md stage 4; Glenn: "make those parking
// structures actually enterable with ramps for cars to park there"). Its outline is the plan's box (shrunk to fit);
// its LEVELS the ground, every deck and the roof. Down the BACK runs the ramp strip, 6.5 m (two-way): every ramp rises
// one level over the same 2 x rampHalf run, each stacked a storey over the last, so the headroom over a ramp is a
// storey everywhere -- and every deck above the ground has a hole over the strip. In the front the stalls: a row nose
// to the front wall, the aisle, a row along the strip's rail. The portal is a gap in the ground storey's front wall
// near the ramps' foot; a stair tower stands at the other front corner. One function draws it and builds its
// collider (the car drives on whatever collider it is given), so the two cannot drift.
struct GarageLayout {
    bool ok = false;
    Vec2 c, u, v;               // centre; long axis; short axis, pointing to the BACK (away from the street)
    Real hl = 0, hw = 0;        // half extents along u, v
    std::vector<Real> levels;   // above the base: 0 (ground), each deck, the roof
    Real rampHalf = 0, s0 = 0, s1 = 0;   // the ramp strip: x in [-rampHalf, rampHalf], y in [s0, s1]
    Real portal0 = 0, portal1 = 0;       // the portal's span along the front (x)
    Real rowB = 0;              // > 0: the second row of stalls (along the rail) is this deep
    Real lintel = 0;            // the portal's clear height (ADR-0740)
    static constexpr Real kSlab = 0.25;   // a deck's thickness: its underside this far below its top
    // the clear height on level k (0: the ground), under the deck above; the roof (the last level) is open sky: 0
    Real clearAt(std::size_t k) const { return k + 1 < levels.size() ? levels[k + 1] - levels[k] - kSlab : Real(0); }
    Vec2 at(Real x, Real y) const { return c + u * x + v * y; }
};
static GarageLayout garageLayout(const Poly2& planIn, const BuildingParams& p) {
    GarageLayout G;
    if (!p.parkingDecks || p.curtainWall || planIn.size() < 3) return G;
    Poly2 plan = planIn;
    ensureCCW(plan);
    const OBB2 ob = orientedBoundingBox(plan);
    // ITS FRONT FACES THE STREET (ADR-0736): v is the box's axis most along the way the building faces, whichever side
    // that is (it was always the short axis, so on a lot whose street side was the short one the portal opened onto a
    // neighbour); u runs along the street
    const Vec2 face(p.faceDir.x, p.faceDir.z);
    const int va = face.length() > 1e-6 && std::fabs(dot(ob.axis[0], face)) > std::fabs(dot(ob.axis[1], face)) ? 0
                 : face.length() > 1e-6 ? 1 : 1 - ob.longAxis();
    G.c = ob.center; G.u = ob.axis[1 - va]; G.v = ob.axis[va];
    G.hl = ob.half[1 - va]; G.hw = ob.half[va];
    if (std::fabs(area(plan)) < 0.85 * 4 * G.hl * G.hw) return G;
    for (int k = 0; k < 10; ++k) {   // shrunk until its corners stand on the plan
        bool in = true;
        for (int sx : {-1, 1}) for (int sy : {-1, 1}) in = in && pointInPolygon(plan, G.at(sx * G.hl, sy * G.hw));
        if (in) break;
        G.hl -= 0.4; G.hw -= 0.4;
    }
    const Vec2 fd(p.faceDir.x, p.faceDir.z);
    if (dot(G.v, fd) > 0) G.v = G.v * -1.0;   // v to the back
    const Real gh = p.groundHeight, fh = p.floorHeight;
    G.levels.push_back(0);
    for (int k = 0; k <= p.floors; ++k) G.levels.push_back(gh + k * fh);
    G.rampHalf = std::max(gh, fh) * 6.5 * 0.5;   // ~1:6.5
    G.s1 = G.hw - 0.35;
    G.s0 = G.s1 - 6.5;
    const Real rowA = 5.0, aisle = 6.0;
    if (2 * G.hl < 2 * G.rampHalf + 2 * 7.0 || G.s0 - (-G.hw + rowA) < aisle) return G;
    G.rowB = G.s0 - 0.2 - (-G.hw + rowA) - aisle >= 5.0 ? 5.0 : 0.0;
    // THE PORTAL IN THE MIDDLE OF THE FRONT (ADR-0736): as far from either end of the street side as it can be. Beside
    // the ramps' foot, near a corner, it opened into the junction at the end of a short street or of a whole block,
    // where the street has no lane to turn in from; the ground aisle runs the whole front, so any portal reaches the ramps
    G.portal0 = -3.25;
    G.portal1 = 3.25;
    G.lintel = std::min(Real(2.6), gh - 0.3);
    G.ok = true;
    return G;
}

// `out` (may be null) gets the drawing, `cv`/`ci` (may be null) the collider; `stalls` (may be null) each stall's
// centre, the way a car faces parked in it, and its height above the base.
struct GarageStall { Vec2 at, face; Real y; };
static void buildGarage(const GarageLayout& G, const BuildingParams& p, Real baseY, bool full, BuildingMesh* out,
                        std::vector<Vec3>* cv, std::vector<uint32_t>* ci, std::vector<GarageStall>* stalls) {
    const Vec3 up(0, 1, 0);
    const Vec3 conc = p.wallColor * 0.92, deckCol(0.46, 0.46, 0.47), paint(0.92, 0.92, 0.88);
    RenderMesh slabs, under, lines;
    auto W = [&](Real x, Real y, Real h) { const Vec2 q = G.at(x, y); return Vec3(q.x, baseY + h, q.y); };
    auto colQuad = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
        if (!cv || !ci) return;
        const uint32_t o = static_cast<uint32_t>(cv->size());
        cv->insert(cv->end(), {a, b, c, d});
        ci->insert(ci->end(), {o, o + 1, o + 2, o, o + 2, o + 3});
    };
    // a flat deck rectangle [x0,x1] x [y0,y1] at height h: its top (walkable/drivable), its underside 0.25 down
    auto deck = [&](Real x0, Real x1, Real y0, Real y1, Real h, bool ground) {
        if (x1 - x0 < 0.05 || y1 - y0 < 0.05) return;
        const Vec3 a = W(x0, y0, h), b = W(x1, y0, h), c = W(x1, y1, h), d = W(x0, y1, h);
        if (out) {
            MeshBuilder::emitQuad(slabs, a, b, c, d, up, deckCol);
            if (!ground) MeshBuilder::emitQuad(under, a - up * GarageLayout::kSlab, b - up * GarageLayout::kSlab, c - up * GarageLayout::kSlab, d - up * GarageLayout::kSlab, up * -1.0, conc);
        }
        colQuad(a, b, c, d);
    };
    // a wall from (x0,y0) to (x1,y1), h0..h1, `t` thick (drawn as two faces and a top; collider both faces)
    auto wallRun = [&](Real x0, Real y0, Real x1, Real y1, Real h0, Real h1, bool draw) {
        const Vec3 A = W(x0, y0, h0), B = W(x1, y1, h0), C = W(x1, y1, h1), D = W(x0, y0, h1);
        if (out && draw) {
            const Vec3 d3 = B - A, n = normalize(cross(d3, up));
            RenderMesh w;
            MeshBuilder::emitQuad(w, A + n * 0.1, B + n * 0.1, C + n * 0.1, D + n * 0.1, n, conc);
            MeshBuilder::emitQuad(w, B - n * 0.1, A - n * 0.1, D - n * 0.1, C - n * 0.1, n * -1.0, conc);
            MeshBuilder::emitQuad(w, D - n * 0.1, C - n * 0.1, C + n * 0.1, D + n * 0.1, up, conc * 1.05);
            appendToPart(*out, PartId::Concrete, w);
        }
        colQuad(A, B, C, D);
        colQuad(B, A, D, C);
    };
    const int top = static_cast<int>(G.levels.size()) - 1;
    for (int k = 0; k <= top; ++k) {
        const Real h = G.levels[k];
        // THE DECK (the ground's is whole; above, a hole over the ramp strip)
        if (k == 0) deck(-G.hl, G.hl, -G.hw, G.hw, 0.03, true);
        else {
            deck(-G.hl, G.hl, -G.hw, G.s0, h, false);
            deck(-G.hl, G.hl, G.s1, G.hw, h, false);
            deck(-G.hl, -G.rampHalf, G.s0, G.s1, h, false);
            deck(G.rampHalf, G.hl, G.s0, G.s1, h, false);
            // the hole's rail along the aisle side (the ramp's own rails are below)
            wallRun(-G.rampHalf, G.s0 - 0.1, G.rampHalf, G.s0 - 0.1, h, h + 1.0, true);
        }
        // THE RAMP up to the next level
        if (k < top) {
            const Real h1 = G.levels[k + 1];
            const Vec3 a = W(-G.rampHalf, G.s0, k == 0 ? 0.03 : h), b = W(G.rampHalf, G.s0, h1);
            const Vec3 c = W(G.rampHalf, G.s1, h1), d = W(-G.rampHalf, G.s1, k == 0 ? 0.03 : h);
            const Vec3 n = normalize(cross(b - a, d - a)) * -1.0;
            const Vec3 nn = n.y < 0 ? n * -1.0 : n;
            if (out) {
                MeshBuilder::emitQuad(slabs, a, b, c, d, nn, deckCol * 0.95);
                MeshBuilder::emitQuad(under, a - up * GarageLayout::kSlab, b - up * GarageLayout::kSlab, c - up * GarageLayout::kSlab, d - up * GarageLayout::kSlab, nn * -1.0, conc);
                // painted arrows: a chevron every 5 m up the ramp
                for (Real x = -G.rampHalf + 3.0; x < G.rampHalf - 2.0; x += 5.0) {
                    const Real t = (x + G.rampHalf) / (2 * G.rampHalf);
                    const Real hy = (k == 0 ? 0.03 : h) + (h1 - (k == 0 ? 0.03 : h)) * t + 0.02;
                    const Real ym = (G.s0 + G.s1) * 0.5;
                    MeshBuilder::emitQuad(lines, W(x, ym - 1.2, hy), W(x + 0.15, ym - 1.2, hy), W(x + 0.9, ym, hy), W(x + 0.75, ym, hy), up, paint);
                    MeshBuilder::emitQuad(lines, W(x + 0.75, ym, hy), W(x + 0.9, ym, hy), W(x + 0.15, ym + 1.2, hy), W(x, ym + 1.2, hy), up, paint);
                }
            }
            colQuad(a, b, c, d);
            // its side rails, rising with it
            for (Real yy : {G.s0 + 0.1, G.s1 - 0.1}) {
                const Vec3 r0 = W(-G.rampHalf, yy, k == 0 ? 0.03 : h), r1 = W(G.rampHalf, yy, h1);
                const Vec3 n2 = normalize(cross(r1 - r0, up));
                if (out) {
                    RenderMesh w;
                    MeshBuilder::emitQuad(w, r0 + n2 * 0.08, r1 + n2 * 0.08, r1 + up * 1.0 + n2 * 0.08, r0 + up * 1.0 + n2 * 0.08, n2, conc);
                    MeshBuilder::emitQuad(w, r1 - n2 * 0.08, r0 - n2 * 0.08, r0 + up * 1.0 - n2 * 0.08, r1 + up * 1.0 - n2 * 0.08, n2 * -1.0, conc);
                    appendToPart(*out, PartId::Concrete, w);
                }
                colQuad(r0, r1, r1 + up * 1.0, r0 + up * 1.0);
                colQuad(r1, r0, r0 + up * 1.0, r1 + up * 1.0);
            }
        }
        // THE PERIMETER: a 1.05 m wall round every level (the portal open on the ground); above it the facade's
        // open storey (spandrel band, columns: emitParkingDeckRect), or on the roof just the parapet
        const Real hNext = k < top ? G.levels[k + 1] : h + 1.05;
        const Vec2 cs[4] = {Vec2(-G.hl, -G.hw), Vec2(G.hl, -G.hw), Vec2(G.hl, G.hw), Vec2(-G.hl, G.hw)};
        for (int e = 0; e < 4; ++e) {
            const Vec2 A = cs[e], B = cs[(e + 1) % 4];
            // (drawn both faces: from inside a deck the facade's spandrel is a one-sided quad facing out)
            if (k == 0 && e == 0) {   // the front: open at the portal
                wallRun(-G.hl, -G.hw, G.portal0, -G.hw, 0, 1.05, true);
                wallRun(G.portal1, -G.hw, G.hl, -G.hw, 0, 1.05, true);
            } else {
                wallRun(A.x, A.y, B.x, B.y, h, h + 1.05, true);
            }
            if (out) {
                Face fr;
                const Vec3 a3 = W(A.x, A.y, h), b3 = W(B.x, B.y, h);
                fr.bl = a3;
                fr.h = normalize(b3 - a3);
                fr.v = up;
                fr.n = normalize(cross(fr.h, up)) * -1.0;
                if (dot(Vec2(fr.n.x, fr.n.z), G.at(A.x, A.y) - G.c) < 0) fr.n = fr.n * -1.0;   // outward
                fr.width = (b3 - a3).length();
                fr.height = k < top ? hNext - h : 1.05;
                if (k == top) {   // the roof's parapet: the perimeter wall above is all of it
                } else if (k == 0 && e == 0) {   // the front with the portal: the deck rect either side, a lintel over it
                    const Real g0 = G.portal0 + G.hl, g1 = G.portal1 + G.hl;
                    Face l = fr; l.width = g0;
                    Face r = fr; r.bl = fr.at(g1, 0); r.width = fr.width - g1;
                    if (l.width > 0.3) emitParkingDeckRect(*out, l, p, p.wallColor);
                    if (r.width > 0.3) emitParkingDeckRect(*out, r, p, p.wallColor);
                    RenderMesh w;
                    const Real ly = G.lintel;
                    MeshBuilder::emitQuad(w, fr.at(g0, ly), fr.at(g1, ly), fr.at(g1, fr.height), fr.at(g0, fr.height), fr.n, p.wallColor);
                    appendToPart(*out, p.wallPart, w);
                    // the clearance bar and the sign: a blue board with a white P
                    emitBox(*out, Scope{fr.at(g0, ly - 0.25) + fr.n * 0.1, {fr.h, up, fr.n}, Vec3(g1 - g0, 0.12, 0.06)},
                            PartId::Trim, Vec3(0.95, 0.80, 0.10));
                    const Real px = g1 + 0.3;
                    if (px + 1.3 < fr.width) {
                        emitBox(*out, Scope{fr.at(px, 1.4) + fr.n * 0.06, {fr.h, up, fr.n}, Vec3(1.2, 1.2, 0.08)},
                                PartId::LitBand, Vec3(0.10, 0.30, 0.85));
                        const Vec3 o = fr.n * 0.15;
                        auto bar = [&](Real x0, Real y0, Real w2, Real h2) {
                            emitBox(*out, Scope{fr.at(px + x0, 1.4 + y0) + o, {fr.h, up, fr.n}, Vec3(w2, h2, 0.02)}, PartId::Trim, paint);
                        };
                        bar(0.35, 0.2, 0.14, 0.8); bar(0.35, 0.86, 0.45, 0.14); bar(0.35, 0.52, 0.45, 0.14); bar(0.68, 0.52, 0.14, 0.48);
                    }
                } else {
                    emitParkingDeckRect(*out, fr, p, p.wallColor);
                }
            }
        }
        // THE STALLS: row A nose to the front wall (clear of the stair tower), row B along the strip's rail
        auto row = [&](Real x0, Real x1, Real yWall, Real depth, Real faceSign) {
            const Real sw = 2.5;
            const int n = static_cast<int>((x1 - x0) / sw);
            for (int i = 0; i < n; ++i) {
                const Real xa = x0 + i * sw;
                if (k == 0 && xa + sw > G.portal0 - 1.0 && xa < G.portal1 + 1.0) continue;   // the portal's way in
                if (out && full)
                    for (Real xl : {xa, xa + sw})
                        MeshBuilder::emitQuad(lines, W(xl - 0.05, yWall, h + 0.035), W(xl + 0.05, yWall, h + 0.035),
                                 W(xl + 0.05, yWall + depth * faceSign * -1.0, h + 0.035),
                                 W(xl - 0.05, yWall + depth * faceSign * -1.0, h + 0.035), up, paint);
                if (stalls) stalls->push_back({G.at(xa + sw * 0.5, yWall - faceSign * depth * 0.5), G.v * faceSign, h + (k == 0 ? 0.03 : 0.0)});
            }
        };
        row(-G.hl + 1.0, G.hl - 5.0, -G.hw + 0.25, 5.0, -1.0);   // faces the front wall (-v)
        if (G.rowB > 0) row(-G.rampHalf, G.rampHalf, G.s0 - 0.25, G.rowB, 1.0);   // faces the rail (+v)
    }
    // THE STAIR TOWER at the front corner away from the portal, a storey over the roof
    {
        const Real x0 = G.hl - 4.2, x1 = G.hl - 0.2, y0 = -G.hw + 0.2, y1 = -G.hw + 4.2, ht = G.levels.back() + 3.0;
        const Vec2 q[4] = {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
        for (int e = 0; e < 4; ++e) {
            const Vec2 A = q[e], B = q[(e + 1) % 4];
            wallRun(A.x, A.y, B.x, B.y, 0, ht, true);
        }
        if (out) {
            RenderMesh r;
            MeshBuilder::emitQuad(r, W(x0, y0, ht), W(x1, y0, ht), W(x1, y1, ht), W(x0, y1, ht), up, conc * 0.9);
            appendToPart(*out, PartId::Roof, r);
            // its door at the bottom, onto the street
            emitBox(*out, Scope{W(x0 + 1.4, y0 - 0.12, 0.0), {normalize(Vec3(G.u.x, 0, G.u.y)), up, Vec3(-G.v.x, 0, -G.v.y)},
                                Vec3(1.1, 2.2, 0.04)}, PartId::Metal, Vec3(0.25, 0.30, 0.35));
        }
    }
    if (out) {
        appendToPart(*out, PartId::Concrete, slabs);
        appendToPart(*out, PartId::Concrete, under);
        appendToPart(*out, PartId::Trim, lines);
    }
}

Poly2 offsetPlanPublic(const Poly2& poly, Real d) { return offsetPlan(poly, d); }

bool garageColliderOf(const Poly2& plan, const BuildingParams& params, Real baseY, std::vector<Vec3>& vertices,
                      std::vector<uint32_t>& indices) {
    const GarageLayout G = garageLayout(plan, params);
    if (!G.ok) return false;
    buildGarage(G, params, baseY, false, nullptr, &vertices, &indices, nullptr);
    return true;
}

std::vector<ParkingStall> garageStallsOf(const Poly2& plan, const BuildingParams& params) {
    std::vector<ParkingStall> out;
    const GarageLayout G = garageLayout(plan, params);
    if (!G.ok) return out;
    std::vector<GarageStall> st;
    buildGarage(G, params, 0.0, false, nullptr, nullptr, nullptr, &st);
    for (const GarageStall& g : st) out.push_back({g.at, g.face, g.y});
    return out;
}

bool garagePortalOf(const Poly2& plan, const BuildingParams& params, Vec2& at, Vec2& out) {
    const GarageLayout G = garageLayout(plan, params);
    if (!G.ok) return false;
    at = G.at((G.portal0 + G.portal1) * 0.5, -G.hw);
    out = G.v * -1.0;
    return true;
}

// THE WAY TO EACH STALL (ADR-0736), from the same layout buildGarage draws and collides: in at the portal, across the
// ground to the ramp strip, up a ramp a level (every ramp rises along +u), off its top, round onto the aisle and back
// along it to the next ramp's foot, and so on to the stall's level; there along the aisle to beside the stall. The
// aisle runs between the front row and the row along the rail; the turn at each end of the strip has the strip's and
// the aisle's width (12 m and more) to come round in.
bool garageWaysOf(const Poly2& plan, const BuildingParams& params, Real baseY, Vec2& portal, Vec2& out, std::vector<GarageWay>& ways) {
    ways.clear();
    const GarageLayout G = garageLayout(plan, params);
    if (!G.ok) return false;
    portal = G.at((G.portal0 + G.portal1) * 0.5, -G.hw);
    out = G.v * -1.0;
    std::vector<GarageStall> st;
    buildGarage(G, params, 0.0, false, nullptr, nullptr, nullptr, &st);
    constexpr Real kGroundSkin = 0.03;   // (the ground deck's top over the base, as buildGarage lays it)
    constexpr Real kOffRamp = 3.0;       // past a ramp's top, onto the deck, before turning round
    constexpr Real kOntoRamp = 3.5;      // before a ramp's foot, where the turn onto it starts
    const Real rowAFront = -G.hw + 0.25 + 5.0, rowBFront = G.rowB > 0 ? G.s0 - 0.25 - G.rowB : G.s0;
    const Real ya = (rowAFront + rowBFront) * 0.5, ys = (G.s0 + G.s1) * 0.5, px = (G.portal0 + G.portal1) * 0.5;
    auto P = [&](Real x, Real y, Real h) { const Vec2 q = G.at(x, y); return Vec3(q.x, baseY + h, q.y); };
    auto levelOf = [&](Real y) {
        int best = 0;
        for (std::size_t k = 1; k < G.levels.size(); ++k)
            if (std::fabs(G.levels[k] - y) < std::fabs(G.levels[static_cast<std::size_t>(best)] - y)) best = static_cast<int>(k);
        return best;
    };
    for (const GarageStall& s : st) {
        GarageWay w;
        w.stall = s.at;
        w.face = s.face;
        w.y = baseY + s.y;
        const int L = levelOf(s.y);
        const Real sx = dot(s.at - G.c, G.u);
        w.via.push_back(P(px, -G.hw, kGroundSkin));
        w.via.push_back(P(px, ya, kGroundSkin));
        if (L > 0) {
            for (int k = 0; k < L; ++k) {
                const Real h0 = k == 0 ? kGroundSkin : G.levels[static_cast<std::size_t>(k)];
                // along the aisle to the ramp's foot (from the portal, or round from the last ramp's top), onto it
                w.via.push_back(P(-G.rampHalf - kOntoRamp, ya, h0));
                w.via.push_back(P(-G.rampHalf - kOntoRamp, ys, h0));
                w.via.push_back(P(-G.rampHalf, ys, h0));
                const Real h1 = G.levels[static_cast<std::size_t>(k + 1)];
                w.via.push_back(P(G.rampHalf, ys, h1));
                w.via.push_back(P(G.rampHalf + kOffRamp, ys, h1));
                w.via.push_back(P(G.rampHalf + kOffRamp, ya, h1));
            }
        }
        w.via.push_back(P(sx, ya, L == 0 ? kGroundSkin : G.levels[static_cast<std::size_t>(L)]));
        // (under the portal's lintel, and every level it drives on to the stall's: the lowest clear height of them)
        w.headroom = G.lintel;
        for (int k = 0; k <= L; ++k)
            if (const Real c = G.clearAt(static_cast<std::size_t>(k)); c > 0) w.headroom = std::min(w.headroom, c);
        ways.push_back(std::move(w));
    }
    return true;
}

// How far a balcony keeps from each side of its bay.
static constexpr Real kBalconySide = 0.35;
// The storey below runs on in front of this opening (a setback): it opens onto that roof, and needs no balcony.
static bool ontoDeck(const Poly2* below, const Face& fr, const BayOpening& o) {
    const Vec3 q = fr.at((o.wx0 + o.wx1) * 0.5, 0) + fr.n * 0.7;
    return below != nullptr && pointInPolygon(*below, Vec2(q.x, q.z));
}
// ONE FACE OF ONE STOREY IN A FACADE KIT (facade_kit.h): the layout's bays, each the kit's piece at its exact size. The
// grammar keeps what the rest of the engine reads: the panes (lit at night, a room behind them) and the door's place.
static void emitKitFace(BuildingMesh& out, const Face& fr, FacadeMode mode, const BuildingParams& p, const FacadeKit& kit,
                        const Vec3& wallColor, const KitStorey& ks) {
    const FacadeLayout L = facadeLayout(fr, mode, p);
    RenderMesh glass, glassLit;
    const Real paneIn = ks.full ? p.windowInset : 0.02;
    for (std::size_t b = 0; b < L.open.size(); ++b) {
        const BayOpening& o = L.open[b];
        const bool blank = !o.entrance && o.head - o.sill < 1e-3;
        const Real w = o.x1 - o.x0;
        const char* kind = blank ? "blank" : o.shopDoor ? "shop_door" : o.backDoor ? "back_door" : o.entrance ? "door"
                                 : L.retailish ? "shop" : "window";
        // (the bays run right to left as the street sees them: the first is the right-hand end)
        const bool rightEnd = b == 0, leftEnd = b + 1 == L.open.size();
        nlohmann::json args = kitDress(p, wallColor);
        args.update({{"w", kitMm(w)}, {"h", kitMm(fr.height)}, {"kind", kind},
                               {"x0", kitMm(o.x1 - o.wx1)}, {"x1", kitMm(o.x1 - o.wx0)}, {"sill", kitMm(o.sill)}, {"head", kitMm(o.head)},
                               {"rise", kitMm(o.rise)}, {"inset", kitMm(p.windowInset)}, {"depth", kitMm(interiorInset(p))},
                               {"quoins", p.quoins},
                               {"leaf", !p.openDoorway}, {"front", fr.n.x * p.faceDir.x + fr.n.z * p.faceDir.z > 0.5}, {"retail", L.retailish},
                               {"opens", o.balcony}, {"balcony", o.balcony && !ontoDeck(ks.below, fr, o) ? kitMm(kit.balcony) : 0}, {"balcony_side", kitMm(kBalconySide)},
                               {"storey", kit.byStorey ? ks.storey : std::min(ks.storey, 1)}, {"storeys", kit.byStorey ? ks.storeys : 2}, {"full", ks.full},
                               {"left_end", leftEnd}, {"right_end", rightEnd},
                               {"left", kitMm(leftEnd ? ks.mitreLeft : 0)}, {"right", kitMm(rightEnd ? ks.mitreRight : 0)},
                               {"variant", static_cast<int>(positionHash(fr.at((o.x0 + o.x1) * 0.5, 0)) % 4u)}});
        appendKitPiece(out, kit.bay, args, kitFrameOf(fr, fr.width - o.x1));
        if (blank) continue;
        if (o.entrance) {
            out.attaches.push_back({fr.at((o.wx0 + o.wx1) * 0.5, 0), fr.n,
                                    o.shopDoor ? "shopdoor" : o.backDoor ? "backdoor" : "entrance", o.wx1 - o.wx0, o.head});
            continue;
        }
        if (o.balcony && ks.full && p.openDoorway) continue;   // (its doors are hung: closedDoors, or a prefab's once its rooms are there)
        const bool lit = litWindow(fr.at(o.wx0, o.sill));
        RenderMesh& pane = lit ? glassLit : glass;
        const std::size_t v0 = pane.vertices.size();
        const Vec3 col = lit ? litPaneColour(glassGrey(), fr.at(o.wx0, o.sill), false) : glassGrey();
        const Vec3 in = fr.n * -paneIn;
        Vec2 arc[13], centre;
        const int narc = openingArc(o, arc, 12, &centre);
        const Real top = o.head - o.rise;
        MeshBuilder::emitQuad(pane, fr.at(o.wx0, o.sill) + in, fr.at(o.wx1, o.sill) + in, fr.at(o.wx1, top) + in, fr.at(o.wx0, top) + in, fr.n, col);
        for (int k = 0; k + 1 < narc; ++k)
            MeshBuilder::emitTri(pane, fr.at(centre.x, top) + in, fr.at(arc[k].x, arc[k].y) + in, fr.at(arc[k + 1].x, arc[k + 1].y) + in, fr.n, col);
        roomUV(pane, v0, fr);
    }
    appendGlassParts(out, glass, glassLit, ks.clearPanes);
}

BuildingMesh growSectionBuilding(const Section& section, const BuildingParams& params, Real baseY, FacadeDetail detail) {
    return growPlanBuilding(section.tessellate(), params, baseY, detail);
}

// THE OUTLINE's walls (FacadeDetail::Shape): the storeys, one wall as far up as the outline holds, to `topY` over the last.
// Where the outline turns or leans storey by storey (a twist, a bulge) the walls are ruled between every fourth. A deck
// closes the storeys below a setback (one too narrow to see over its own parapet is a lean in the wall instead), and an underside those that hang past the ones below. `skin`: the veil round the
// floors where there is one (skinSlices), which hides them.
static void emitShapeWalls(BuildingMesh& out, const std::vector<StoreyPlan>& storeys, const std::vector<Poly2>& skin,
                           const BuildingParams& params, const Vec3& wallColor, Real baseY, Real topY) {
    constexpr std::size_t kRuledStoreys = 4;
    constexpr Real kLedge = 1.5;   // metres a setback's corners move in before it has a deck of its own
    const std::size_t n = storeys.size();
    const auto veiled = [&](std::size_t k) { return k < skin.size() && skin[k].size() >= 3; };
    const auto outline = [&](std::size_t k) -> const Poly2& { return veiled(k) ? skin[k] : storeys[k].plan; };
    const auto foot = [&](std::size_t k) { return k < n ? baseY + storeys[k].y0 : topY; };
    const auto oneForm = [&](std::size_t a, std::size_t b) {
        return storeys[a].tier == storeys[b].tier && veiled(a) == veiled(b) && outline(a).size() == outline(b).size();
    };
    const auto leansTo = [&](const Poly2& lo, const Poly2& hi) {
        if (lo.size() != hi.size()) return false;
        for (std::size_t c = 0; c < lo.size(); ++c)
            if ((hi[c] - lo[c]).length() > kLedge) return false;
        return true;
    };
    const auto walls = [&](std::size_t k, const Poly2& lo, const Poly2& hi, Real y0, Real y1) {
        const bool glass = params.curtainWall || veiled(k);
        RenderMesh m;
        loftSlices(m, {lo, hi}, {y0, y1}, glass ? curtainGlassColour(params.glassTint, glassGrey()) : wallColor, false);
        appendToPart(out, glass ? PartId::Glass : params.wallPart, m);
    };
    for (std::size_t i = 0; i < n;) {
        const Poly2& at = outline(i);
        std::size_t j = i + 1;
        if (at.size() < 3) { i = j; continue; }
        while (j < n && oneForm(i, j) && samePlan(outline(j), at)) ++j;
        if (j == i + 1 && j < n && oneForm(i, j)) {   // it turns: ruled on, as far as it keeps turning
            while (j + 1 < n && j < i + kRuledStoreys && oneForm(i, j + 1) && !samePlan(outline(j + 1), outline(j))) ++j;
            walls(i, at, outline(j), foot(i), foot(j));
            i = j;
            continue;
        }
        if (j < n && leansTo(at, outline(j)) && veiled(i) == veiled(j)) {
            walls(i, at, outline(j), foot(i), foot(j));
            i = j;
            continue;
        }
        walls(i, at, at, foot(i), foot(j));
        if (j < n && outline(j).size() >= 3) {
            const Vec3 under = materialFor(PartId::Trim, wallColor).albedo;
            RenderMesh deck, soffit;
            MeshBuilder::emitPlanPrism(deck, at, {}, foot(j) - 0.1, foot(j), roofDeckColour(params), kFaceTop);
            appendToPart(out, PartId::Roof, deck);
            if (params.shape == BuildingShape::Pagoda) emitPagodaEave(out, at, foot(j), pagodaTile(params.seed));   // (its outline IS its eaves)
            if (!tierNestedIn(at, outline(j))) {
                MeshBuilder::emitPlanPrism(soffit, outline(j), {}, foot(j), foot(j) + 0.1, under, kFaceBottom);
                appendToPart(out, PartId::Trim, soffit);
            }
        }
        i = j;
    }
}

BuildingMesh growPlanBuilding(const Poly2& planIn, const BuildingParams& params,
                              Real baseY, FacadeDetail detail) {
    BuildingMesh out;
    // LOD1 (city-render-perf R2): the SAME plan, layout and massing decisions,
    // drawn flat — ornament elements are skipped, silhouette elements (roof
    // planes, parapet, steeple/spire/dome) are kept. Every `full &&` gate
    // below is this switch.
    const bool full = detail == FacadeDetail::Full;
    const bool caster = detail == FacadeDetail::Shadow;
    const bool shape = detail == FacadeDetail::Shape || caster;   // (the outline: emitShapeWalls, then the roof below)
    Poly2 plan = planIn;
    if (plan.size() < 3) return out;
    ensureCCW(plan);
    ProcRng rng(params.seed);
    const Vec3 wallColor = params.wallColor * (0.92 + 0.08 * rng.next());

    // Street-facing edge: the longest edge whose outward normal points most
    // toward faceDir — the door (and its awning/architrave) lands there.
    // Shared with growInterior (ADR-0080) so both agree on the front door.
    const std::size_t entranceEdge = entranceEdgeFor(plan, params);
    if (params.parkingDecks) {   // A PARKING GARAGE YOU CAN DRIVE INTO: decks, ramps, stalls (buildGarage)
        const GarageLayout G = garageLayout(plan, params);
        if (G.ok && !shape) {
            buildGarage(G, params, baseY, full, &out, nullptr, nullptr, nullptr);
            return out;
        }
    }
    std::vector<ShopRoomRect> shopRooms;   // (the shop rooms, once, for their walls' paint)
    bool shopRoomsDone = false;

    const FacadeKit* kit = facadeKit(params.facadeKit);   // (null: the grammar draws its own bays)
    // Swept cornice: three stepped courses following the CURRENT plan outline.
    auto sweptCornice = [&](const Poly2& pl, Real yTop, Real scale) {
        struct Tier { Real grow, h; };
        const Tier tiers[3] = {{0.10, 0.16}, {0.24, 0.18}, {0.34, 0.08}};
        // The band is a RING: emitPlanSlab filled the whole footprint, and
        // the hidden cap of the ground string course landed 5 cm ABOVE the
        // enterable interior's wood floor, burying it under untextured Trim
        // (the "second floor texture is black" play report — found by the
        // release test: the grey floor survived the interior's release).
        const Poly2 hole = offsetPlan(pl, 0.20);
        const bool holeOk = hole.size() == pl.size() && area(hole) > 1.0 &&
                            area(hole) < area(pl);
        Real yb = yTop;
        for (const Tier& t : tiers) {
            const Poly2 ring = offsetPlan(pl, -t.grow * scale);
            if (holeOk)
                emitPlanRing(out, ring, hole, yb + t.h * scale, t.h * scale,
                             PartId::Trim, params.trimColor);
            else
                emitPlanSlab(out, ring, yb + t.h * scale, t.h * scale,
                             PartId::Trim, params.trimColor);
            yb += t.h * scale;
        }
    };
    // Corner POSTS at every plan vertex: a square pier hiding the wall miter
    // (the floorplan counterpart of the box path's quoined arris). With quoins
    // on, the post alternates block heights like a quoin stack.
    auto cornerPosts = [&](const Poly2& pl, Real y0, Real h) {
        if (params.solidFacade || kit != nullptr) return;   // (a kit's bays turn the corner themselves)
        for (std::size_t i = 0; i < pl.size(); ++i) {
            Vec2 P = pl[i];
            Vec2 pPrev = pl[(i + pl.size() - 1) % pl.size()];
            Vec2 pNext = pl[(i + 1) % pl.size()];
            Vec2 d0 = normalize(P - pPrev), d1 = normalize(pNext - P);
            Vec2 n0(d0.y, -d0.x), n1(d1.y, -d1.x);
            Vec2 bis = n0 + n1;
            Real bl = bis.length();
            if (bl < 1e-6) continue;                       // straight-through vertex
            // Only REAL corners get a post: chord joints of a tessellated
            // CURVED plan edge (turn < ~33 deg) stay smooth, so a round tower
            // reads as a curve, not a ribbed drum.
            if (std::fabs(cross(d0, d1)) < (params.curtainWall ? 0.45 : 0.55))
                continue;
            bis = bis * (1.0 / bl);
            Vec2 side(-bis.y, bis.x);
            const Real half = 0.20, proud = 0.05;
            Vec3 r3(side.x, 0, side.y), f3(bis.x, 0, bis.y);
            if (params.curtainWall) {
                // A CORNER MULLION: the glass planes are inset 0.10 from each
                // face, so at a kinked vertex they don't meet — an open slit
                // into the hollow shell (device: "cutting holes into the
                // sides"). A metal post centred on the vertex closes the gap
                // and is what real curtain walls put there anyway.
                Scope s{Vec3(P.x, y0, P.y) - r3 * half - f3 * (half + 0.06),
                        {r3, Vec3(0, 1, 0), f3}, Vec3(half * 2, h, half * 2)};
                emitBox(out, s, PartId::Metal, Vec3(0.30, 0.31, 0.33));
                continue;
            }
            if (params.quoins) {
                const Real qh = 0.42, gap = 0.03;
                int k = 0;
                for (Real qy = y0; qy + qh <= y0 + h; qy += qh, ++k) {
                    Real w = (k & 1) ? half * 1.5 : half * 2.3;
                    Scope s{Vec3(P.x, qy, P.y) - r3 * (w * 0.5) - f3 * (half - proud),
                            {r3, Vec3(0, 1, 0), f3}, Vec3(w, qh - gap, half * 2)};
                    emitBox(out, s, PartId::Trim, params.trimColor);
                }
            } else {
                Scope s{Vec3(P.x, y0, P.y) - r3 * half - f3 * (half - proud),
                        {r3, Vec3(0, 1, 0), f3}, Vec3(half * 2, h, half * 2)};
                emitBox(out, s, PartId::Trim, params.trimColor * 0.92);
            }
        }
    };

    Real y = baseY;
    const Real gh = params.groundHeight;
    FacadeMode groundMode = params.solidFacade ? FacadeMode::Solid
                          : params.groundRetail ? FacadeMode::Retail
                                                : FacadeMode::Residential;
    // SIDE vehicle bays (attached garage / loading side): the widest non-
    // entrance edge roughly perpendicular to the street face carries them.
    std::size_t sideEdge = plan.size();   // invalid = none
    if (params.sideBays > 0) {
        Real bestLen = 3.4 * params.sideBays;
        for (std::size_t i = 0; i < plan.size(); ++i) {
            if (i == entranceEdge) continue;
            Vec2 a = plan[i], b = plan[(i + 1) % plan.size()];
            Vec2 d = b - a;
            const Real len = d.length();
            if (len < 1e-6 || len < bestLen) continue;
            Vec2 nrm(d.y / len, -d.x / len);
            if (std::fabs(nrm.x * params.faceDir.x + nrm.y * params.faceDir.z) >
                0.5)
                continue;   // faces the street or the rear, not a side
            bestLen = len;
            sideEdge = i;
        }
    }
    // Ground storey: one facade rect per plan edge; the door on the street edge.
    // retailStreetOnly (P3.c): storefronts only where the edge FACES the street
    // (normal within ~70 deg of faceDir); side/rear edges wear plain walls.
    for (std::size_t i = 0; i < plan.size() && !shape; ++i) {
        // VEHICLE BAYS claim the street edge outright (fire station, depot).
        if (i == entranceEdge && params.groundBays > 0) {
            emitBayFront(out, Face::ofEdge(plan, i, y, gh), params, wallColor, full && params.openDoorway);
            continue;
        }
        // A BIG BOX's back is its LOADING DOCKS: roller doors along the rear wall.
        if (params.bigBox && i != entranceEdge && i == rearEdgeOf(plan, params)) {
            BuildingParams sp = params;
            const Face dfr = Face::ofEdge(plan, i, y, gh);
            sp.groundBays = std::clamp(static_cast<int>(dfr.width / 14.0), 2, 6);
            emitBayFront(out, dfr, sp, wallColor, full && params.openDoorway);
            if (full && params.openDoorway)
                emitInsetSkin(out, plan, i, y, gh, interiorInset(params), interiorPaintFor(params), true);
            continue;
        }
        if (i == sideEdge) {
            BuildingParams sp = params;
            sp.groundBays = params.sideBays;
            emitBayFront(out, Face::ofEdge(plan, i, y, gh), sp, wallColor, full && params.openDoorway);
            // Enterable homes: the bay front is single-sided and its edge
            // skipped the inner shell -- from inside, a MISSING wall
            // (see-through to the world). A plain drywall pane seals it.
            if (full && params.openDoorway) {
                const Face gfr = Face::ofEdge(plan, i, y, gh);
                RenderMesh gi;
                const Vec3 goff = gfr.n * -interiorInset(params);
                const Vec3 gcol = interiorPaintFor(params);
                MeshBuilder::emitQuad(gi, gfr.at(0, 0) + goff,
                         gfr.at(gfr.width, 0) + goff,
                         gfr.at(gfr.width, gfr.height) + goff,
                         gfr.at(0, gfr.height) + goff, gfr.n * -1.0, gcol);
                MeshBuilder::emitQuad(gi, gfr.at(0, 0) + goff,
                         gfr.at(gfr.width, 0) + goff,
                         gfr.at(gfr.width, gfr.height) + goff,
                         gfr.at(0, gfr.height) + goff, gfr.n, gcol);
                appendToPart(out, PartId::Interior, gi);
            }
            continue;
        }
        FacadeMode mode = groundModeFor(plan, params, i, entranceEdge);
        (void)groundMode;
        // The stairwell hugs one wall; a window across its flights reads wrong from both sides, so its stretch of that wall
        // is blind (groundFace). A curtain wall's stair stands against a blank one.
        bool stairEdge = false;
        if (full && params.openDoorway && params.curtainWall && i != entranceEdge) {
            const InteriorLayout ilw =
                interiorLayout(plan, params, entranceEdge);
            stairEdge = ilw.hasStair && i == ilw.edge;
        }
        // ...except a campus hall's, whose quad door is in it: the facade lays it out blank but for that door
        if (mode == FacadeMode::StairDoor) stairEdge = false;
        // A PARTY WALL is the same blank wall, at every detail level (attached buildings).
        const bool party = i != entranceEdge && partyEdge(plan, params, i) && !partyDoorEdge(plan, params, i);
        if (stairEdge || party) {
            const Face bfr = Face::ofEdge(plan, i, y, gh);
            Vec2 o0, o1;
            if (party && partyOpenAt(plan, params, i, 0, o0, o1)) {
                // A WIDE OPENING (ADR-0180): the wall either side of the run, nothing across it
                emitBlankWallPieces(out, bfr, o0, o1, params.wallPart, wallColor);
                continue;
            }
            RenderMesh bw;
            MeshBuilder::emitQuad(bw, bfr.at(0, 0), bfr.at(bfr.width, 0),
                     bfr.at(bfr.width, bfr.height), bfr.at(0, bfr.height),
                     bfr.n, wallColor);
            appendToPart(out, params.wallPart, bw);
            if (full && params.openDoorway)
                emitInsetSkin(out, plan, i, y, gh, interiorInset(params), interiorPaintFor(params), true);
            continue;
        }
        // An enterable building's ground storey has CLEAR panes at Full
        // detail (the lobby shows from the street, the street from the lobby).
        const bool clearLobby = full && params.openDoorway;
        // A glass tower's STOREFRONT edges are shopfronts (the shops' glazing and doors), its other ground edges
        // its curtain wall.
        if (kit != nullptr) {
            KitStorey ks{0, params.floors + 1, 0, 0, full, clearLobby};
            kitMitres(plan, i, ks.mitreLeft, ks.mitreRight);
            emitKitFace(out, groundFace(plan, params, i, y, gh, entranceEdge), mode, params, *kit, wallColor, ks);
        } else if (params.curtainWall && mode != FacadeMode::Entrance && mode != FacadeMode::Retail)
            emitCurtainWallRect(out, Face::ofEdge(plan, i, y, gh), wallColor, detail, clearLobby, curtainStyleOf(params));
        else if (full)
            emitFacadeRect(out, groundFace(plan, params, i, y, gh, entranceEdge), mode, params, wallColor, clearLobby);
        else
            emitFlatFacadeRect(out, groundFace(plan, params, i, y, gh, entranceEdge), mode, params, wallColor);
        // THE SHOP SIGNS: over every shop on a storefront edge, a fascia board -- a dark backing, a lit face in
        // the trade's colour (it glows at night), and a line of letter blocks up close.
        if (mode == FacadeMode::Retail || mode == FacadeMode::Entrance) {
            const Face sfr = Face::ofEdge(plan, i, y, gh);
            const FacadeLayout SL = facadeLayout(sfr, mode, params);
            auto fasciaOf = [](uint8_t trade) { const TradeInfo* t = tradeById(trade); return t ? t->fascia : Vec3(0.9, 0.9, 0.9); };
            RenderMesh lit, letters;
            for (const ShopUnit& u : SL.shops) {
                const Real x0 = SL.open[static_cast<std::size_t>(u.b0)].x0 + 0.15;
                const Real x1 = SL.open[static_cast<std::size_t>(u.b1)].x1 - 0.15;
                // The fascia just above the storefront's glazing (kShopHead), below the uplight band at the
                // storey's head on a tall lobby storey.
                const Real yb = std::min(gh - 1.0, kShopHead + 0.12), yt = yb + 0.55, proud = 0.16;
                if (x1 - x0 < 1.0 || yb < human::DOOR_HEIGHT + 0.05) continue;
                const Vec3 X = normalize(sfr.h);
                emitBox(out, Scope{sfr.at(x0, yb), {X, Vec3(0, 1, 0), sfr.n}, Vec3(x1 - x0, yt - yb, proud)},
                        PartId::Trim, Vec3(0.10, 0.10, 0.11));
                const Vec3 o = sfr.n * (proud + 0.005);
                MeshBuilder::emitQuad(lit, sfr.at(x0 + 0.05, yb + 0.05) + o, sfr.at(x1 - 0.05, yb + 0.05) + o,
                         sfr.at(x1 - 0.05, yt - 0.05) + o, sfr.at(x0 + 0.05, yt - 0.05) + o, sfr.n,
                         fasciaOf(u.type));
                if (full) {   // the name: letter blocks centred on the board
                    const int nLetters = 4 + static_cast<int>((u.type * 3 + u.b0) % 5);
                    const Real lw = 0.22, gap = 0.06, total = nLetters * lw + (nLetters - 1) * gap;
                    const Real lx0 = (x0 + x1) * 0.5 - total * 0.5;
                    const Vec3 lo = sfr.n * (proud + 0.02);
                    for (int c = 0; c < nLetters && total < x1 - x0 - 0.3; ++c) {
                        const Real lx = lx0 + c * (lw + gap);
                        const Real lh = (c * 7 + u.type) % 3 == 0 ? 0.22 : 0.30;
                        MeshBuilder::emitQuad(letters, sfr.at(lx, yb + 0.10) + lo, sfr.at(lx + lw, yb + 0.10) + lo,
                                 sfr.at(lx + lw, yb + 0.10 + lh) + lo, sfr.at(lx, yb + 0.10 + lh) + lo, sfr.n,
                                 Vec3(0.12, 0.10, 0.10));
                    }
                }
            }
            appendToPart(out, PartId::LitBand, lit);
            appendToPart(out, PartId::Detail, letters);
        }
        // Enterable buildings (ADR-0080): back the one-sided exterior skin
        // with an inner face at -wallThickness so the room reads as a room,
        // not as a view through to the sky.
        if (full && params.openDoorway) {
            const Face ifr = groundFace(plan, params, i, y, gh, entranceEdge);
            if (params.curtainWall && mode != FacadeMode::Entrance && mode != FacadeMode::Retail) {
                emitInsetSkin(out, plan, i, y, gh, interiorInset(params),
                              Vec3(1, 1, 1), false, PartId::GlassClear);
            } else {
                const std::size_t v0 = partMesh(out, PartId::Interior).vertices.size();
                emitInnerWallRect(out, ifr, facadeLayout(ifr, mode, params),
                                  interiorInset(params), wallColor, plan,
                                  interiorPaintFor(params), params.curtainWall, true,
                                  params.windowInset);
                // A SHOP'S OUTSIDE WALLS in its own paint (the glazing wall, a corner unit's side): each vertex of
                // this skin takes the wall colour of the shop room just inside it (trades.h tradeInterior).
                if (params.groundRetail) {
                    if (!shopRoomsDone) { shopRooms = shopRoomsOf(plan, params, y); shopRoomsDone = true; }
                    RenderMesh& im = partMesh(out, PartId::Interior);
                    const Vec2 nIn(-ifr.n.x, -ifr.n.z);
                    auto paintOf = [&](const Vec2& at, Vec3& c) {
                        for (Real reach : {0.35, 0.9})
                            for (const ShopRoomRect& r : shopRooms)
                                if (pointInPolygon(r.rect, at + nIn * reach)) {
                                    c = tradeInterior(r.trade).walls[shopRoomDice(r.rect) % 3u];
                                    return;
                                }
                    };
                    for (std::size_t vi = v0; vi < im.vertices.size() && !shopRooms.empty(); ++vi)
                        paintOf(Vec2(im.vertices[vi].position.x, im.vertices[vi].position.z), im.vertices[vi].color);
                }
            }
        }
    }
    if (params.bigBox && !shape) emitBigBoxDress(out, plan, entranceEdge, y, gh, params, full);
    // The covered timber PORCH (bungalow/craftsman) — brings its own platform
    // and steps, so it replaces the classical entrance elements.
    if (full && params.porch) {
        const Face pfr = Face::ofEdge(plan, entranceEdge, y, gh);
        emitPorch(out, pfr, params, wallColor, entranceDoorX(pfr, params));
    } else
    // CLASSICAL entrance elements on the street face: a portico (colonnade +
    // entablature + pediment over porch steps) or bare entrance steps.
    if (full && (params.portico > 0 || params.entranceSteps)) {
        Face efr = Face::ofEdge(plan, entranceEdge, y, gh);
        if (params.portico > 0 && efr.width > 7.0)
            emitPortico(out, efr, params, params.portico, params.trimColor);
        else
{
            // under the door, and a house's no wider than its door wants (they ran half the front, five metres of them)
            const Real cx = entranceDoorX(efr, params);
            const bool home = params.residential && !params.groundRetail && params.floors <= 2;
            emitEntranceSteps(out, efr, cx, std::min({efr.width * 0.5, 2 * std::min(cx, efr.width - cx), home ? Real(2.4) : Real(5.0)}),
                              0.4, 1.4, PartId::Concrete, params.trimColor * 0.92, params.entranceDropBelow);
        }
    }
    if (!shape)
        emitPlanSlab(out, plan, y + 0.05, 0.1, PartId::Ground,
                     materialFor(PartId::Ground, wallColor).albedo);
    // Enterable ground storey (ADR-0080): close the room from above. A
    // ceiling underside at the storey head, with the stair well punched
    // through when one fits -- the hole comes from the same interiorLayout
    // the streamed interior will build its stair from, so they agree by
    // construction.
    if (full && params.openDoorway) {
        const CorePlan gcore = coreFor(plan, params, entranceEdge);
        std::vector<Poly2> holes;
        if (gcore.valid) holes = coreSlabHoles(gcore);   // the shafts (M5)
        else {
            // (the runs live in a local: a pointer into stairRuns' temporary read freed memory -- a zero corner in
            // the well hole, one run in three, found by the every-recipe census the day it was written)
            const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdge, storeyPlans(plan, params));
            if (const StairRun* ar = runArriving(runs, 1)) holes.push_back(ar->il.well);
        }
        if (params.bigBox == 6) holes = mallLevel(plan, params, 1).holes;   // the mall's atria, open to the floor above
        const Real cy = y + gh - 0.25;
        const Vec3 icol = materialFor(PartId::Interior, wallColor).albedo;
        RenderMesh ceil;
        MeshBuilder::emitPlanPrism(ceil, plan, holes, cy, cy + 0.25, icol, kFaceBottom);
        // Skirt the well rim (see growInterior): the ceiling's hole edge is
        // otherwise open between its underside and the slab above. Core
        // shafts get theirs 2 cm INSIDE the hole line: their walls stand on
        // the line once the interior streams in, and the skirt must neither
        // z-fight them then nor leave the holes open when seen from the
        // street before it does.
        if (gcore.valid) {
            std::vector<Poly2> inset;
            for (const Poly2& hole : holes) inset.push_back(offsetPolygonEdges(hole, std::vector<Real>(hole.size(), -0.02)));
            holes.swap(inset);
        }
        for (const Poly2& hole : holes) {   // both faces
            MeshBuilder::emitSkirt(ceil, hole, cy + 0.25, [cy](const Vec2&, const Vec2&) { return Vec2(cy, cy); }, icol, true);
            MeshBuilder::emitSkirt(ceil, hole, cy + 0.25, [cy](const Vec2&, const Vec2&) { return Vec2(cy, cy); }, icol);
        }
        appendToPart(out, PartId::Interior, ceil);
        RenderMesh woodFloor;
        // Floor tone varies per building (device: "different flooring
        // variety... a lighter wood floor"): deterministic from the seed,
        // 0.85 (dark walnut) .. 1.30 (light oak). Same derivation in
        // growInterior, so lobby and storeys match. Tile/carpet/marble
        // need their own surface bakes -- recorded in TECH_DEBT.
        const Real floorTone =
            0.85 + 0.45 * (((params.seed >> 4) & 0xffu) / 255.0);
        const Vec3 wcol = floorFinishFor(params).albedo * floorTone;
        Vec2 pd, pp;
        plankFrame(plan, pd, pp);
        const Real ptile =
            surfaceWorldTileSize(RenderMaterial::Surface::WoodSiding);
        const Vec2 uvOrigin = plan[0];
        // The HOISTWAYS are pits in this sheet (Glenn's third walk, 2026-09-15:
        // "the shaft and cab are still messed up" — the lobby's wood ran
        // straight into the hoistway and over the cab's floor, so an open
        // cab read as an empty shaft with the lobby floor inside it). The
        // stairwells keep the wood: their flights start from the lobby floor.
        std::vector<Poly2> pits;
        {
            const CorePlan ocore = coreFor(plan, params, entranceEdge);
            if (ocore.valid)
                for (const CoreShaft& hw : ocore.hoistways) pits.push_back(hw.rect());
        }
        // the sheet 2.5 cm thick, its boards along the grain; its edge band shows at the doorway where the overlay's
        // cut edge would be a paper line
        MeshBuilder::emitPlanPrism(woodFloor, plan, pits, y + 0.045, y + 0.07, wcol, kFaceTop);
        MeshBuilder::projectUV(woodFloor, 0, Vec3(uvOrigin.x, 0, uvOrigin.y), Vec3(pd.x, 0, pd.y) * (1.0 / ptile),
                               Vec3(pp.x, 0, pp.y) * (1.0 / ptile));
        MeshBuilder::emitSkirt(woodFloor, plan, y + 0.07, [y](const Vec2&, const Vec2&) { return Vec2(y + 0.045, y + 0.045); }, wcol);
        for (Vertex& v : woodFloor.vertices)
            v.tangent = Vec3(pd.x, 0, pd.y);
        appendToPart(out, floorFinishPartFor(params), woodFloor);
    }
    // Base course wraps the plan (skipping the door edge).
    if (full && params.baseCourse) {
        const Real bh = std::min(Real(0.45), gh * 0.12);
        RenderMesh band;
        for (std::size_t i = 0; i < plan.size(); ++i) {
            if (i == entranceEdge && params.walkableGround) continue;
            Face fr = Face::ofEdge(plan, i, y, bh);
            Vec3 ov = fr.n * 0.1;
            MeshBuilder::emitQuad(band, fr.at(0, 0) + ov, fr.at(fr.width, 0) + ov,
                     fr.at(fr.width, bh) + ov, fr.at(0, bh) + ov, fr.n,
                     params.trimColor * 0.8);
            MeshBuilder::emitQuad(band, fr.at(0, bh) + ov, fr.at(fr.width, bh) + ov,
                     fr.at(fr.width, bh), fr.at(0, bh), fr.v, params.trimColor * 0.8);
        }
        appendToPart(out, PartId::Trim, band);
    }
    if (full && params.stringCourse) sweptCornice(plan, y + gh - 0.32, 1.0);
    if (full) cornerPosts(plan, y, gh);
    y += gh;

    // Upper floors; setbacks shrink the plan per tier (base/shaft/capital),
    // each transition capped by a roof slab + a swept cornice. The storey
    // stack itself comes from storeyPlans (ADR-0080) so the streamed
    // interior can never disagree with the exterior about where a floor is;
    // this loop draws the SAME sequence it always drew (the mesh-hash census
    // in test_building_lod is the byte-identity witness).
    BuildingParams upper = params;
    upper.pilasters = false;
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    // THE CORE'S ENCLOSURE at full height, permanent (skyscrapers v2 M5,
    // Glenn's walk 2026-09-14): the shaft walls of every storey ride in the
    // exterior mesh, so the stairwells and hoistways are closed rooms from
    // the lobby, from a stairwell looking down and from a riding cab no
    // matter which storeys the interior has streamed. The streamed interior
    // adds their colliders, the flights, landings and doors.
    CorePlan ecore;   // the core, when the building is enterable and one fits; the roof exit below reads it too
    if (full && params.openDoorway && wantsCore(params)) {
        ecore = coreFor(plan, params, entranceEdge);
        if (ecore.valid) {
            CoreMeshes cm;
            // EVERY storey, the top one included: storeyPlans returns
            // floors + 1 entries (the ground storey is entry 0), and stopping
            // at `floors` left the topmost floor with no shaft walls at all —
            // collision but nothing drawn, so the cab and the stair showed
            // through (Glenn, 2026-09-15: "elevator housing... inside out or
            // missing").
            for (int i = 0; i < static_cast<int>(storeys.size()); ++i)
                emitCoreShaftWalls(cm, nullptr, ecore, storeys[static_cast<std::size_t>(i)], baseY, params);
            appendToPart(out, PartId::Interior, cm.drywall);
        }
    }
    // THE SHAFTS RUN THROUGH every slab the storeys below lay across the plan -- a setback's cap, an overhang's plate,
    // a turned storey's band, the wave's plate, a parking deck (Glenn, 2026-10-28: "the hole for the floor doesn't get
    // cut and you end up going through a plane of geometry")
    const std::vector<Poly2> shaftHoles = ecore.valid ? coreSlabHoles(ecore) : std::vector<Poly2>{};
    const std::vector<StairRun> stairs = stairRuns(plan, params, entranceEdge, storeys);   // the blank stair walls up the tiers
    Poly2 cur = plan;
    Real tierY0 = y;
    bool ruledUp = false;   // the storey below drew its glass ruled up to this storey's outline
    const std::vector<Poly2> plates = skinPlates(plan, params);   // (the Wave's, or any form's with skin & 2)
    for (int i = 0; i < params.floors && !shape; ++i) {
        const StoreyPlan& sp = storeys[static_cast<std::size_t>(i) + 1];
        if (i > 0 && sp.tier != storeys[static_cast<std::size_t>(i)].tier && params.shape == BuildingShape::Pagoda) {
            // A PAGODA'S TIER: the one below capped and roofed by its flared eave, no parapet.
            emitPlanSlab(out, cur, y - 0.05, 0.2, PartId::Roof,
                         roofDeckColour(params), shaftHoles);
            emitPagodaEave(out, cur, y, pagodaTile(params.seed));
            if (full) cornerPosts(cur, tierY0, y - tierY0);
            cur = sp.plan;
            tierY0 = y;
        } else if (i > 0 && sp.tier != storeys[static_cast<std::size_t>(i)].tier) {
            // A setback landed at this floor: cap the tier below.
            const Poly2 deck = offsetPlan(cur, 0.06);   // (behind the wall's face, as the main roof's)
            emitPlanSlab(out, deck.size() == cur.size() ? deck : cur, y - 0.05, 0.2, PartId::Roof,
                         roofDeckColour(params), shaftHoles);
            bool flushFace = false;
            (void)exposedRuns(cur, sp.plan, flushFace);
            if (full && params.stringCourse && !params.curtainWall && !flushFace)
                sweptCornice(cur, y - 0.4, 1.0);   // a cornice rings a setback; a flush face runs on unbroken
            if (full) cornerPosts(cur, tierY0, y - tierY0);
            bool flush = false;
            const std::vector<ExposedRun> runs = exposedRuns(cur, sp.plan, flush);
            // AN OVERHANG (mass_stack.h, Relation::Support -- the Stack envelope's slid modules): the tier above
            // hangs past the one below. Its floor plate is drawn whole, the underside the SOFFIT over the street;
            // the parapet below keeps to the runs outside the plate (a ring would run through the room above).
            const bool overhang = !tierNestedIn(cur, sp.plan) && area(sp.plan) > 1.0;
            if (!flush && !overhang)
                emitPlanParapet(out, offsetPlan(cur, 0.02), y, 0.55,
                                kit != nullptr ? wallColor : materialFor(PartId::Trim, wallColor).albedo,
                                kit != nullptr ? params.wallPart : PartId::Trim,   // (a kit's ledge is its wall, carried up)
                                kit != nullptr ? params.trimColor * 0.85 : materialFor(PartId::Trim, wallColor).albedo * 0.9);
            else
                for (const ExposedRun& r : (overhang ? runsOutside(runs, sp.plan) : runs))
                    emitParapetRun(out, r.a, r.b, y, 0.55, materialFor(PartId::Trim, wallColor).albedo,
                                   PartId::Trim, materialFor(PartId::Trim, wallColor).albedo * 0.9);
            if (overhang)
                emitPlanSlab(out, sp.plan, y, 0.4, PartId::Trim, materialFor(PartId::Trim, wallColor).albedo * 0.9, shaftHoles);
            cur = sp.plan;
            tierY0 = y;
        } else if (i > 0 && !samePlan(sp.plan, cur)) {
            // A TURNED OR SCALED STOREY (mass_stack.h: a keyed transform in the entry -- the Twist envelope): no
            // setback. Where the outlines match corner for corner the glass below was RULED up to this outline
            // (ruledUp), one continuous skin, and nothing closes the seam but the spandrel. Where they do not (an
            // implicit form's own contours) a SLAB BAND, the union of the two outlines, closes it: its top the ledge
            // where the storey below sticks out, its underside the soffit where this one does.
            if (full) cornerPosts(cur, tierY0, y - tierY0);
            if (!(ruledUp && sp.plan.size() == cur.size())) {
                const Poly2 band = Section::fromLot(cur).unite(Section::fromLot(sp.plan)).tessellate();
                emitPlanSlab(out, band.size() >= 3 ? band : sp.plan, y, 0.3, PartId::Trim,
                             materialFor(PartId::Trim, wallColor).albedo * 0.9, shaftHoles);
            }
            cur = sp.plan;
            tierY0 = y;
        }
        const Real fh = params.floorHeight;
        // THE WAVE'S PLATE at this storey's floor line: the field's contour, a slab running past the glass
        if (!plates.empty() && plates[static_cast<std::size_t>(i) + 1].size() >= 3) {
            const Poly2& plate = plates[static_cast<std::size_t>(i) + 1];
            emitPlanSlab(out, plate, y + 0.02, 0.3, PartId::Concrete,
                         Vec3(0.80, 0.79, 0.76), shaftHoles);   // (pale concrete: the plate reads against the glass, as Aqua's do)
            if (full) emitPlateRailings(out, plate, cur, y + 0.32);   // a railing where the plate runs past the glass
        }
        // THE CEILING'S OUTLINE: the storey above's, when it continues this tier on an outline with the same
        // corners (a twist, a bulge, a lean): the glass is ruled up to it. The top storey, or a setback, or a
        // storey whose outline is the same: flat, as before.
        const Poly2* ceiling = nullptr;
        if (params.curtainWall && i + 2 < static_cast<int>(storeys.size())) {
            const StoreyPlan& above = storeys[static_cast<std::size_t>(i) + 2];
            if (above.tier == sp.tier && above.plan.size() == cur.size() && !samePlan(above.plan, cur)) ceiling = &above.plan;
        }
        ruledUp = ceiling != nullptr;
        auto edgeFace = [&](std::size_t e) { return ceiling ? Face::ofEdgeRuled(cur, *ceiling, e, y, fh) : Face::ofEdge(cur, e, y, fh); };
        const StairRun* stairOn = params.openDoorway ? runOn(stairs, i + 1) : nullptr;
        auto wallFace = [&](std::size_t e) { return upperFace(cur, stairOn, e, y, fh); };   // (blind where the stair climbs)
        const bool plant = mechanicalStorey(params, i + 1);
        for (std::size_t e = 0; e < cur.size(); ++e) {
            if (plant) {
                const Vec3 blade = params.curtainWall ? curtainMullionColour(params.mullionTone) * 1.2 : wallColor * 0.8;
                emitLouvreBand(out, Face::ofEdge(cur, e, y, fh), blade, full);
                continue;
            }
            if (full && params.parkingDecks && !params.curtainWall) {
                emitParkingDeckRect(out, Face::ofEdge(cur, e, y, fh), upper,
                                    wallColor);
                continue;
            }
            if (partyEdge(cur, params, e, i + 1)) {   // a party wall: blank to the roof, or to the lower neighbour's
                const Face bfr = Face::ofEdge(cur, e, y, fh);
                Vec2 o0, o1;
                if (partyOpenAt(cur, params, e, i + 1, o0, o1)) { emitBlankWallPieces(out, bfr, o0, o1, params.wallPart, wallColor); continue; }
                RenderMesh bw;
                MeshBuilder::emitQuad(bw, bfr.at(0, 0), bfr.at(bfr.width, 0), bfr.at(bfr.width, bfr.height),
                         bfr.at(0, bfr.height), bfr.n, wallColor);
                appendToPart(out, params.wallPart, bw);
                continue;
            }
            if (params.curtainWall && linkEdge(cur, params, e, i + 1) >= 0) {
                // a LINK on this face (cells.h, ADR-0179): the doorway through, and the bridge out from it
                bool drawn = false;
                for (const LinkDoor& ld : linkDoors(cur, params, i + 1, baseY))
                    if (ld.edge == e) { emitLinkDoorway(out, Face::ofEdge(cur, e, y, fh), ld, params, wallColor, detail); drawn = true; }
                if (drawn) continue;
            }
            if (kit != nullptr && !params.curtainWall) {
                KitStorey ks{i + 1, params.floors + 1, 0, 0, full, false};
                ks.below = &storeys[static_cast<std::size_t>(i)].plan;
                kitMitres(cur, e, ks.mitreLeft, ks.mitreRight);
                emitKitFace(out, wallFace(e), FacadeMode::Residential, upper, *kit, wallColor, ks);
                continue;
            }
            if (params.curtainWall)
                emitCurtainWallRect(out, edgeFace(e), wallColor,
                                    detail, false, curtainStyleOf(params));
            else if (full)
                emitFacadeRect(out, wallFace(e), params.solidFacade ? FacadeMode::Solid : FacadeMode::Residential, upper, wallColor);
            else
                emitFlatFacadeRect(out, wallFace(e), params.solidFacade ? FacadeMode::Solid : FacadeMode::Residential, upper, wallColor);
            // BALCONIES on street-facing edges, second storey and up.
            if (full && params.balconies && !params.curtainWall &&
                !params.solidFacade && i >= 1) {
                Vec2 a = cur[e], b2 = cur[(e + 1) % cur.size()];
                Vec2 d = b2 - a;
                const Real len = d.length();
                if (len > 2.4) {
                    Vec2 nrm(d.y / len, -d.x / len);
                    if (nrm.x * params.faceDir.x + nrm.y * params.faceDir.z >
                        0.3)
                        emitBalconyRun(out, wallFace(e), params);
                }
            }
        }
        // Parking storeys read as DECKS, not holes: a slab per level.
        if (params.parkingDecks && !params.curtainWall)
            emitPlanSlab(out, cur, y + 0.02, 0.12, PartId::Concrete,
                         wallColor * 0.92, shaftHoles);
        if (i == params.floors / 2) {
            Face ff = Face::ofEdge(cur, entranceEdge % cur.size(), y, fh);
            out.attaches.push_back({ff.at(ff.width * 0.5, fh * 0.5), ff.n, "facade"});
        }
        y += fh;
    }
    if (full) cornerPosts(cur, tierY0, y - tierY0);
    if (params.fireEscape && !shape) emitFireEscape(&out, nullptr, plan, params, baseY, full);
    // THE VEIL (envelope.h, skin & 1): the form as a second glass skin round the straight floors, from the base
    // storeys' roof to the top, ruled storey to storey; scenery, not a collider -- the floors' glass is the wall.
    const std::vector<Poly2> skin = skinSlices(plan, params);
    if (!shape) emitSkin(out, skin, storeys, baseY, params, detail);
    else if (!storeys.empty()) {
        cur = storeys.back().plan;
        y = baseY + storeys.back().y0 + storeys.back().h;
    }

    // ROOF (P3.c): a Gable/Hip pitched roof over a rect-ish top plan — the
    // residential silhouette — else the flat deck + parapet + crown.
    OBB2 topObb = orientedBoundingBox(cur);
    const bool rectish =
        area(cur) > 0.85 * (4 * topObb.half[0] * topObb.half[1]);
    const bool sawtooth =
        params.roofStyle == BuildingParams::RoofStyle::Sawtooth && rectish;
    const bool pitched =
        !sawtooth && params.roofStyle != BuildingParams::RoofStyle::Flat &&
        params.roofStyle != BuildingParams::RoofStyle::Sawtooth && rectish && pitchedRoofFits(cur, params);
    Real roofRise = 0;
    if (shape) {   // (a parapet is under a pixel deep where this is seen: the walls run up to its top, and the roof lies there)
        const Real top = y + (sawtooth || pitched || caster ? Real(0) : std::max(Real(0), params.parapet));
        emitShapeWalls(out, storeys, skin, params, wallColor, baseY, top);
        RenderMesh deck;
        const Poly2& over = skin.size() == storeys.size() && skin.back().size() >= 3 ? skin.back() : cur;
        if (over.size() >= 3) MeshBuilder::emitPlanPrism(deck, over, {}, top - 0.1, top, roofDeckColour(params), kFaceTop);
        appendToPart(out, PartId::Roof, deck);
    }
    if (sawtooth) {
        // The factory roof: a ceiling deck, then the north-light teeth.
        if (full && params.stringCourse && !params.curtainWall)
            sweptCornice(cur, y - 0.30, 0.7);
        if (!shape)
            emitPlanSlab(out, cur, y + 0.02, 0.15, PartId::Roof,
                         roofDeckColour(params));
        roofRise = emitSawtoothRoof(out, cur, y, params, wallColor);
    } else if (pitched) {
        // A modest eaves cornice band, then a thin ceiling deck under the roof.
        const bool kitEaves = kit != nullptr && !kit->eaves.empty() && !shape;
        if (full && params.stringCourse && !params.curtainWall && !kitEaves) sweptCornice(cur, y - 0.30, 0.7);
        if (!shape) emitPlanSlab(out, cur, y + 0.03, 0.15, PartId::Roof, materialFor(PartId::Roof, wallColor).albedo);
        const PitchedRoof pr = emitPitchedRoof(out, cur, y, params, wallColor, !shape);
        if (kitEaves)   // the kit's rafter feet or cornice, wall by wall under the eaves
            for (std::size_t e = 0; e < pr.eave.size(); ++e) {
                if (pr.eave[e] < 0.1) continue;
                const Face cf = Face::ofEdge(pr.walls, e, y, 1.0);
                Real left = 0, right = 0;
                kitMitres(pr.walls, e, left, right);
                nlohmann::json args = kitDress(params, wallColor);
                args.update({{"w", kitMm(cf.width)}, {"pitch", kitMm(pr.pitch)}, {"over", kitMm(pr.eave[e])}, {"drop", kitMm(y - baseY)},
                             {"left", kitMm(left)}, {"right", kitMm(right)}, {"full", full}});
                appendKitPiece(out, kit->eaves, args, kitFrameOf(cf));
            }
        if (kit != nullptr && !kit->gable.empty())   // the triangle of wall at each open end
            for (std::size_t e = 0; e < pr.eave.size(); ++e) {
                if (pr.eave[e] >= 0.1 || partyEdge(pr.walls, params, e)) continue;
                const Face cf = Face::ofEdge(pr.walls, e, y, 1.0);
                Real left = 0, right = 0;
                kitMitres(pr.walls, e, left, right);
                nlohmann::json args = kitDress(params, wallColor);
                args.update({{"w", kitMm(cf.width)}, {"pitch", kitMm(pr.pitch)}, {"over", 0.4}, {"left", kitMm(left)}, {"right", kitMm(right)}, {"full", full}});
                appendKitPiece(out, kit->gable, args, kitFrameOf(cf));
            }
        const Real rise = pr.rise, rh = pr.halfRidge;
        const Vec3 up(0, 1, 0), C(pr.mid.x, y, pr.mid.y), r3(pr.along.x, 0, pr.along.y), f3(-pr.along.y, 0, pr.along.x);
        roofRise = rise;
        // CHIMNEY: a masonry stack through the slope near the ridge, offset
        // along the ridge so it reads against the sky.
        if (params.chimney && !shape) {
            const Real cu = rh * 0.55;
            Vec3 cc = C + r3 * cu;
            const Vec3 brick(0.42, 0.24, 0.18);
            const Real chTop = y + rise + 0.85;
            emitBox(out, Scope{Vec3(cc.x, y - 0.6, cc.z) - r3 * 0.42 - f3 * 0.42,
                               {r3, up, f3}, Vec3(0.84, chTop - (y - 0.6), 0.84)},
                    PartId::Brick, brick);
            emitBox(out, Scope{Vec3(cc.x, chTop, cc.z) - r3 * 0.52 - f3 * 0.52,
                               {r3, up, f3}, Vec3(1.04, 0.16, 1.04)},
                    PartId::Trim, params.trimColor * 0.8);
        }
        // STEEPLE (churches): the bell tower rises through the roof at the
        // ridge end nearest the entrance.
        if (params.steeple) {
            Vec2 em = (plan[entranceEdge] +
                       plan[(entranceEdge + 1) % plan.size()]) * 0.5;
            const Real side =
                dot(em - pr.mid, pr.along) >= 0 ? 1.0 : -1.0;
            Vec3 cS = C + r3 * (side * rh * 0.7);
            const Real towerTop =
                emitSteeple(out, cS, r3, f3, y - 1.2, y + rise, params,
                            wallColor);
            roofRise = std::max(roofRise, towerTop - y);
        }
    } else {
        if (full && params.stringCourse && !params.curtainWall && (kit == nullptr || kit->crown.empty())) sweptCornice(cur, y - 0.45, 1.25);
        // THE ROOF EXIT (architectural toolkit, issue #105, step 1): where the core reaches the roof, the slab
        // is cut through over the stairs' shafts (the mesh library's plan prism walls the cuts) and the core's
        // BULKHEAD stands on the deck over the core, its stair doors opening onto the roof -- a real door, not
        // the crown's painted one. Full detail only: the LOD twin keeps its whole slab.
        const bool roofExit = full && ecore.valid && coreReachesRoof(params);
        if (roofExit) {
            RenderMesh slab;
            const Poly2 deck = params.parapet > 0 ? offsetPlan(cur, 0.06) : cur;
            MeshBuilder::emitPlanPrism(slab, deck.size() == cur.size() ? deck : cur, coreRoofHoles(ecore), y - 0.15, y + 0.05,
                                       roofDeckColour(params));
            appendToPart(out, PartId::Roof, slab);
            CoreMeshes bk;
            emitCoreBulkhead(bk, nullptr, ecore, y + 0.05, params, true);
            appendToPart(out, PartId::Interior, bk.drywall);
            appendToPart(out, kit != nullptr ? params.wallPart : PartId::Trim, bk.shell);
            appendToPart(out, PartId::Roof, bk.lid);
        } else if (!shape) {
            // (behind the parapet: at the plan's own edge its rim showed through the wall as a ragged dark strip)
            const Poly2 deck = params.parapet > 0 ? offsetPlan(cur, 0.06) : cur;
            emitPlanSlab(out, deck.size() == cur.size() ? deck : cur, y + 0.05, 0.2, PartId::Roof,
                         roofDeckColour(params));
        }
        if (params.parapet > 0 && (!shape || caster)) {
            // The lip continues the FACADE material (a brick building has a
            // brick parapet) with a trim coping; glass/solid facades keep the
            // whole lip in trim so the ring doesn't read as floating cladding.
            const bool plainLip = params.curtainWall || params.solidFacade;
            emitPlanParapet(out, cur, y, params.parapet + 0.05,
                            plainLip ? materialFor(PartId::Trim, wallColor).albedo
                                     : wallColor,
                            plainLip ? PartId::Trim : params.wallPart,
                            kit != nullptr ? params.trimColor * 0.85 : materialFor(PartId::Trim, wallColor).albedo * 0.9);
        }
        if (kit != nullptr && !kit->crown.empty() && !shape)   // the kit's cornice, edge by edge, mitred at the corners
            for (std::size_t e = 0; e < cur.size(); ++e) {
                const Face cf = Face::ofEdge(cur, e, y, 1.0);
                Real left = 0, right = 0;
                kitMitres(cur, e, left, right);
                nlohmann::json args = kitDress(params, wallColor);
                args.update({{"w", kitMm(cf.width)}, {"bay", kitMm(cf.width / std::max(1, static_cast<int>(std::lround(cf.width / params.bayWidth))))},
                             {"parapet", kitMm(params.parapet)}, {"left", kitMm(left)}, {"right", kitMm(right)}, {"full", full}});
                appendKitPiece(out, kit->crown, args, kitFrameOf(cf));
            }
        // NIGHT DRESSING of a tall roof (skyscrapers v2 M4, step 2): the
        // things that give a real skyline its colours after dark. All of it
        // is lit glass with a per-building TINT in the vertex colour
        // (FLAG_EMISSIVE_VERTEX_TINT), deterministic from the roof's position,
        // and emitted for both LOD tiers — at night the skyline IS these.
        //  - a CROWN BAND under the coping on towers of 15+ floors (curtain
        //    walls from 12): white, amber, blue, red, green or purple, or none;
        //  - AVIATION BEACONS: red lamps at the roof corners of any building
        //    over 61 m (flashing — PartId::Beacon), and a steady second ring at
        //    mid-height past 120 m;
        //  - a SIGNAGE BOX high on one face of a curtain-wall tower.
        if (cur.size() >= 3 && params.floors >= 12 && !shape) {
            const Vec2 rc = centroid(cur);
            const uint32_t nh = positionHash(Vec3(rc.x, y, rc.y) + Vec3(0.71, 0.29, 0.13));
            const Real u = static_cast<Real>(nh & 0xffu) / 255.0;
            RenderMesh lit;
            const Vec3 up(0, 1, 0);
            const bool tall = params.floors >= 15 || (params.curtainWall && params.floors >= 12);
            // The crown: the lighting spec's colour when authored, else the
            // hash's pick (none 30 %, white 25 %, amber 15 %, blue 10 %, red
            // 8 %, green 6 %, purple 6 %).
            static const Vec3 crownColours[7] = {{1.0, 0.97, 0.90}, {1.0, 0.97, 0.90}, {1.0, 0.75, 0.35},
                                                 {0.45, 0.60, 1.0}, {1.0, 0.25, 0.20}, {0.30, 1.0, 0.50},
                                                 {0.75, 0.40, 1.0}};
            int crownPick = 0;   // 0 none, 1..6 white..purple
            if (params.crown != 0) crownPick = params.crown == 1 ? 0 : std::min(6, static_cast<int>(params.crown) - 1);
            else if (u >= 0.94) crownPick = 6;
            else if (u >= 0.88) crownPick = 5;
            else if (u >= 0.80) crownPick = 4;
            else if (u >= 0.70) crownPick = 3;
            else if (u >= 0.55) crownPick = 2;
            else if (u >= 0.30) crownPick = 1;
            if (tall && crownPick > 0) {
                const Vec3 crown = crownColours[crownPick];
                const Real bandH = 0.5, bandY = y + 0.05 + std::max(Real(0.6), params.parapet) - 0.7;
                for (std::size_t e = 0; e < cur.size(); ++e) {
                    const Face fr = Face::ofEdge(cur, e, bandY, bandH);
                    const Vec3 o = fr.n * 0.03;
                    MeshBuilder::emitQuad(lit, fr.at(0, 0) + o, fr.at(fr.width, 0) + o,
                             fr.at(fr.width, bandH) + o, fr.at(0, bandH) + o, fr.n, crown);
                }
            }
            if (y >= 61.0) {
                // Pure red: with the glow's gain the tint's green and blue
                // would read as pink-white once tonemapped (Glenn, 2026-09-14).
                const Vec3 red(1.0, 0.04, 0.02);
                // Every lamp FLASHES (the Beacon part, gated by BeaconBlink at
                // runtime) and wears two translucent spheres — a bulb
                // (BeaconGlow) and a fainter, larger haze (BeaconHaze) — so the
                // light reads as a glow at any distance.
                RenderMesh bulb, haze;
                auto sphere = [&](RenderMesh& m, const Vec3& c, Real r) {
                    // An octahedron subdivided twice and pushed onto the sphere:
                    // 128 faces, smooth enough at arm's length on the roof.
                    const Vec3 ax[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
                    auto tri = [&](const Vec3& a, const Vec3& b, const Vec3& d) {
                        const Vec3 A = c + a * r, B = c + b * r, D = c + d * r;
                        MeshBuilder::emitTri(m, A, B, D, normalize(cross(B - A, D - A)), red);
                    };
                    auto quarter = [&](const Vec3& a, const Vec3& b, const Vec3& d) {
                        const Vec3 ab = normalize(a + b), bd = normalize(b + d), da = normalize(d + a);
                        tri(a, ab, da); tri(ab, b, bd); tri(da, bd, d); tri(ab, bd, da);
                    };
                    auto face = [&](const Vec3& a, const Vec3& b, const Vec3& d) {
                        const Vec3 ab = normalize(a + b), bd = normalize(b + d), da = normalize(d + a);
                        quarter(a, ab, da); quarter(ab, b, bd); quarter(da, bd, d); quarter(ab, bd, da);
                    };
                    const Vec3 &px = ax[0], &nx = ax[1], &py = ax[2], &ny = ax[3], &pz = ax[4], &nz = ax[5];
                    face(py, pz, px); face(py, px, nz); face(py, nz, nx); face(py, nx, pz);
                    face(ny, px, pz); face(ny, nz, px); face(ny, nx, nz); face(ny, pz, nx);
                };
                auto beacon = [&](const Vec2& v, const Vec2& toward, Real by) {
                    const Vec2 pin = v + normalize(toward - v) * 0.35;
                    const Vec3 o(pin.x - 0.2, by, pin.y - 0.2);
                    emitBox(out, Scope{o, {Vec3(1, 0, 0), up, Vec3(0, 0, 1)}, Vec3(0.4, 0.5, 0.4)},
                            PartId::Beacon, red);
                    const Vec3 c(pin.x, by + 0.25, pin.y);
                    // The runtime's handle on the lamp (BeaconLightSystem: the
                    // far sprite and the near point light).
                    out.attaches.push_back({c, up, "beacon"});
                    // The near-tier spheres ride the Full mesh only: the far
                    // tier is the sprite's.
                    if (full) {
                        sphere(bulb, c, 0.5);
                        sphere(haze, c, 1.1);
                    }
                };
                // At most SIX lamps per ring: a round plan's two dozen corners
                // would wear a crown of beacons (the skyline frame showed it).
                auto ring = [&](const Poly2& poly, const Vec2& toward, Real by) {
                    const std::size_t n = poly.size();
                    const std::size_t step = n <= 6 ? 1 : (n + 5) / 6;
                    for (std::size_t i = 0; i < n; i += step) beacon(poly[i], toward, by);
                };
                ring(cur, rc, y + 0.05 + params.parapet);
                if (y >= 120.0) {
                    // The mid ring sits on the TIER at half height, not the
                    // base plan: above a setback the base's corners hang in
                    // the air (Glenn: "some of the lights float too far away").
                    const int midFloor = static_cast<int>((y * 0.5 - params.groundHeight) / std::max(Real(1), params.floorHeight)) + 1;
                    const std::vector<MassTier> midTiers = massStack(plan, params);   // owns the plans midPlan points into
                    const Poly2* midPlan = &plan;
                    for (const MassTier& t : midTiers)
                        if (t.floor0 <= midFloor && t.plan.size() >= 3) midPlan = &t.plan;
                    ring(*midPlan, centroid(*midPlan), y * 0.5);
                }
                appendToPart(out, PartId::BeaconGlow, bulb);
                appendToPart(out, PartId::BeaconHaze, haze);
            }
            const bool signageOn = params.signage == 2 ||
                                   (params.signage == 0 && params.curtainWall && params.floors >= 20 &&
                                    ((nh >> 8) & 0xffu) < 100);
            if (signageOn && cur.size() >= 3) {
                const std::size_t e = static_cast<std::size_t>((nh >> 16) % cur.size());
                const Face fr = Face::ofEdge(cur, e, y - 2.6, 1.6);
                const Real w = std::min(Real(8.0), fr.width * 0.5);
                if (w >= 3.0) {
                    const Real x0 = (fr.width - w) * 0.5;
                    const Vec3 o = fr.n * 0.06;
                    static const Vec3 signs[4] = {{1.0, 0.98, 0.92}, {0.3, 0.95, 1.0}, {1.0, 0.2, 0.15}, {1.0, 0.7, 0.25}};
                    MeshBuilder::emitQuad(lit, fr.at(x0, 0) + o, fr.at(x0 + w, 0) + o, fr.at(x0 + w, 1.6) + o,
                             fr.at(x0, 1.6) + o, fr.n, signs[(nh >> 24) & 3u]);
                }
            }
            // PODIUM UPLIGHTS (M4, owed): on two towers in five, a warm band
            // at the ground storey's head — the wash a lobby's canopy lights
            // throw up the base of a tower — on every ground edge.
            const bool uplightsOn = params.uplights == 2 || (params.uplights == 0 && tall && ((nh >> 12) & 0xffu) < 102);
            if (uplightsOn) {
                const Vec3 warm(1.0, 0.80, 0.55);
                const Real by = params.groundHeight - 0.34, bh = 0.30;
                for (std::size_t e = 0; e < plan.size(); ++e) {
                    const Face fr = Face::ofEdge(plan, e, by, bh);
                    const Vec3 o = fr.n * 0.05;
                    MeshBuilder::emitQuad(lit, fr.at(0, 0) + o, fr.at(fr.width, 0) + o,
                             fr.at(fr.width, bh) + o, fr.at(0, bh) + o, fr.n, warm);
                }
            }
            appendToPart(out, PartId::LitBand, lit);
        }
        // Crown seated on the top tier's oriented frame: a DOME rotunda for
        // capitols/town halls, else the mechanical penthouse + tank.
        Vec3 r3(topObb.axis[0].x, 0, topObb.axis[0].y);
        Vec3 f3(topObb.axis[1].x, 0, topObb.axis[1].y);
        Vec3 fo = Vec3(topObb.center.x, 0, topObb.center.y) -
                  r3 * topObb.half[0] - f3 * topObb.half[1];
        if (params.shape == BuildingShape::Pagoda) {
            // THE PAGODA'S TOP: the last tier's eave, and on it a gold finial -- a post and a bead.
            const Real rise = emitPagodaEave(out, cur, y, pagodaTile(params.seed));
            const Vec2 c = topObb.center;
            const Vec3 gold(0.80, 0.64, 0.20), up(0, 1, 0), rr(1, 0, 0), ff(0, 0, 1);
            const Real ry = y + rise;
            emitBox(out, Scope{Vec3(c.x - 0.16, ry, c.y - 0.16), {rr, up, ff}, Vec3(0.32, 1.6, 0.32)}, PartId::Detail, gold);
            emitBox(out, Scope{Vec3(c.x - 0.35, ry + 1.6, c.y - 0.35), {rr, up, ff}, Vec3(0.7, 0.7, 0.7)}, PartId::Detail, gold);
            roofRise = std::max(roofRise, rise + 2.3);
        } else if (params.spire) {
            // The art-deco stepped crown + mast instead of the penthouse.
            roofRise = std::max(
                roofRise, emitSpireCrown(out, topObb, y + 0.05, params,
                                         wallColor));
        } else if (params.dome) {
            const Real R = std::min(
                Real(6.0), std::max(Real(2.6),
                                    std::min(topObb.half[0], topObb.half[1]) *
                                        0.55));
            emitRotunda(out, Vec3(topObb.center.x, 0, topObb.center.y), R,
                        y + 0.05, r3, f3, wallColor, params.trimColor, !shape);
            roofRise = R * 0.62 + std::max(Real(2.6), R * 0.85) + 1.7;
        } else {
            // THE TOP (buildings M2) -- both tiers: it is the skyline. The penthouse stays behind a screen and
            // wherever no top stands; a sloped, faceted, lantern, frame or mast top houses the plant itself.
            // A ROOF THE STAIRS REACH is a floor (the roof exit, core_plan.h): a top that covers the deck (sloped,
            // faceted, lantern) or rings it shut (the mast's plinth) gives way to the screen, which leaves the
            // deck open behind its glass -- a bulkhead under a glass slope was no exit.
            BuildingParams topParams = params;
            // Every detail level says so, or a mast stands on the far tower that the near one has not.
            const CorePlan tcore = full || !params.openDoorway || !wantsCore(params) || !coreReachesRoof(params) ? ecore : coreFor(plan, params, entranceEdge);
            const std::vector<Poly2> heads = tcore.valid && coreReachesRoof(params) ? coreBulkheads(tcore, 0) : std::vector<Poly2>{};
            const bool mastOnHead = params.top == 8 && !heads.empty();
            const Vec2 mastAt = mastOnHead ? centroid(heads.front()) : Vec2(0, 0);
            if (tcore.valid && coreReachesRoof(params) && (params.top == 3 || params.top == 4 || params.top == 5 || params.top == 8)) topParams.top = 2;
            const Cap::Kind capKind = capKindOf(params.top);
            const Real topRise = capKind != Cap::Kind::Parapet ? emitGlassCap(out, cur, y + 0.05, params, capKind)
                                                               : emitTowerTop(out, cur, y + 0.05, y - baseY, topParams, wallColor, full, rectish, mastOnHead ? &mastAt : nullptr);
            roofRise = std::max(roofRise, topRise);
            // Flat (LOD1) keeps spire/dome/steeple — they are the skyline —
            // but skips the penthouse + roof-furniture pack.
            if (full && params.top != 9 && capKind == Cap::Kind::Parapet && (topRise <= 0 || topParams.top == 2 || topParams.top == 7)) {
                // the bulkhead's footprint, a little wider, keeps the plant off the roof access
                const std::vector<Poly2> bulk = roofExit ? coreBulkheads(ecore, 0.75) : std::vector<Poly2>{};
                emitCrown(out, fo, topObb.half[0] * 2, topObb.half[1] * 2, r3, f3,
                          y + 0.05, params, rng, &cur, roofExit && !bulk.empty() ? &bulk : nullptr);
            }
        }
    }
    out.attaches.push_back({Vec3(centroid(cur).x, y + roofRise, centroid(cur).y),
                            Vec3(0, 1, 0), "roof"});
    // roofRise carries the pitched ridge OR the dome rotunda's height.
    out.height = (y + (pitched ? roofRise : std::max(params.parapet, roofRise))) -
                 baseY;

    // Coarse HLOD proxy: the plan's oriented box, ground to roof.
    {
        OBB2 obb = orientedBoundingBox(plan);
        Vec3 r3(obb.axis[0].x, 0, obb.axis[0].y), f3(obb.axis[1].x, 0, obb.axis[1].y);
        BuildingMesh scratch;
        emitBox(scratch, Scope{Vec3(obb.center.x, baseY, obb.center.y) -
                                   r3 * obb.half[0] - f3 * obb.half[1],
                               {r3, Vec3(0, 1, 0), f3},
                               Vec3(obb.half[0] * 2, out.height, obb.half[1] * 2)},
                PartId::Wall, wallColor);
        out.proxy = scratch.merged();
    }
    return out;
}


CurtainStyle curtainStyleOf(const BuildingParams& p) {
    CurtainStyle cs;
    cs.glassTint = p.glassTint; cs.mullionTone = p.mullionTone; cs.fins = p.fins; cs.diagrid = p.diagrid;
    cs.bay = p.curtainBay > 0.5 ? p.curtainBay : 1.6;
    cs.spandrelFrac = p.spandrelFrac;
    return cs;
}

std::vector<std::pair<Vec2, Vec2>> vehicleBayDoors(const Poly2& planIn, const BuildingParams& params, Vec2& outward) {
    std::vector<std::pair<Vec2, Vec2>> doors;
    if (params.groundBays <= 0 || planIn.size() < 3) return doors;
    Poly2 plan = planIn;
    ensureCCW(plan);
    const std::size_t e = entranceEdgeFor(plan, params);
    if (e >= plan.size()) return doors;
    const Face fr = Face::ofEdge(plan, e, 0, params.groundHeight);
    const BayRow row = bayRowFor(fr.width, params.groundBays, params);
    outward = Vec2(fr.n.x, fr.n.z);
    for (int b = 0; b < row.n; ++b) {
        const Real x0 = row.margin + b * (row.bayW + row.gap);
        const Vec3 p0 = fr.at(x0, 0), p1 = fr.at(x0 + row.bayW, 0);
        doors.push_back({Vec2(p0.x, p0.z), Vec2(p1.x, p1.z)});
    }
    return doors;
}

bool stairReachesTop(const Poly2& planIn, const BuildingParams& params) {
    Poly2 plan = planIn;
    if (plan.size() < 3) return false;
    ensureCCW(plan);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdgeFor(plan, params), storeys);
    return !runs.empty() && runs.back().k1 + 1 >= static_cast<int>(storeys.size());
}

std::vector<BalconyDoor> balconyDoors(const Poly2& planIn, const BuildingParams& params, Real baseY) {
    std::vector<BalconyDoor> out;
    const FacadeKit* kit = facadeKit(params.facadeKit);
    if (kit == nullptr || kit->balcony <= 0 || !params.balconies || params.curtainWall || params.solidFacade || !params.openDoorway || planIn.size() < 3) return out;
    Poly2 plan = planIn;
    ensureCCW(plan);
    const std::vector<StoreyPlan> storeys = storeyPlans(plan, params);
    const std::vector<StairRun> runs = stairRuns(plan, params, entranceEdgeFor(plan, params), storeys);
    BuildingParams upper = params;
    upper.pilasters = false;
    for (std::size_t k = 1; k < storeys.size(); ++k) {
        const int storey = static_cast<int>(k);
        if (mechanicalStorey(params, storey)) continue;
        for (std::size_t e = 0; e < storeys[k].plan.size(); ++e) {
            if (partyEdge(storeys[k].plan, params, e, storey)) continue;
            const Face fr = upperFace(storeys[k].plan, runOn(runs, storey), e, baseY + storeys[k].y0, storeys[k].h);
            if (fr.width < 1e-6) continue;
            auto at = [&](Real x) { const Vec3 q = fr.at(x, 0); return Vec2(q.x, q.z); };
            for (const BayOpening& o : facadeLayout(fr, FacadeMode::Residential, upper).open) {
                if (!o.balcony) continue;
                BalconyDoor d;
                d.storey = storey;
                d.a = at(o.wx0);
                d.b = at(o.wx1);
                d.n = Vec2(fr.n.x, fr.n.z);
                d.y0 = fr.bl.y;
                d.h = o.head;
                d.deep = ontoDeck(&storeys[k - 1].plan, fr, o) ? Real(0) : kit->balcony;
                d.deck0 = at(o.x0 + kBalconySide);
                d.deck1 = at(o.x1 - kBalconySide);
                out.push_back(d);
            }
        }
    }
    return out;
}

RenderMesh balconyCollider(const Poly2& plan, const BuildingParams& params, Real baseY) {
    RenderMesh col;
    const Vec3 c(1, 1, 1);
    for (const BalconyDoor& d : balconyDoors(plan, params, baseY)) {
        if (d.deep <= 0) continue;
        const Vec2 o = d.n * d.deep;
        const Vec2 q[4] = {d.deck0, d.deck1, d.deck1 + o, d.deck0 + o};
        auto p = [&](int i, Real y) { return Vec3(q[i].x, d.y0 + y, q[i].y); };
        MeshBuilder::emitQuad(col, p(0, 0.06), p(1, 0.06), p(2, 0.06), p(3, 0.06), Vec3(0, 1, 0), c);
        MeshBuilder::emitQuad(col, p(0, -0.12), p(1, -0.12), p(2, -0.12), p(3, -0.12), Vec3(0, -1, 0), c);
        const Vec3 n(d.n.x, 0, d.n.y), u = normalize(p(1, 0) - p(0, 0));
        MeshBuilder::emitQuad(col, p(3, -0.12), p(2, -0.12), p(2, 1.11), p(3, 1.11), n, c);   // (the railings, shut to the floor)
        MeshBuilder::emitQuad(col, p(0, -0.12), p(3, -0.12), p(3, 1.11), p(0, 1.11), u * -1.0, c);
        MeshBuilder::emitQuad(col, p(1, -0.12), p(2, -0.12), p(2, 1.11), p(1, 1.11), u, c);
    }
    return col;
}

BuildingMesh closedDoor() {
    BuildingMesh out;
    RenderMesh glass, glassLit, frame, leaf;
    const Vec3 metal(0.09, 0.095, 0.10);
    auto quad = [](RenderMesh& m, Real x0, Real x1, Real y0, Real y1, Real z, const Vec3& col) {
        MeshBuilder::emitQuad(m, Vec3(x0, y0, z), Vec3(x1, y0, z), Vec3(x1, y1, z), Vec3(x0, y1, z), Vec3(0, 0, 1), col);
    };
    const Real w = kClosedDoorW * 0.5, h = kClosedDoorH, t = 0.07;
    quad(glass, -w, w, 0, h, 0, glassGrey());
    quad(glassLit, -w, w, 0, h, 0, glassGrey());
    quad(leaf, -w, w, 0, h, 0, materialFor(PartId::Door, Vec3(1, 1, 1)).albedo);
    for (const Real x : {-w, -t * 0.5, w - t}) quad(frame, x, x + t, 0, h, 0.02, metal);
    for (const Real y : {Real(0), h - t}) quad(frame, -w, w, y, y + t, 0.021, metal);
    appendGlassParts(out, glass, glassLit, false);
    appendToPart(out, PartId::Detail, frame);
    appendToPart(out, PartId::Door, leaf);
    return out;
}

bool litAtNight(const Vec3& at) { return litWindow(at); }

RenderMesh fireEscapeCollider(const Poly2& plan, const BuildingParams& params, Real baseY) {
    RenderMesh col;
    if (params.fireEscape) emitFireEscape(nullptr, &col, plan, params, baseY, true);
    return col;
}

Vec3 roofDeckColour(const BuildingParams& p) {
    const uint32_t h = ((p.seed ^ 0x3c6ef372u) * 2654435761u) >> 24;   // 0..255
    if (h < 110) return Vec3(0.42, 0.42, 0.43);      // tar and chippings
    if (h < 190) return Vec3(0.66, 0.655, 0.635);    // grey mineral felt
    return Vec3(0.86, 0.85, 0.81);                   // a pale membrane, dusty
}
Real outsideWallDepth(const BuildingParams& p) { return interiorInset(p); }

}  // namespace engine
