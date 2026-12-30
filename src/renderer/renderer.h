#ifndef RAYTRACER_RENDERER_H
#define RAYTRACER_RENDERER_H

#include "../rt_math.h"
#include "../handle.h"
#include "../lens_params.h"
#include "cascade_fit.h"   // CascadeFit (shadowCascades)
#include "gi_dump.h"      // GiProbeDump (`gi?`)
#include <array>
#include "luminance_meter.h"
#include <functional>
#include <vector>
#include <memory>
#include <cstdint>
#include <string>

namespace engine {

class Window;
class XrBackend;  // engine/xr/xr_backend.h — owned by headset-capable renderers

struct MeshTag {};
struct BufferTag {};
struct TextureTag {};
using MeshHandle = Handle<MeshTag>;
using BufferHandle = Handle<BufferTag>;
using TextureHandle = Handle<TextureTag>;

struct Vertex {
    Vec3 position;
    Vec3 normal;
    Vec3 tangent;
    float u, v;
    // Per-vertex tint, multiplied with the material albedo in the shader.
    // Default white = no tint, so existing meshes are unaffected. Generators
    // bake it (e.g. terrain height/slope coloration).
    Vec3 color{1, 1, 1};

    Vertex() : u(0), v(0) {}
    Vertex(const Vec3& pos, const Vec3& norm, float u = 0, float v = 0)
        : position(pos), normal(norm), u(u), v(v) {}
    Vertex(const Vec3& pos, const Vec3& norm, const Vec3& tan, float u = 0, float v = 0)
        : position(pos), normal(norm), tangent(tan), u(u), v(v) {}
};

inline BoundingSphere computeBoundingSphere(const Vertex* vertices, size_t count) {
    if (count == 0) return {};
    Vec3 center;
    Vec3 lo = vertices[0].position, hi = vertices[0].position;
    for (size_t i = 0; i < count; i++) {
        const Vec3& p = vertices[i].position;
        center += p;
        lo = Vec3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
        hi = Vec3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
    }
    center /= static_cast<Real>(count);
    Real maxDistSq = 0;
    for (size_t i = 0; i < count; i++) {
        Real dSq = (vertices[i].position - center).lengthSquared();
        if (dSq > maxDistSq) maxDistSq = dSq;
    }
    return {center, std::sqrt(maxDistSq), lo, hi};
}

struct RenderMaterial {
    Vec3 albedo;
    float metallic;
    float roughness;
    float opacity;
    Vec3 emission;
    uint32_t flags = 0;

    static constexpr uint32_t FLAG_CHECKERBOARD = 1;
    // Alpha-cut foliage: discard fragments where the albedo map's alpha is
    // below the threshold, so leaf cards keep crisp silhouettes in the opaque
    // pass (depth-correct, no transparency sorting). Needs an albedoMap.
    static constexpr uint32_t FLAG_ALPHA_TEST = 2;
    // Wind sway: the vertex shader displaces this mesh by a per-frame wind
    // function, weighted by height above the instance origin (base planted, tips
    // move). For grass/foliage; applied on the instanced draw path.
    static constexpr uint32_t FLAG_WIND = 4;
    // Debug overlay: draw ON TOP of everything (depth test always passes, no depth
    // write) and unlit/emissive, for gizmos like the agent footprints/trajectory
    // vectors that must stay visible through world geometry. Backend-honoured.
    static constexpr uint32_t FLAG_OVERLAY = 8;
    // Two-sided: draw both faces instead of culling backfaces. For SURFACES that
    // are genuinely a thin sheet with no inside — glass panes, foliage cards.
    // Without it such a mesh has to be emitted TWICE at identical coordinates to
    // be visible from either side, and for a transparent pane that is actively
    // wrong: the transparent pass does not write depth, so both coincident faces
    // blend and the pane comes out far more opaque than authored (car glass at
    // 0.32 read as 0.54 per pane, and ~79% through a whole car). One two-sided
    // pane blends once. Backend-honoured via cull mode, so it costs a state
    // change per batch, not per triangle.
    static constexpr uint32_t FLAG_TWO_SIDED = 16;
    // Emissive vertex tint (skyscrapers v2 M4, night lighting): the per-vertex
    // colour multiplies the EMISSION instead of the albedo, so one lit-window
    // part per render cell carries any number of tints — warm homes, cool
    // offices, a coloured crown — while the material's single emission (ramped
    // by NightGlow on the dusk curve) sets the intensity, and the day look
    // (albedo) is untouched by the tint. Backend-honoured in all three shaders.
    static constexpr uint32_t FLAG_EMISSIVE_VERTEX_TINT = 32;
    // ALPHA FROM THE ALBEDO MAP (skyscrapers v2 M4, the beacon sprites): in
    // the transparent pass the fragment's alpha is the material opacity
    // times the albedo texture's alpha, so a soft glow texture shapes a
    // billboard instead of every fragment carrying one uniform opacity.
    // Honoured by the Vulkan and Metal mesh shaders (WebGPU has no
    // transparent pass).
    static constexpr uint32_t FLAG_ALPHA_FROM_MAP = 64;
    // FRONT FACE ONLY (skyscrapers v2, looking out): fragments whose normal
    // faces away from the camera are discarded. The exterior window panes
    // carry it, so from INSIDE a streamed interior the facade's pane is not
    // there and the interior's own transparent pane shows the city; from
    // outside nothing changes. Vulkan and Metal.
    static constexpr uint32_t FLAG_FRONT_ONLY = 128;
    // INTERIOR MAPPING (skyscrapers v2, the faked tier; the Spider-Man
    // trick): the fragment's view ray is intersected with a virtual room box
    // behind the pane (pane UV 0..1 across and up, a fixed depth behind),
    // and the hit face samples a room atlas bound in the ALBEDO slot — four
    // rooms in a 2x2 grid, each a 2x2 of faces (back wall, ceiling, floor,
    // side wall). The room's light multiplies the material emission (so it
    // rides NightGlow's dusk ramp and the pane's vertex tint) and the albedo
    // is left the glass colour, so the day look is untouched. Vulkan + Metal.
    // Bit 16: bits 8-15 are the surface id (SURFACE_MASK below).
    static constexpr uint32_t FLAG_INTERIOR_MAP = 1u << 16;
    // GROUND COVER (the grass field, GrassSystem): each instance shrinks to nothing as the
    // camera distance to its origin crosses [fadeStart, fadeEnd] below, so the field thins
    // away instead of popping at a draw distance; and it casts no shadow (a field of blades
    // in the shadow map is noise and cost). Vulkan + Metal.
    static constexpr uint32_t FLAG_GRASS = 1u << 17;
    // FLAG_SHADOW_ONLY (bit 18): drawn into the shadow maps and nowhere else -- an object the
    // occlusion test hid from the camera (engine/occlusion.h) still shades what the camera sees.
    // Set by RenderSystem per draw and by the forest's shadow cards, never by a level. Vulkan + Metal.
    static constexpr uint32_t FLAG_SHADOW_ONLY = 1u << 18;
    // FLAG_LOD_BAND (bit 19, ADR-0129): the surface is drawn only inside a distance band from the
    // camera, dithered in over [lodIn0, lodIn1] and out over [lodOut0, lodOut1] (an edge pair left
    // equal is open) -- so a near model and its far impostor CROSSFADE per pixel instead of popping.
    // Not with FLAG_GRASS (which owns the same push slot). Vulkan + Metal.
    static constexpr uint32_t FLAG_LOD_BAND = 1u << 19;
    // A traffic signal's state rides each instance's bottom row (Mat4::m[3][0]: 0 none, 1 green, 2 amber, 3 red);
    // mesh.vert lights the lamp of that colour. One static model per signal; only the number changes.
    static constexpr uint32_t FLAG_SIGNAL_STATE = 1u << 20;
    // FLAG_EMISSION_FOLLOWS_PAINT (bit 21): the emission is scaled by the vertex colour like the albedo -- a room's
    // faint self-light (interior drywall) stays in proportion to its paint, so an oxblood bar wall is not lifted to
    // grey. Every backend.
    static constexpr uint32_t FLAG_EMISSION_FOLLOWS_PAINT = 1u << 21;
    // FLAG_FOLIAGE (bit 22): alpha-cut tree leaf cards lit AS FOLIAGE -- the normal faces the viewer (a card's back
    // is not a dark side), bends part way to the sky, and the sun shines through -- as the forest's banded crowns
    // (FLAG_LOD_BAND) always were. For a crown with no band: the tree lab's recipe trees (Glenn, 2026-10-17: the
    // sakura came out a dusky mauve, half its cards their dark backs). Vulkan + Metal.
    static constexpr uint32_t FLAG_FOLIAGE = 1u << 22;
    // FLAG_UV_BLEND (bit 23; ADR-0183, Glenn, 2026-10-18: "we need to blend those textures better"): the mesh's tangent
    // slot is DATA (RenderMesh::tangentIsData) -- a second UV and a weight (u2, v2, w) -- and the albedo and normal maps
    // are sampled at both UVs and mixed by w: where a tree's trunk meets a limb or a root, each in its own bark mapping,
    // the bark crossfades instead of cutting. The tangent frames come from the screen-space derivatives of each UV.
    // Vulkan + Metal (WebGPU draws the first UV and a tangent that is not one).
    static constexpr uint32_t FLAG_UV_BLEND = 1u << 23;
    // FLAG_IMPOSTOR_VIEWS (bit 24; Glenn, 2026-10-18: "So can we make multi angle imposter cards"): a forest's far
    // trees as MANY-VIEW impostors (forest.h appendImpostorViews): mesh.vert turns each tree's one card to the
    // camera, mesh.frag picks and blends the baked views nearest the camera's direction round the tree and lights
    // them by their normals. Casts no shadow (FLAG_SHADOW_ONLY crossed cards do). Vulkan + Metal.
    static constexpr uint32_t FLAG_IMPOSTOR_VIEWS = 1u << 24;
    // FLAG_TERRAIN (bit 25): the CDLOD ground, set by the backends' drawTerrain (never by a material) -- the lit pass
    // reads the terrain normal map for it (setTerrainNormalMap). Vulkan + Metal.
    static constexpr uint32_t FLAG_TERRAIN = 1u << 25;
    // FLAG_CLUTTER (bit 26, with FLAG_GRASS): ground clutter planted like grass (GrassSystem: its rank, its fade) but a
    // SOLID little mesh -- not a blade turned to the viewer and bent to the sky, no light through it. Vulkan + Metal.
    static constexpr uint32_t FLAG_CLUTTER = 1u << 26;
    // FLAG_LAMP_STATE (bit 27, ADR-0342): a vehicle's lamps are lenses in its own body, tagged by role in their u
    // (engine/vehicle_lamps.h LensRole), and the lamps lit ride each instance's bottom row as a mask (Mat4::m[3][0]):
    // mesh.vert lights the tagged lenses the mask names. Vulkan + Metal.
    static constexpr uint32_t FLAG_LAMP_STATE = 1u << 27;
    // FLAG_INDOOR (bit 28, ADR-0377): a surface inside a building -- drywall, floors, furniture. It never takes the
    // street's reflection probes or the open sky's light (Glenn: interior walls "occlude the outside but catch the
    // color of the outside"); indoors the sky reaches it only as a dim, neutral share. Vulkan + Metal.
    static constexpr uint32_t FLAG_INDOOR = 1u << 28;
    // A NEAR/FAR SHADOW PAIR (bits 29, 30; ADR-0584): a near model and the cheap far form that takes over from it (a
    // forest's trees and their impostors' crossed-card shadow). In the WIDEST shadow cascade -- 23 cm texels, where a
    // leaf's cut-out is no longer seen -- the far form stands for both: the near half is not drawn there, and the far
    // half is drawn from the camera out (its fade-in band ignored). The nearer cascades are as before. Set by the
    // forest on its materials; read by the shadow pass (castsInCascade, fadesInInCascade below).
    static constexpr uint32_t FLAG_SHADOW_NEAR_HALF = 1u << 29;
    static constexpr uint32_t FLAG_SHADOW_FAR_HALF = 1u << 30;
    // FLAG_CAMERA_GRID (bit 31, ADR-0620): a mesh laid about the origin that moves with the camera -- the sea's rings.
    // Each vertex moves by the camera's x and z floored to its own step: the cell of the coarsest ring it belongs to
    // (rings of gridCells half-width cells of gridCell metres, doubling, gridLevels of them; engine seaRingSnap is
    // the same rule), so every vertex stays on its ring's world grid. Past the far plane it is held on it, so the
    // sea reaches the haze. A Water material with it reads its sea map in the AO slot (worldMapOrigin, worldMapCell:
    // a texel's centre on each map corner). Vulkan and Metal; WebGPU draws the rings unmoved, with the u/v baked at rest.
    static constexpr uint32_t FLAG_CAMERA_GRID = 1u << 31;
    float gridCell = 0.0f, gridCells = 0.0f, gridLevels = 0.0f;
    // A MAP OVER THE GROUND, in the AO slot, read by world position: its first texel's centre less half a cell, and the cell
    // (m). The sea's depth and shore (above), or a street's distance from its kerbs (Surface::Carriageway, ADR-0805).
    float worldMapOrigin[2] = {0.0f, 0.0f};
    float worldMapCell = 0.0f;
    // ...and the open ocean's coarse map beyond it (ADR-0631) in the metallic-roughness slot, centred on the fine one: its cell
    float waterOuterCell = 0.0f;
    // ...and the surf's phase, in breaker cycles (SeaStateSystem, ADR-0621); its STATE MAP rides the emissive slot
    float seaSurfPhase = 0.0f;
    // ...and the body colour's tint by the sky (ADR-0630): the weather's colour over the level's own, per channel
    float seaTint[3] = {1.0f, 1.0f, 1.0f};
    // ...and the wave clock (s, wrapped; ADR-0632): the sim's time, the same the CPU's sea height reads
    float seaWaveTime = 0.0f;
    // THE GROUND UNDER THE SEA (TerrainLayers only, ADR-0631 follow-up): the sea's level, or -1e30 for no sea. Ground
    // deep enough under it that the sea above is opaque is filled dark, not shaded layer by layer.
    float seaLevelOver = -1e30f;
    // ...the rule: does a draw with `flags` go into cascade `cascade` of `count`, and does its fade-in band hold there
    static bool castsInCascade(uint32_t flags, int cascade, int count) {
        return !(flags & FLAG_SHADOW_NEAR_HALF) || count < 2 || cascade < count - 1;
    }
    static bool fadesInInCascade(uint32_t flags, int cascade, int count) {
        return !(flags & FLAG_SHADOW_FAR_HALF) || count < 2 || cascade < count - 1;
    }
    float lodIn0 = 0.0f, lodIn1 = 0.0f, lodOut0 = 0.0f, lodOut1 = 0.0f;
    // Drawn, but never into the shadow maps (the far crowd's stand-ins, ADR-0790). A field: every flag bit is taken.
    // The engine's out-of-view casters and Metal read it; Vulkan's shadow pass does not yet.
    bool noShadow = false;
    float fadeStart = 0.0f, fadeEnd = 0.0f;   // FLAG_GRASS only
    // FLAG_GRASS: grows in over [fadeInStart, fadeInEnd] (the far field's cards, arriving as the
    // clumps leave); off when equal. With FLAG_ALPHA_TEST the cut-out keeps its coverage down the
    // mip chain (a thin blade's alpha averages away otherwise, and a far card vanishes).
    float fadeInStart = 0.0f, fadeInEnd = 0.0f;
    // FLAG_GRASS: continuous thinning. Each clump carries a random RANK (its transform's bottom
    // row, GrassSystem); across [thinStart, thinEnd] the clumps ranked above a falling threshold
    // (to `keepFar`) shrink away and the rest grow toward `growFar` -- so the sparse outer ring,
    // exactly the survivors of the dense inner one, swaps in with nothing left to pop.
    float thinStart = 0.0f, thinEnd = 0.0f, keepFar = 1.0f, growFar = 1.0f;
    // MATERIAL FEATURES (ADR-0098): generic, any surface, each off at 0 (Vulkan + Metal).
    // Triplanar: the albedo and normal maps are sampled in WORLD space, one tile per
    // `triplanarScale` metres, on three axes blended by the normal -- no UVs needed, nothing
    // stretches. Feature albedo maps are sRGB (gamma-encoded, the procedural bakes' convention).
    float triplanarScale = 0.0f;
    float normalStrength = 1.0f;
    // Per-instance variation: brightness / hue and the triplanar offset hashed from each
    // instance's position, so every copy of one mesh looks its own.
    float variation = 0.0f;
    // Top layer: `topColor` on faces whose normal looks up past `topThreshold` (its y), broken by
    // noise at `topNoiseScale` metres and preferring the albedo map's LOW spots (its alpha as a
    // height) -- moss, snow, dust, sand. `topAmount` 0 = off.
    float topAmount = 0.0f, topThreshold = 0.55f, topNoiseScale = 1.5f;
    Vec3 topColor{0.045, 0.10, 0.02};
    // Clear coat: a thin smooth layer over the surface, as lacquer on wood or the wet front of an eye. `clearCoat` is how
    // much of it there is (0 none .. 1 all over), with a roughness of its own; it follows the mesh, not the normal map
    // under it. Metal only so far: Vulkan and WebGPU draw what is under it.
    float clearCoat = 0.0f, clearCoatRoughness = 0.0f;
    // Strands, as hair has: the mesh's tangents say which way they run (`tangentIsStrand`, and the normal map's frame then
    // comes from its uv), and `strandStretch` (0 .. 1) draws a highlight out across them. Metal only so far, as the coat is.
    bool tangentIsStrand = false;
    float strandStretch = 0.0f;
    // Light that goes in and comes out a little further on, as in skin: how far, in mm, for red, green and blue. It softens
    // the edge of shade on a curved surface, red furthest. All 0: none. Metal only so far.
    float scatterRed = 0.0f, scatterGreen = 0.0f, scatterBlue = 0.0f;

    // World-space procedural surface library (applySurface in surfaces.metal /
    // scene.cpp): an analytic material — brick, concrete, roof tiles, asphalt,
    // ... — chosen by an id packed into bits 8..15 of `flags`, so it rides the
    // existing material path with no texture maps. 0 = none. Keep the ids in
    // lockstep with material.h's Surface and the shaders' SURFACE_* constants.
    enum class Surface : uint32_t {
        None = 0, Brick, Concrete, Stucco, RoofTile, RoofShingle,
        CorrugatedMetal, Asphalt, Pavement, Cobblestone, WoodSiding,
        // Road carriageway lane paint composited from road-local mesh UV (u = lateral
        // [-1,1] offset by +2 so non-carriageway u=0 is excluded; v = arc-length for
        // dashes) instead of baked stripe geometry (ADR-0044 / road-geometry-plan
        // Problem 3): conforms to terrain for free, no z-fight, crisp at any distance.
        RoadMarkings,
        // Water body (ocean/river/pond). Depth is baked into mesh UV.x
        // (seaLevel - floor) and shore distance into UV.y, so the shader grades
        // colour by depth and lays a foam band at the waterline without a depth
        // buffer; waves + foam animate on windTime. Rides the material's low
        // roughness + <1 opacity for SSR reflection and fresnel transparency.
        Water,
        // Natural ground (terrain). The biome colour is already baked into the
        // vertex colour; this surface adds procedural MICRO-RELIEF: a slope-scaled
        // normal perturbation + roughness variation (rougher/bumpier on steep rock,
        // smoother on flat sand/snow) so the ground isn't a flat-shaded plane.
        // Albedo grain only; the normal/roughness work is surfaceReliefTerrain
        // (same file, surface_terrain.metal).
        TerrainGround,
        // Rooftop HVAC kit (device: "procedural recipe … UV wrap around the
        // HVAC unit"). Baked PBR sets like the facade surfaces:
        //  VentGrille   — capsule intake holes: matte dark holes punched in a
        //                 metallic casing, normal-mapped rims (long faces).
        //  UtilityPanel — panelled metal box with seams/rivets/hatch (short faces).
        //  FanTop       — radial fan blades under a hub, smooth casing ring
        //                 (cowl top; the disc bakes its own centred UVs).
        VentGrille, UtilityPanel, FanTop,
        // Interior floor finishes (ADR-0080): polished veined stone and a
        // soft cut-pile floor covering, baked like the facade surfaces.
        Marble, Carpet,
        // TERRAIN LAYERS (procgen/ground_layers.h): the vertex colour is the ground-cover
        // WEIGHTS (r grass, g dirt, b sand, rock the rest) and the four texture slots are the
        // layers -- albedo slot grass, metallic-roughness dirt, normal sand, AO rock (rgb
        // gamma-encoded colour, a height) -- height-blended, world-planar, rock triplanar.
        TerrainLayers,
        // RIVER (procgen/hydrology.h, ADR-0099): moving water on a ribbon -- u across the river
        // (0..1), v the distance along it (m), vertex colour r its flow SPEED (0..1). Shallows at
        // the banks, foam at the banks and where it runs fast, ripples scrolling downstream along
        // the tangent. Lakes are the same surface at speed 0 (u = 0.5).
        River,
        // FURNITURE finishes (buildings M4b): baked like the facade surfaces, sampled on the mesh's own UVs (the
        // shape kit authors them in metres). WoodGrain: fine long grain with the odd ray fleck, satin; Fabric: a
        // plain weave, matte. Both pale and neutral -- the piece's colour is its vertex tint.
        WoodGrain, Fabric,
        // RAIN (ADR-0618): a sprite -- a falling drop, a splash -- drawn only where the rain map says the sky is open over
        // it, so no drop falls under an awning or a roof. Nothing else reads it (no albedo, no relief).
        RainDrop,
        // THE RAIN SHEET (ADR-0618): a cylinder round the camera on which the far rain's streaks are drawn (rain.glsl),
        // under the open sky only. Its opacity is the shader's; nothing else reads it.
        RainSheet,
        // PAINTED BOARDS: lapped house siding, near white -- the paint is the vertex colour. (WoodSiding is bare brown
        // timber: a tank's staves, a floor's planks. Paint over it came out brown whatever its colour.)
        PaintedBoards,
        // A LANE-BUILT ROAD's asphalt (#450): Asphalt, with the wear of its street laid by its mesh UV -- u the metres
        // from the nearest kerb, v along it (kerb_coords.h).
        Carriageway,
        // A LANE-BUILT ROAD's sidewalk: Pavement laid beside its kerb by its mesh UV -- u the metres in from the kerb, v
        // along it (kerb_coords.h).
        KerbedWalk,
        // THE PAINT ON A ROAD: worn off the asphalt's stones, which show through it.
        RoadPaint,
        // A FREEWAY's or a ramp's asphalt (ADR-0795), worn lane by lane: mesh UV the metres from its lane's middle, and
        // along the lane.
        Freeway,
        // THE HARD SHOULDER beside it: mesh UV the metres out from the lanes' edge, and along the road.
        RoadShoulder,
        // A CAR PARK's asphalt with its stall lines: mesh UV the metres from its aisle's middle, and along the aisle from
        // the first stall (negative: no stalls there).
        CarPark,
    };
    static constexpr uint32_t SURFACE_SHIFT = 8;
    static constexpr uint32_t SURFACE_MASK = 0xFF00u;
    static constexpr uint32_t surfaceBits(Surface s) {
        return static_cast<uint32_t>(s) << SURFACE_SHIFT;
    }
    Surface surface() const {
        return static_cast<Surface>((flags & SURFACE_MASK) >> SURFACE_SHIFT);
    }
    void setSurface(Surface s) {
        flags = (flags & ~SURFACE_MASK) | surfaceBits(s);
    }
    // THE SUN THROUGH GLASS (ADR-0658): a see-through surface -- a pane, a lens, a bulb's glass -- casts no depth shadow
    // but goes into the glass map, which takes the sun through it times its transmittance (1 - 0.4 x opacity, ADR-0648).
    // Not water (it casts as before: its bed's light is the sea's own rule), rain, a sprite (FLAG_ALPHA_FROM_MAP), a
    // fully clear surface, grass or an overlay.
    static bool castsGlassShadow(float opacity, uint32_t flags) {
        if (opacity >= 0.999f || opacity <= 0.0f) return false;
        if (flags & (FLAG_ALPHA_FROM_MAP | FLAG_GRASS | FLAG_OVERLAY)) return false;
        const Surface s = static_cast<Surface>((flags & SURFACE_MASK) >> SURFACE_SHIFT);
        return s != Surface::Water && s != Surface::River && s != Surface::RainDrop && s != Surface::RainSheet;
    }

    TextureHandle albedoMap;
    TextureHandle normalMap;
    TextureHandle metallicRoughnessMap;
    TextureHandle emissiveMap;
    TextureHandle aoMap;

    RenderMaterial()
        : albedo(0.8, 0.8, 0.8), metallic(0.0), roughness(0.5),
          opacity(1.0), emission(0, 0, 0), flags(0) {}
};

// Map a level-format surface name ("brick", "concrete", "asphalt", ...) to its
// Surface id. Shared by both loaders so the offline tracer and the viewer agree.
// Returns Surface::None for an unknown name.
inline RenderMaterial::Surface surfaceFromName(const std::string& s) {
    using S = RenderMaterial::Surface;
    if (s == "brick") return S::Brick;
    if (s == "concrete") return S::Concrete;
    if (s == "stucco" || s == "plaster") return S::Stucco;
    if (s == "rooftile" || s == "roof_tile" || s == "tile") return S::RoofTile;
    if (s == "shingle" || s == "roofshingle") return S::RoofShingle;
    if (s == "corrugated" || s == "corrugatedmetal" || s == "metal") return S::CorrugatedMetal;
    if (s == "vent" || s == "ventgrille") return S::VentGrille;
    if (s == "utilitypanel") return S::UtilityPanel;
    if (s == "fantop") return S::FanTop;
    if (s == "asphalt") return S::Asphalt;
    if (s == "carriageway") return S::Carriageway;
    if (s == "kerbedwalk") return S::KerbedWalk;
    if (s == "roadpaint") return S::RoadPaint;
    if (s == "freeway") return S::Freeway;
    if (s == "roadshoulder") return S::RoadShoulder;
    if (s == "carpark") return S::CarPark;
    if (s == "pavement" || s == "sidewalk") return S::Pavement;
    if (s == "cobblestone" || s == "cobble") return S::Cobblestone;
    if (s == "wood" || s == "woodsiding" || s == "siding") return S::WoodSiding;
    if (s == "boards" || s == "paintedboards") return S::PaintedBoards;
    if (s == "roadmarkings" || s == "road_markings" || s == "lanes") return S::RoadMarkings;
    if (s == "water" || s == "ocean" || s == "river") return S::Water;
    if (s == "terrain" || s == "ground" || s == "terrainground") return S::TerrainGround;
    if (s == "marble") return S::Marble;
    if (s == "carpet") return S::Carpet;
    if (s == "woodgrain" || s == "wood_grain") return S::WoodGrain;
    if (s == "fabric") return S::Fabric;
    if (s == "rain") return S::RainDrop;
    if (s == "rain_sheet") return S::RainSheet;
    return S::None;
}

// Canonical name for a surface, so an authored material's "surface" round-trips
// through save/load (the inverse of surfaceFromName).
inline const char* surfaceName(RenderMaterial::Surface s) {
    using S = RenderMaterial::Surface;
    switch (s) {
        case S::Brick:           return "brick";
        case S::Concrete:        return "concrete";
        case S::Stucco:          return "stucco";
        case S::RoofTile:        return "rooftile";
        case S::RoofShingle:     return "shingle";
        case S::CorrugatedMetal: return "corrugated";
        case S::VentGrille: return "vent";
        case S::UtilityPanel: return "utilitypanel";
        case S::FanTop: return "fantop";
        case S::Asphalt:         return "asphalt";
        case S::Carriageway:     return "carriageway";
        case S::KerbedWalk:      return "kerbedwalk";
        case S::RoadPaint:       return "roadpaint";
        case S::Freeway:         return "freeway";
        case S::RoadShoulder:    return "roadshoulder";
        case S::CarPark:         return "carpark";
        case S::Pavement:        return "pavement";
        case S::Cobblestone:     return "cobblestone";
        case S::WoodSiding:      return "wood";
        case S::RoadMarkings:    return "roadmarkings";
        case S::Water:           return "water";
        case S::TerrainGround:   return "terrain";
        case S::Marble:          return "marble";
        case S::Carpet:          return "carpet";
        case S::WoodGrain:       return "woodgrain";
        case S::Fabric:          return "fabric";
        case S::RainDrop:        return "rain";
        case S::RainSheet:       return "rain_sheet";
        case S::PaintedBoards:   return "boards";
        default:                 return "";
    }
}

struct RenderMesh {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    int materialIndex;
    // The tangent slot carries DATA, not a direction: a CDLOD terrain node's morph target
    // (terrain_lod.cpp). A renderer that packs tangents as unit vectors keeps this mesh in
    // its full vertex layout (ADR-0096). Every other tangent is a direction, of any length.
    bool tangentIsData = false;

    RenderMesh() : materialIndex(0) {}
};

// The bones a vertex hangs from: up to four joints and how much of it follows each (glTF's JOINTS_0 / WEIGHTS_0). The
// joints are anim::Skeleton's numbers.
struct VertexWeights {
    uint16_t joints[4] = {0, 0, 0, 0};
    float weights[4] = {0, 0, 0, 0};
};

// A mesh made ready to upload OFF the render thread (ADR-0096). Renderer::prepareMesh converts
// it to the backend's GPU vertex layout on any thread -- no device calls -- and uploadPrepared
// hands the bytes to the upload queue on the render thread, which is then only a copy. A
// backend with no layout of its own keeps the RenderMesh (`raw`) and uploads it as usual.
// Part of a big mesh: a stretch of its indices whose triangles stand together, and the box round them (mesh_clusters.h)
struct MeshCluster {
    uint32_t firstIndex = 0, indexCount = 0;
    Vec3 boxMin, boxMax;
};
struct PreparedMesh {
    RenderMesh raw;                    // used when vertexBytes is empty
    std::vector<uint8_t> vertexBytes;  // the backend's own vertex layout
    std::vector<uint32_t> indices;     // with vertexBytes
    std::vector<MeshCluster> clusters; // its indices in groups, when it is big (none: drawn whole)
    BoundingSphere bounds;
    std::size_t vertexCount = 0, indexCount = 0;
    uint32_t layout = 0;               // backend-private
};
// The default preparation: keep the mesh as it is.
inline PreparedMesh prepareRawMesh(RenderMesh&& mesh) {
    PreparedMesh p;
    p.bounds = computeBoundingSphere(mesh.vertices.data(), mesh.vertices.size());
    p.vertexCount = mesh.vertices.size();
    p.indexCount = mesh.indices.size();
    p.raw = std::move(mesh);
    return p;
}

// Light units (ADR-0017 Phase 1): for the sun, color * intensity is the
// illuminance arriving from its direction. For point/spot lights it is the
// illuminance at 1 m; falloff is inverse-square, windowed to zero at `range`.
// A ROOM LIGHT'S TYPE WORD for the GPU (ADR-0365, ADR-0657): 3, plus its box's height over 64 m in the fraction, so the
// shader reads the box's top with no other slot (int() of it is still 3; float precision there is ~0.02 mm). A box
// with no top (the ceiling not above the floor) is 3 exactly. lighting_common.glsl's roomLightInside reads it back.
inline float roomLightType(float floorY, float ceilY) {
    const float h = ceilY - floorY;
    return h > 0.0f ? 3.0f + (h < 63.9f ? h : 63.9f) / 64.0f : 3.0f;
}

struct PointLight {
    Vec3 position;
    Vec3 color;
    float intensity;
    float range = 25.0f;    // falloff window radius (world units)
    // A ROOM's light (ADR-0365): it lights only inside its room's box -- the walls stop it without a shadow map.
    // The box: centre (x, z), its axis u (unit, xz), half extents along u and across it, the floor it stands on and
    // its ceiling (the box's top: without one a ceiling light shone up through the slab onto the walls of the room
    // above). A renderer without the box test lights it as a plain point.
    bool roomBox = false;
    float boxCx = 0, boxCz = 0, boxUx = 1, boxUz = 0, boxHalfU = 0, boxHalfV = 0, boxFloorY = 0;
    float boxCeilY = 0;   // not above boxFloorY: no top
    // LAMP SHADOWS (ADR-0667): the radius (m) of its glowing part its shadow rays aim over; 0: it casts none
    float shadowSize = 0.0f;

    PointLight() : color(1, 1, 1), intensity(1.0f) {}
    PointLight(const Vec3& pos, const Vec3& col, float intensity)
        : position(pos), color(col), intensity(intensity) {}
};

struct DirectionalLight {
    Vec3 direction;     // toward the light source (sun direction)
    Vec3 color;
    float intensity;
    bool castsShadow;

    DirectionalLight()
        : direction(0.5, 0.7, -0.3), color(1, 1, 1), intensity(1.0f),
          castsShadow(true) {}
    DirectionalLight(const Vec3& dir, const Vec3& col, float intensity,
                     bool shadow = true)
        : direction(dir), color(col), intensity(intensity),
          castsShadow(shadow) {}
};

struct SpotLight {
    Vec3 position;
    Vec3 direction;     // toward target
    Vec3 color;
    float intensity;
    float range = 25.0f;    // falloff window radius (world units)
    float innerConeAngle;   // radians
    float outerConeAngle;   // radians
    bool castsShadow;
    float shadowSize = 0.0f;   // LAMP SHADOWS (ADR-0667): as PointLight's

    SpotLight()
        : color(1, 1, 1), intensity(1.0f),
          innerConeAngle(0.3f), outerConeAngle(0.5f),
          castsShadow(false) {}
    SpotLight(const Vec3& pos, const Vec3& dir, const Vec3& col,
              float intensity, float inner, float outer,
              bool shadow = false)
        : position(pos), direction(dir), color(col), intensity(intensity),
          innerConeAngle(inner), outerConeAngle(outer),
          castsShadow(shadow) {}
};

struct ShadowConfig {
    float bias = 0.005f;        // rasterization depth bias (shadow pass encoder)
    float normalBias = 0.02f;   // world-space lookup offset along the normal
    float pcfRadius = 1.0f;     // PCF tap spread in shadow-map texels
    int resolution = 2048;
    bool enabled = true;
    // Per-level overrides for the cascade fit (ShadowParams). 0 = unset (keep the
    // settings-driven default). A large world (CDLOD terrain) needs a much longer
    // shadow distance than the 150 m default, so the level can raise it.
    float distance = 0.0f;
    int   cascadeCount = 0;
};

// Artistic shadow response (ADR-0017 Phase 2). Shadow visibility becomes a
// color: occluded regions lerp toward `tint` (a deep blue reads richer than
// black), `strength` scales how dark full shadow gets on direct light, and
// `ambientStrength` is how much shadow also occludes the environment/IBL
// terms — the knob that makes shadows read under an HDR sky, whose energy
// otherwise arrives entirely through the unshadowed ambient path.
struct ShadowArtistic {
    // Defaults follow the ADR's own prescription ("a deep blue reads richer
    // than black"): the original strength 1.0 -> pure-black tint with HALF
    // the ambient also occluded made every unlit facade read as a void
    // (device: "shadows on buildings are straight up black"). Levels can
    // still author lighting.shadows.{strength, ambientStrength, tint}.
    float strength = 0.95f;
    Vec3 tint{0.09f, 0.11f, 0.17f};   // deep cool blue, not black
    float ambientStrength = 0.25f;    // shadow trims, not halves, the fill
};

// Procedural sky parameters (ADR-0016). Drive the analytic skybox and, via the
// reflection-probe bake, image-based lighting. A DayNightCycle writes these each
// frame; the defaults reproduce the original fixed daytime sky, so behavior is
// unchanged when nothing drives them.
struct ProceduralSky {
    Vec3  sunDirection{0.4, 0.8, -0.3};   // toward the sun (world space)
    Vec3  sunColor{1.0, 0.95, 0.8};       // sun disc / glow tint
    float sunDiscIntensity = 1.0f;        // disc brightness scale (0 at night)
    // The WIDE aureole + horizon glow, separately: a ridge between the
    // camera and the sun zeroes the disc but only softens this (terrain
    // horizon shadows). Equal to sunDiscIntensity when nothing is in the way.
    float sunGlowIntensity = 1.0f;
    Vec3  zenithColor{0.25, 0.45, 0.85};
    Vec3  horizonColor{0.6, 0.75, 0.9};
    Vec3  groundColor{0.35, 0.3, 0.25};
    // THE MOON (the month): a phase-lit sphere disc. The shader shades it
    // from `sunTrueDirection` — the SUN, not `sunDirection`, which carries
    // the active light (the moon itself at night) — so the crescent faces the
    // sun by construction. moonDiscIntensity 0 = below the horizon / none.
    Vec3  moonDirection{0.0, -1.0, 0.0};
    Vec3  sunTrueDirection{0.4, 0.8, -0.3};
    float moonDiscIntensity = 0.0f;
    float moonIllumination = 1.0f;    // lit fraction (glow scale)
    // ...its look (ADR-0642, lights.lua `moon`): x the disc's angular radius, y its aureole's width (radians), z the
    // aureole's strength, w the most of the screen's white the disc reaches
    float moonLook[4] = {0.01309f, 0.00436f, 0.06f, 1.2f};
    // THE STARS: the celestial frame (see DayNightState) and the field's
    // visibility (0 = none drawn). milkyWay scales the band's density + glow.
    Vec3  celestialX{1.0, 0.0, 0.0};
    Vec3  celestialY{0.0, 0.0, -1.0};
    Vec3  celestialZ{0.0, 1.0, 0.0};
    float starVisibility = 0.0f;
    float milkyWay = 1.0f;
    // LIGHT POLLUTION at the camera (0 = a dark-sky site, 1 = downtown): a
    // warm sky glow toward the city, the faint stars gone, no Milky Way.
    float lightPollution = 0.0f;
    Vec3  cityDirection{0.0, 0.0, 1.0};   // unit XZ direction toward the city

    // Procedural FBM clouds (ADR-0016 step 3). A sky-dome visual overlay, never
    // baked into reflection probes. cloudTime is the drift phase in seconds.
    bool  cloudsEnabled  = true;
    float cloudCoverage  = 0.5f;   // higher = more open sky (threshold)
    float cloudDensity   = 1.0f;   // overlay opacity
    float cloudScale     = 1.5f;   // noise frequency
    float cloudTime      = 0.0f;   // animation phase (advanced by the cycle)
};

// Physically-based scattering sky (cinematic-sky phase). Opt-in per level via
// "environment": {"sky": {"model": "scattering", ...}}. The backend computes a
// Hillaire-style transmittance LUT + sky-view LUT (recomputed only when the sun
// or these params change), the skybox samples them, IBL is baked from the same
// sky, and the lit pass swaps the exp height fog for per-channel Rayleigh+Mie
// aerial perspective. The sun disc/color follow SceneLighting::sun. Defaults are
// an Earth-like clear day; `turbidity` is the one-knob haze control.
struct SkyScatteringParams {
    bool  enabled = false;
    float planetRadius = 6360000.0f;      // ground radius (world meters)
    float atmosphereHeight = 100000.0f;   // shell thickness above ground (m)
    Vec3  rayleighBeta{5.802e-6f, 13.558e-6f, 33.1e-6f};   // scatter /m (λ⁻⁴ blue)
    float rayleighScaleHeight = 8000.0f;
    float mieBeta = 3.996e-6f;            // scatter /m (extinction = 1.11x)
    float mieScaleHeight = 1200.0f;
    float mieG = 0.8f;                    // forward-scatter lobe (sun haze glow)
    float turbidity = 1.0f;               // scales the Mie coefficients (haze)
    Vec3  groundAlbedo{0.30f, 0.30f, 0.30f};
    float brightness = 1.0f;              // artistic scale on the sky radiance
    float multiScatter = 1.0f;            // strength of the multi-scatter approx
    float aerialDensity = 1.0f;           // aerial-perspective distance scale
    float sunAngularRadius = 0.0047f;     // radians (~0.27°, the real sun)
};

// A REFLECTION PROBE'S CUBE FACE (ADR-0372): where it looks and which way is up on it, in the cube-map convention the
// shaders sample by (sky_cube.comp cubeDir). A camera built with Mat4::lookAt on these sees each face mirrored left to
// right (cube maps are left-handed); the renderer flips it as it stores the face.
inline void probeFaceBasis(int face, Vec3& forward, Vec3& up) {
    static const Vec3 f[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    static const Vec3 u[6] = {{0, 1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}, {0, 1, 0}, {0, 1, 0}};
    forward = f[face % 6];
    up = u[face % 6];
}

// THE PHYSICAL SKY THIS FRAME (ADR-0367; engine/sky/sky_atmosphere.h): when on, the renderer draws the sky, its light
// on surfaces and the haze from the atmosphere model -- a sky-view texture rebuilt each frame from the tables
// setSkyTables gave it, lit by the active light (the sun by day, the moon by night: SceneLighting::sun) and the other
// one -- in engine light units (ADR-0366). Off: the procedural sky (ProceduralSky) as before.
struct PhysicalSkyFrame {
    bool enabled = false;
    Vec3 lightDir{0, 1, 0};   float lightTop = 0;    // the active light: toward it, its illuminance above the air
    Vec3 otherDir{0, -1, 0};  float otherTop = 0;    // the other one (the moon by day, the sun by night)
    // that light at the ground, before the weather spreads any of it out (ADR-0650), and the share still a sharp beam
    Vec3 lightGround{0, 0, 0};  float lightSharp = 1;
    float cameraHeight = 2;                          // m above the ground the atmosphere stands on
    float groundRadius = 6360000, topRadius = 6460000;
    Vec3 rayleigh{5.802e-6, 13.558e-6, 33.1e-6};
    float rayleighHeight = 8000;
    float mieScatter = 3.996e-6f, mieExtinction = 4.40e-6f, mieHeight = 1200, mieG = 0.8f;
    Vec3 ozone{0.650e-6, 1.881e-6, 0.085e-6};
    Vec3 groundAlbedo{0.3, 0.3, 0.3};
    float sunAngularRadius = 0.0047f;
    float sunDisc = 1.0f;     // the disc's visibility (a ridge in front of it: 0)
    bool lightIsSun = true;   // the active light is the sun (its disc is drawn); else the moon, drawn as itself
    // the stars, the moon's phased disc and the city's glow were tuned against the old night exposure; this takes
    // them into units until they are physical too (ADR-0367)
    float celestialScale = 1.0f;
    // every glowing surface's emission into engine units (lights.lua emission_scale, ADR-0369)
    float emissionScale = 1.0f;
    // the city's glow on the sky (light pollution) into units: its old shape times this (ADR-0369)
    float cityGlowScale = 0.0f;
    // THE CLOUDS' LIGHT (ADR-0367): the sun (or the moon) as the cloud deck sees it, from its own height -- after
    // sunset at the street the deck is still in the sun, through the long reddening air: the red and pink undersides
    Vec3 cloudLightDir{0, 1, 0};
    Vec3 cloudLightColor{0, 0, 0};   // colour x illuminance (units)
    // THE SKY'S LIGHT ON A SURFACE of any facing (ADR-0371): E / pi as order-2 spherical harmonics, sun and moon together
    Vec3 irradianceSH[9];
};

// Volumetric cloud layer (cinematic-sky phase). Opt-in per level via
// "environment": {"clouds": {...}}. A slab [bottom, top] of raymarched clouds
// rendered at half resolution after the scene (depth-occluded) and upsampled
// bilaterally; replaces the 2D FBM sky overlay while active. Altitudes are
// world meters; the field drifts with the weather's wind (driftX/Z, CloudMapSystem).
struct VolumetricCloudParams {
    bool  enabled = false;
    float coverage = 0.35f;      // 0 = clear, 1 = overcast
    float bottom = 900.0f;
    float top = 1600.0f;
    // Extinction per metre inside the slab. 0.55 was not a volume coefficient —
    // at a ~17.5 m step it puts the per-step optical depth near 10, so the very
    // first non-empty sample saturated the ray and the march broke out of its
    // loop after ONE iteration. Visible brightness was then whatever density
    // that single jittered sample happened to hit, which is where the per-pixel
    // sparkle came from: neighbouring pixels sampled different points and
    // differed severalfold. At 0.05 a step is ~0.4-0.9 optical depths, so the
    // ray actually integrates across many samples and the noise averages out.
    // (metropolis_sky.json already authored 0.05 by hand; this makes the
    // default agree with the one level that had been tuned.)
    float density = 0.05f;       // extinction scale inside the slab
    // 0.0007: base tile 5.7 km, largest Perlin cell ~1.4 km (WS4 — was 0.0011,
    // cell ~900 m: "popcorn" cumulus and 8+ visible tile repeats at the
    // horizon; the weather map kills the repeats, this makes the puffs read).
    float noiseScale = 0.0007f;  // base noise frequency (1/m)
    float wind = 12.0f;
    int   steps = 40;            // view-march steps (perf/quality)
    int   lightSteps = 6;        // sun-march steps per lit sample
    float phaseG = 0.45f;        // Henyey-Greenstein silver-lining strength
    float farDistance = 30000.0f;
    float ambient = 0.5f;        // sky ambient reaching cloud interiors
    // Perlin-Worley detail erosion: how deep the 32^3 worley detail texture
    // eats into cloud edges (0 = solid billows, ~0.6 = ragged wisps). Matches
    // the 0.35 the old inline-fbm erosion hardcoded.
    float detailStrength = 0.35f;
    // WISPS (ADR-0384): how far the detail's lookup is swirled (Nubis' curl), with the wispy-to-billowy erosion, the
    // far banks' coarse erosion and the silver-lining lobe; 0: the old solid edges
    float wisps = 1.0f;
    // THE HIGH CLOUDS (ADR-0384, ADR-0797): the share of the sky, 0..1, under each kind of the high ice sheet -- cirrus
    // (hairs), the veil (cirrostratus) and ripples (cirrocumulus). The weather's while it runs
    float cirrus = 0.35f, veil = 0.0f, ripples = 0.0f;
    // CLOUD TYPES (ADR-0336; Schneider's Nubis): the weather map's G picks a type along an axis, the live weather's
    // [typeLo, typeHi] spread over it. Each type: its HEIGHT PROFILE as fractions of the deck (density rises from 0 at
    // profile[0] to full at [1], holds, and falls back to 0 between [2] and [3]), its density, how much the detail
    // erodes it, and its anvil (the top spreading out, cumulonimbus). Ordered along the axis; neighbours blend.
    // "typeRange" sets the range when the weather is off. With the weather map (ADR-0386) the types are clouds.lua's
    // (CloudMapSystem copies them in) and stand at their own heights, base..top metres, the profile over that span;
    // top <= base: the deck's (bottom..top) as before.
    struct CloudType { float profile[4]; float density; float erosion; float anvil; float base = 0.0f, top = 0.0f; };
    std::array<CloudType, 4> types{{
        {{0.00f, 0.08f, 0.22f, 0.34f}, 0.70f, 0.50f, 0.0f},   // stratus: a low flat sheet
        {{0.00f, 0.14f, 0.42f, 0.62f}, 0.85f, 0.80f, 0.0f},   // stratocumulus: lumpy, low
        {{0.00f, 0.15f, 0.55f, 1.00f}, 1.00f, 1.00f, 0.0f},   // cumulus: the deck's old single profile
        {{0.00f, 0.05f, 0.85f, 1.00f}, 1.60f, 0.60f, 1.0f},   // cumulonimbus: the full deck, an anvil
    }};
    float typeLo = 0.47f, typeHi = 0.75f;   // Fair's: mostly cumulus, a little stratocumulus
    // THE CLOUDS' DRIFT (x, z m; ADR-0337), integrated by CloudMapSystem: the march samples the air at the world plus
    // this, and the weather map is laid out in that air (ADR-0386) -- so it runs AGAINST the wind, minus the distance
    // the air has gone, for the clouds to go with it
    double driftX = 0.0, driftZ = 0.0;
    // the shape noise's frequency against noiseScale (clouds.lua shape_scale with the map: the noise shapes a cell's
    // inside, not the sky); 1 without
    float shapeScale = 1.0f;
    // the direction the cirrus streaks lie along (x, z; the weather map's, cloudCirrusSweep)
    float cirrusSweepX = 0.8f, cirrusSweepZ = 0.6f;
    // THE CLOUDS' SHADOW (ADR-0387): how much of the sun a cloud's heart takes (clouds.lua `shadow`; 0: none)
    float shadow = 0.0f;
};

// Aerial-perspective fog (ADR-0016 environment). Lit color lerps toward `color`
// by 1-exp(-density*dist) from the camera, so distant terrain dissolves into
// atmosphere — a depth cue that also hides the far clip / LOD seams. Mirrors the
// offline tracer's Scene::fog so both render paths match. density 0 = off.
struct FogParams {
    bool  enabled = false;
    Vec3  color{0.6, 0.7, 0.82};
    float density = 0.0f;
    // > 0: density decays with altitude (exp(-heightFalloff * y)) — low-lying
    // haze that aerial cameras see through instead of a distance white-out.
    float heightFalloff = 0.0f;
};

// UNDER THE WATER (#58): set each frame by UnderwaterSystem when the camera is below a water surface.
// The composite then absorbs light along each view ray's underwater path toward `color` (red first), lays
// moving caustics on the bed, and shows the surface from below: Snell's window straight up, the depths
// mirrored outside it. Inactive = no cost.
struct UnderwaterParams {
    bool  active = false;
    float surfaceY = 0.0f;         // the water surface over the camera (world y)
    float visibility = 12.0f;      // metres to ~1/e of the light (green channel)
    Vec3  color{0.03, 0.16, 0.18}; // the water's own colour (scatter tint), linear
};

struct SceneLighting {
    DirectionalLight sun;
    // The SUN's elevation truth even when `sun` (slot 0) carries the moon at
    // night (WS2): dusk predicates — vehicle lamps, street lights — key on
    // this, or the moon rising would read as daylight and switch them off.
    // A static-sun level never writes it; the default matches "sun is up".
    float solarElevation = 1.0f;
    // THE WORLD CLOCK, staged by DayNightSystem beside the sun: in-world hour
    // [0,24) and in-world hours per real second. The citysim bridge opens its
    // day at this hour and runs its schedules at this rate (one clock — rush
    // hour under a morning sky), keeping its own authored clock only where
    // no cycle is staged. -1 = none staged.
    float clockHours = -1.0f;
    float clockHoursPerSecond = 0.0f;
    // (the lights systems give off -- headlights, lamps, rooms, beacons, the flashlight -- are published on the
    // engine's light board and picked by LightSystem, ADR-0362; these are the level's own)
    // THE VIEWER'S ENCLOSURE (AudioSystem, every frame; the same box the walls and cabins muffle sound by): the
    // cabin they ride in, else the building they stand in, as a box -- centre, its horizontal axis u, half
    // extents (along u, across it, up). Glass inside it is the viewer's own window and reflects the room, not
    // the sky (mesh.frag, glass.metal; by glass_look.h). viewerBoxValid false: out in the open.
    bool viewerBoxValid = false;
    Vec3 viewerBoxCentre;
    Vec3 viewerBoxAxisU{1, 0, 0};
    Vec3 viewerBoxHalf;
    // ...and the ceiling over them (BuildingInteriorSystem, in a building; 0: none): its lit panels are what a night
    // window mirrors
    float viewerCeilingY = 0.0f;
    // The beacon flash clock and the night exposure adaptation (exposure /
    // authored exposure), published by DayNightSystem each frame so the
    // sprites and point lights flash and dim in step with the grown lamps.
    float beaconSeconds = 0.0f;
    float nightAdapt = 1.0f;
    std::vector<PointLight> pointLights;
    std::vector<SpotLight> spotLights;
    ShadowConfig shadow;
    ShadowArtistic shadowArtistic;
    ProceduralSky sky;
    FogParams fog;
    UnderwaterParams underwater;
    SkyScatteringParams skyScattering;      // cinematic-sky opt-in (per level)
    PhysicalSkyFrame physicalSky;           // the physical sky (ADR-0367), written by DayNightSystem
    VolumetricCloudParams volumetricClouds; // cloud-slab opt-in (per level)
    float exposure = 1.0f;
    float ambientMultiplier = 0.3f;   // the OLD sky's ambient strength; under the physical sky the cycle writes 1 (or the weather's scale)
    Vec3 ambientTint{1, 1, 1};   // grades the ambient/irradiance term only
};

// A BOX OF THE DRAWN WORLD, READ BACK (Renderer::requestSceneCapture, ADR-0656): each piece one mesh with all of its
// instances in the box baked into world space, and the material it was drawn with; the lights as the frame had them;
// the sky's radiance as the renderer's sky cube holds it (engine units, no sun disc; Vulkan's face order +X -X +Y -Y
// +Z -Z, each face skyCubeSize square, RGB floats; empty when the sky is not the physical one).
struct SceneCapture {
    struct Piece {
        RenderMesh mesh;             // world space; the vertex colour as drawn (it multiplies the albedo)
        Vec3 albedo{1, 1, 1}, emission{0, 0, 0};
        float metallic = 0, roughness = 1, opacity = 1;
        uint32_t surface = 0, flags = 0;
        bool textured = false;       // it had an albedo map (not read back: its colour is the albedo alone)
        bool terrain = false;
        int instances = 0;
    };
    std::vector<Piece> pieces;
    SceneLighting lighting;
    Vec3 lo, hi, eye;
    int skyCubeSize = 0;
    std::vector<float> skyCube;
};

struct ReflectionProbe {
    Vec3 position;
    float influenceRadius;
    Vec3 boxMin, boxMax;    // AABB for parallax correction
    int priority = 0;       // higher = preferred when overlapping
    bool indoor = false;    // a storey's probe (ADR-0380): indoor surfaces read only these, the street never

    ReflectionProbe() : influenceRadius(10.0f) {}
    ReflectionProbe(const Vec3& pos, float radius, const Vec3& bMin, const Vec3& bMax)
        : position(pos), influenceRadius(radius), boxMin(bMin), boxMax(bMax) {}
};

// OCCLUSION DEPTH (engine/occlusion.h): a small readback of a recent frame's depth, each texel
// the FARTHEST depth in its screen tile (reverse-Z: the minimum), and the clip transform that frame
// used (pixel y down: row 0 is the top). A few frames old by the time it is read.
struct OcclusionDepth {
    int width = 0, height = 0;        // tiles
    int tilePixels = 16;
    std::vector<float> depth;         // width * height, row-major from the top
    Mat4 viewProj;                    // world -> clip, y flipped (Vulkan framebuffer)
    Vec3 eye{0, 0, 0};
    Vec3 forward{0, 0, -1};
    uint64_t frame = 0;               // the renderer frame it was drawn in
    bool valid = false;
};

struct RenderStats {
    uint32_t drawCalls = 0;
    uint32_t instancedDrawCalls = 0;
    uint32_t totalInstances = 0;
    uint32_t entitiesSubmitted = 0;
    uint32_t trianglesDrawn = 0;   // color pass only (excludes shadow casters)
    // Instance-capacity overflow, per frame. Non-zero shadow/foliage counts mean
    // geometry was DROPPED this frame; instanceOverflow counts instances that
    // fell back to per-draw submission (correct image, draw-call cliff). Raise
    // the capacities (setInstanceCapacities) when these are non-zero.
    uint32_t instanceOverflow = 0;
    uint32_t shadowOverflow = 0;
    uint32_t foliageOverflow = 0;
    // Casters actually submitted to the shadow pass, summed over all cascades,
    // and terrain nodes likewise. The shadow pass re-submits the colour pass's
    // geometry per cascade and NOTHING counted it, so "shadows cost ~3x the
    // colour pass" was an inference rather than a measurement.
    uint32_t shadowCasters = 0;
    uint32_t shadowTerrainNodes = 0;
    // Draws the depth prepass recorded (ADR-0651: the near opaque scene, drawn again before the colour pass); not in
    // drawCalls
    uint32_t prepassDraws = 0;
    // MONOTONIC totals since startup (not per-frame) — the frame ledger diffs
    // them to get "resources created during this frame", the signature of a
    // hitch caused by creating something mid-play rather than by steady cost.
    // A backend that doesn't count leaves them 0 and the ledger reports none.
    uint64_t meshUploadsTotal = 0;
    uint64_t textureUploadsTotal = 0;
};

enum class CameraProjection { Perspective, Orthographic };

struct CameraState {
    Vec3 position;
    Vec3 target;
    Vec3 up;
    CameraProjection projection = CameraProjection::Perspective;
    float fovDegrees;       // vertical field of view (perspective)
    float orthoHeight;      // vertical world units visible (orthographic)
    float aspectRatio;
    float nearPlane;
    float farPlane;

    // Physical lens parameters of the view (docs/virtual-camera-plan.md).
    // Backends approximate them in post (DOF, distortion, CA, vignette); the
    // defaults are visually inert, so views that never touch this lose nothing.
    LensParams lens;

    CameraState()
        : position(0, 0, 3), target(0, 0, 0), up(0, 1, 0),
          fovDegrees(60.0f), orthoHeight(10.0f), aspectRatio(1.0f),
          nearPlane(0.1f), farPlane(1000.0f) {}
};

// One explicit XR view: matrices the renderer uses AS-IS. CameraState cannot
// express a headset's off-axis eye projection, so XR hands the renderer the
// finished matrices instead of a look-at description.
struct RenderViewDesc {
    Mat4 view;            // world -> eye
    Mat4 projection;      // reverse-Z, off-axis, GPU-ready
    int targetIndex = 0;  // color slice / texture index
};

// Per-frame XR render info, produced by XrCameraSystem (engine/systems) and
// handed to the renderer via Renderer::setXrViews. Contract: a compositor-
// owned backend MAY refine each view's ORIGIN-space eye pose/projection with
// a same-frame late latch (fresher anchor, exact current-drawable projection);
// it must NEVER touch worldFromOrigin — the locomotion base belongs to the
// game. That split is what makes "the renderer second-guessed the camera"
// structurally impossible.
struct XrRenderInfo {
    bool active = false;
    Mat4 worldFromOrigin;  // locomotion base: tracking origin in world space
    int viewCount = 0;
    RenderViewDesc views[2];
};

// Planetary atmosphere (procedural-planet-plan P3). A single-scattering Rayleigh+Mie
// glow the backend raymarches as a fullscreen pass and adds over the HDR scene. The
// values mirror the tested CPU reference (engine/procgen/atmosphere.cpp); build them
// with atmosphereParamsFor() for an Earth-like body. Sun direction/colour come from
// the scene's directional light, so they are not carried here. Backends without the
// pass ignore it (default no-op) — Metal is the first to implement it.
struct AtmosphereRenderParams {
    bool  enabled = false;
    Vec3  planetCenter{0, 0, 0};
    float planetRadius = 20.0f;
    float atmosphereRadius = 21.0f;
    Vec3  rayleighCoeff{20.0f, 47.0f, 115.0f};   // per length (already ∝ λ⁻⁴)
    float mieCoeff = 42.0f;
    float mieG = 0.76f;
    float rayleighScaleHeight = 0.25f;           // absolute world units
    float mieScaleHeight = 0.07f;
    float sunIntensity = 22.0f;
    int   viewSamples = 24;
    int   lightSamples = 8;
};

// Earth-like atmosphere for a body of `radius` at `center` (mirrors the CPU
// atmosphereEarth preset, scaled to the render-space radius). `thicknessFrac` is the
// shell height as a fraction of the planet radius (0.08 ≈ a clearly visible limb
// halo); `density` scales the scattering coefficients (brighter/deeper blue); and
// `sunIntensity` the overall glow strength. The level's "atmosphere" block overrides
// all three so the halo can be dialled without a recompile.
inline AtmosphereRenderParams atmosphereParamsFor(const Vec3& center, float radius,
                                                  float thicknessFrac = 0.08f,
                                                  float density = 1.0f,
                                                  float sunIntensity = 32.0f) {
    AtmosphereRenderParams a;
    a.enabled = true;
    a.planetCenter = center;
    a.planetRadius = radius;
    a.atmosphereRadius = radius * (1.0f + thicknessFrac);
    float thickness = a.atmosphereRadius - a.planetRadius;
    a.rayleighScaleHeight = thickness * 0.25f;
    a.mieScaleHeight = thickness * 0.07f;
    a.rayleighCoeff = Vec3(20.0f, 47.0f, 115.0f) * (density / radius);
    a.mieCoeff = 42.0f * density / radius;
    a.mieG = 0.76f;
    a.sunIntensity = sunIntensity;
    return a;
}

class Renderer {
public:
    virtual ~Renderer() = default;

    // Hand the windowing seam to backends that create their own surface from it
    // rather than from the opaque native handle. Vulkan needs this: the native
    // handle is null on Linux (window.cpp), so the backend asks the Window for a
    // surface via Window::createVulkanSurface (ADR-0057). The Application calls
    // this before initialize(); backends that bind via the native handle (Metal)
    // ignore it. Default no-op so NullRenderer and other backends stay valid.
    virtual void setWindow(Window* /*window*/) {}

    // windowHandle is an opaque native OS window pointer (e.g. NSWindow* on
    // macOS) from Window::nativeWindowHandle() — never a windowing-library type.
    virtual bool initialize(void* windowHandle, int width, int height) = 0;
    virtual void shutdown() = 0;
    virtual void resize(int width, int height) = 0;

    virtual MeshHandle uploadMesh(const RenderMesh& mesh) = 0;
    // Two-phase upload (PreparedMesh above): prepareMesh is safe on any thread and touches no
    // renderer state; uploadPrepared runs on the render thread. The defaults keep the mesh and
    // upload it through uploadMesh.
    virtual PreparedMesh prepareMesh(RenderMesh&& mesh) const { return prepareRawMesh(std::move(mesh)); }
    virtual MeshHandle uploadPrepared(PreparedMesh&& mesh) { return uploadMesh(mesh.raw); }
    virtual void removeMesh(MeshHandle handle) = 0;
    virtual BoundingSphere getMeshBounds(MeshHandle handle) const = 0;
    // A MESH THAT FOLLOWS BONES (ADR-0821): a character seen close, moved to its pose on the GPU. `mesh` is the body at
    // rest, `weights` one a vertex. It is drawn as any mesh is, and poseMeshes, once a frame before it is drawn, says
    // where its bones are: for every mesh of one body, `rows` has 12 floats a joint, the three rows of the matrix that
    // takes a resting point to where that joint has it. `cut`: it jumped there, and did not move there from last frame's.
    // A backend without it says so, and the mesh stays as it was uploaded.
    virtual bool supportsPosedMeshes() const { return false; }
    virtual MeshHandle uploadPosedMesh(const RenderMesh& mesh, const std::vector<VertexWeights>& /*weights*/) { return uploadMesh(mesh); }
    virtual void poseMeshes(const std::vector<MeshHandle>& /*meshes*/, const std::vector<float>& /*rows*/, bool /*cut*/) {}
    // (`channels` 2 keeps two channels on the GPU where the backend can: a normal's x and z, Vulkan's RG8; the others
    // read the same .rg from RGBA)
    virtual TextureHandle uploadTexture(int width, int height, int channels,
                                        const uint8_t* data) = 0;
    // A COLOUR PICTURE FROM A FILE (sRGB, as glTF stores base colour and emission), read by the shaders as amounts of
    // light. What the engine bakes itself is already that and goes up with uploadTexture. A backend that can leaves the
    // decoding to the GPU; this one decodes here, in 8 bits, which rounds the darkest colours.
    virtual TextureHandle uploadColorTexture(int width, int height, int channels, const uint8_t* data) {
        if (!data || width <= 0 || height <= 0) return TextureHandle{};
        std::vector<uint8_t> light(data, data + static_cast<std::size_t>(width) * height * channels);
        for (std::size_t i = 0; i < light.size(); ++i)
            if (static_cast<int>(i % channels) < 3)   // (the fourth is opacity, never encoded)
                light[i] = static_cast<uint8_t>(std::lround(srgbToLinear(light[i] / Real(255)) * 255));
        return uploadTexture(width, height, channels, light.data());
    }
    // An RGBA8 texture WITHOUT SMALLER COPIES: far off, a pixel reads one texel of it, and the frame's anti-aliasing
    // averages what it is shown, as it does with geometry. For light brighter than the screen's white (the far city's
    // windows, ADR-0801), where a copy averaged beforehand spreads one window's white over the whole pixel. A backend
    // that cannot keeps its ordinary upload.
    virtual TextureHandle uploadTextureSharp(int width, int height, const uint8_t* rgba) {
        return uploadTexture(width, height, 4, rgba);
    }
    // Float (HDR) texture upload — e.g. equirectangular environment maps decoded
    // from Radiance .hdr. `data` is linear RGB(A), `channels` 3 or 4. Stored as a
    // half-float texture. Default no-op so non-HDR-capable backends stay valid.
    virtual TextureHandle uploadTextureHDR(int /*width*/, int /*height*/,
                                           int /*channels*/, const float* /*data*/) {
        return TextureHandle{};
    }
    virtual void removeTexture(TextureHandle handle) = 0;

    // Bind an equirectangular HDR texture as the scene environment, driving the
    // skybox and (via the reflection-probe bake) image-based lighting — see
    // ADR-0016. An invalid handle restores the procedural sky. No-op by default.
    virtual void setEnvironmentMap(TextureHandle /*equirect*/) {}
    // TERRAIN HORIZON (mountain shadows at landscape scale, see
    // engine/procgen/terrain_horizon.h): an R8 texture of sin(horizon
    // elevation) toward the slot-0 light over the square world
    // [originX, originX + extent) x [originZ, originZ + extent), encoded
    // encodeLo..encodeHi. The lit pass shadows fragments whose light sits
    // below it. An invalid handle switches it off. No-op by default.
    // REFLECTION PROBES (ADR-0372): the draws between beginProbeFace and endProbeFace are captured into probe `probe`'s
    // cube face `face` (0..5: +X -X +Y -Y +Z -Z, probeFaceBasis) seen from `eye` -- what the surfaces are (albedo,
    // normal, roughness, emission, distance), to be relit -- not drawn to the screen. A frame takes at most a couple of
    // faces; the rest of the begins in it are dropped (their draws too). False: no probes on this renderer.
    virtual bool supportsProbeCapture() const { return false; }
    virtual void beginProbeFace(uint32_t /*probe*/, int /*face*/, const Vec3& /*eye*/) {}
    virtual void endProbeFace() {}
    // THE FRAME'S MEASURED BRIGHTNESS (ADR-0368, auto exposure): the log2 of the scene's average luminance in engine
    // units (the middle of a histogram of the drawn frame, before exposure), a couple of frames old. False: no
    // measurement (a renderer that does not take one, or none yet).
    virtual bool measuredSceneLuminance(float& /*log2Units*/) const { return false; }
    // ...and its HIGHLIGHTS (ADR-0378): the log2 luminance the brightest 3% of the frame reaches (its 97th percentile),
    // so the exposure can keep them from washing out to white -- a night tower's lit windows.
    virtual bool measuredSceneHighlight(float& /*log2Units*/) const { return false; }
    // ...and what the brightest LuminanceMeter::LIGHT_SHARES of it reach: lights too few to be 3% of the frame.
    virtual bool measuredSceneLights(std::array<float, LuminanceMeter::LIGHT_SHARES.size()>& /*log2Units*/) const { return false; }
    // THE PHYSICAL SKY's tables (ADR-0367: sky_atmosphere.h AtmosphereTables): transmittance and multiple scattering,
    // RGB floats row by row. Uploaded when the atmosphere changes; the sky-view pass samples them each frame.
    virtual void setSkyTables(const float* /*transmittance*/, int /*tw*/, int /*th*/, const float* /*multiScatter*/,
                              int /*mw*/, int /*mh*/) {}
    // THE WEATHER MAP (ADR-0386, engine/sky/cloud_map.h): an RGBA8 texture -- footprint, type, the cell's height --
    // over the square [originX, originX + extent) x [originZ, ...) of the AIR (the world plus the clouds' drift).
    // The march places its clouds by it, and the ground's cloud shadows (ADR-0387) come from it. An invalid handle: the
    // noise places them, as before, and they cast none. No-op by default (WebGPU); Vulkan and Metal take it.
    virtual void setCloudMap(TextureHandle /*map*/, double /*originX*/, double /*originZ*/, float /*extent*/) {}
    virtual void setTerrainHorizon(TextureHandle /*map*/, float /*originX*/,
                                   float /*originZ*/, float /*extent*/,
                                   float /*encodeLo*/, float /*encodeHi*/) {}
    // TERRAIN NORMAL MAP (ADR-0205, engine/procgen/terrain_world_map.h): a two-channel texture of the ground's normal
    // (x, z; 0..1 for -1..1) over the square [originX, originX + extent)^2. The terrain (FLAG_TERRAIN) lights by it
    // instead of its vertex normals beyond the camera distance where its mesh grows coarser than a texel, blended in
    // over [fadeStart, fadeEnd]. An invalid handle switches it off. No-op by default (Vulkan and Metal have it).
    virtual void setTerrainNormalMap(TextureHandle /*map*/, float /*originX*/, float /*originZ*/, float /*extent*/,
                                     float /*fadeStart*/, float /*fadeEnd*/) {}
    // TERRAIN SURFACE MAPS (ADR-0208, the same square): `cover`, four channels -- the ground-cover weights grass, dirt,
    // sand, snow (rock the rest) -- which the terrain's layers take over from its vertices' over [fadeStart, fadeEnd];
    // `macro`, four -- convexity (0.5 flat, 0 a gully, 1 a ridge), wetness, the rock's band tone (0.5: none) and its
    // stains (ADR-0213: streaks below ledges, creases) -- shading the ground everywhere. Invalid
    // handles switch them off. No-op by default (Vulkan and Metal have it).
    virtual void setTerrainSurfaceMaps(TextureHandle /*cover*/, TextureHandle /*macro*/, float /*originX*/, float /*originZ*/,
                                       float /*extent*/, float /*fadeStart*/, float /*fadeEnd*/) {}
    virtual RenderStats getRenderStats() const = 0;
    // The newest occlusion depth the GPU has finished (engine/occlusion.h), or null where the
    // backend has none (the caller then culls by frustum only).
    virtual const OcclusionDepth* occlusionDepth() const { return nullptr; }
    // THE SUN'S SHADOW BOXES this frame (ADR-0581): the cascades setLights fitted (cascade_fit.h), into `out`, and how
    // many. RenderSystem keeps a caster the camera does not see, but whose shadow can fall in one, as a shadow-only
    // draw. 0 (the default): no sun shadows this frame, or a backend that does not say.
    virtual int shadowCascades(CascadeFit* /*out: 4*/) const { return 0; }
    // THE RAIN MAP'S BOX this frame (ADR-0612; #377 review 1), marked `own`, on a frame the map is drawn: RenderSystem
    // keeps what stands in it as a shadow-only draw too, so the map sees the cover behind and beside the camera, and at
    // night with no sun cascades. false: dry, or a backend without one.
    virtual bool rainReach(CascadeFit& /*out*/) const { return false; }

    // Per-frame instance buffer capacities (general/shadow/foliage). A big level
    // (8 km city) raises these at load; small levels keep the lean defaults.
    // Values below the backend's defaults are clamped up — shrinking buys
    // nothing and risks overflow. Safe between frames; no-op by default.
    virtual void setInstanceCapacities(uint32_t /*instances*/, uint32_t /*shadow*/,
                                       uint32_t /*foliage*/) {}
    // GPU execution time of the most recently COMPLETED frame, in ms; 0 when
    // the backend can't measure it (the frame ledger then shows no GPU column).
    // Necessarily lags the current frame — the GPU runs behind the CPU — so it
    // is a rolling truth, not this frame's cost. It is also the only timing
    // that survives a vsync block: when the swapchain makes the CPU wait, the
    // ledger's acquire phase inflates without any work being done, and this
    // number is what says whether the GPU was actually busy that whole time.
    virtual float lastGpuFrameMs() const { return 0.0f; }

    // Present without waiting for the display refresh. Measurement-only:
    // while vsync is on, frame time is quantised to the refresh interval, so
    // removing 4 ms of GPU work changes NOTHING measurable — the frame just
    // waits the same. Ranking passes by frame time therefore requires turning
    // this off first (PassCost does, and restores it). Returns false when
    // the backend can't control presentation pacing — a compositor-driven
    // surface (visionOS) owns it — so callers can say the measurement is
    // unreliable rather than report noise.
    virtual bool setPresentSync(bool /*enabled*/) { return false; }

    // One-shot frame capture at RUNTIME (the control channel's `shot`): write
    // the next composited frame to `path` as PNG. The RT_FRAME_DUMP env path
    // keeps its settle-first frame-90 behavior; this fires on the very next
    // frame — the caller has already framed the camera and waited out any
    // bake. Returns false when the backend can't capture (Metal and Vulkan
    // can; WebGPU and the null renderer can't), so callers can report
    // "unsupported" instead of hanging on a
    // file that will never appear.
    virtual bool requestFrameDump(const std::string& /*path*/) { return false; }
    // WHAT IS DRAWN INSIDE A BOX, CAPTURED (ADR-0656; the control channel's `scene_glb`): over the next `frames` frames,
    // every mesh instance drawn whose bounds reach into [lo, hi] is collected once (turn the camera meanwhile: a frame
    // draws only what it sees, and what casts a shadow into it), read back from the GPU into world space, and handed to
    // `done` with the frame's lights and sky. Not taken: the GPU crowd, the sea's camera grid, grass. Returns false
    // when the backend cannot read its meshes back (Vulkan can).
    virtual bool requestSceneCapture(const Vec3& /*lo*/, const Vec3& /*hi*/, int /*frames*/,
                                     std::function<void(SceneCapture&&)> /*done*/) { return false; }
    // What the backend holds on the GPU, one line (the control channel's mem?). Empty
    // when it does not count.
    virtual std::string memoryReport() const { return ""; }

    virtual void beginFrame() = 0;
    virtual void setCamera(const CameraState& camera) = 0;

    // XR (engine/xr/): the headset backend this renderer owns, or nullptr —
    // the visionOS Metal backend returns its CompositorServices adapter; all
    // other backends (and macOS Metal) inherit nullptr and XR stays inert.
    virtual XrBackend* xrBackend() { return nullptr; }

    // Explicit per-view matrices for XR frames. Called by RenderSystem after
    // setCamera when XR is active; setCamera still runs every frame and
    // remains the mono truth (culling, audio, effects). Default: ignore.
    virtual void setXrViews(const XrRenderInfo& /*info*/) {}

    // The GAMEPLAY camera's position — the locomotion-base hint for
    // head-tracked surfaces. XrCameraSystem calls this each frame BEFORE it
    // rewrites the shared camera to follow the head; the base-follow must
    // track gameplay movement (teleports, vehicles), never head motion.
    virtual void setXrBaseHint(const Vec3& /*worldPosition*/) {}

    virtual void setLights(const SceneLighting& lighting) = 0;
    virtual void drawMesh(MeshHandle handle, const Mat4& transform,
                          const RenderMaterial& material) = 0;
    // Draw many instances of one mesh (world-space transforms, one material for
    // all). Default loops drawMesh: backends that batch by mesh handle (the Metal
    // backend) already coalesce these into a single instanced draw, so the win
    // here is CPU-side (one InstanceGroup vs. thousands of entities). A backend
    // may override for a more direct path. (std::span is C++20; we are C++17.)
    virtual void drawMeshInstanced(MeshHandle handle,
                                   const std::vector<Mat4>& transforms,
                                   const RenderMaterial& material) {
        // (a backend without instancing: the bottom row's per-instance DATA -- a grass rank and its ground's
        // slope, a signal's state, read only by the Vulkan shaders -- must not reach its model matrix as a w)
        for (Mat4 m : transforms) { m.m[3][0] = m.m[3][1] = m.m[3][2] = 0; drawMesh(handle, m, material); }
    }
    // A MOVING DRAW (ADR-0662): the same draw, with where it stood LAST FRAME beside it (an instance's pose then, row for
    // row), so the backend can write each pixel's motion for the temporal resolve. The render system works the last
    // frame's pose out from the step poses it already blends between. A backend without motion draws it as still.
    virtual void drawMeshMoving(MeshHandle handle, const Mat4& transform, const Mat4& /*prevTransform*/,
                                const RenderMaterial& material) {
        drawMesh(handle, transform, material);
    }
    virtual void drawMeshInstancedMoving(MeshHandle handle, const std::vector<Mat4>& transforms,
                                         const std::vector<Mat4>& /*prevTransforms*/, const RenderMaterial& material) {
        drawMeshInstanced(handle, transforms, material);
    }
    virtual void setReflectionProbes(const std::vector<ReflectionProbe>& /*probes*/) {}
    // RAY-TRACED REFLECTIONS (ADR-0376): what a reflection ray may hit -- the near instances, nearest first, as the
    // engine picked them (raytrace rules, lights.lua) -- held until the next call. `memoryShare`: the most of the device
    // memory free at the first call that the structures may ever take (Glenn: "not blow up my gpu"). `rules`: near,
    // fade (m) and the roughest surface that casts a ray; then the viewer's own window glass's near and fade (ADR-0649); then the
    // lamps a pixel traces a shadow ray to (0..4, ADR-0667) and the least share of its strongest lamp's light another
    // must bring there to be traced.
    struct RayInstance {
        MeshHandle mesh;
        Mat4 transform;
        RenderMaterial material;   // what the rays' hit shading lights it as
    };
    // A ray instance's transform as the acceleration structure takes it: its top three rows, 3x4. The bottom row
    // (data: a lamp mask, a person's wetness) is never part of it.
    static void rayTransformRows(const Mat4& m, float out[12]) {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c) out[r * 4 + c] = static_cast<float>(m.m[r][c]);
    }
    virtual bool supportsRayQuery() const { return false; }
    // ...handed over in its two halves (ADR-0623), each nearest first with its distance: the static world, resolved again
    // only when `staticRevision` changes (it is picked again every 5 m or 60 frames; its 15,000 instances were copied
    // and resolved every frame), and the movers, every frame. The backend merges them by distance.
    using RayNear = std::vector<std::pair<Real, RayInstance>>;
    // THE LIGHT PROBES (ADR-0627; shaders/vulkan/gi_common.glsl): boxes of probes round the camera, each gathering the
    // light that reaches it by rays against the near scene, a few a frame, which surfaces take as their indirect light
    // in place of the sky's alone. A level's `render.gi` block (level_params); off without it, and on backends without
    // ray queries (Metal) -- the sky's light then, as before.
    struct GiSettings {
        bool on = false;
        Real spacing[2] = {2.5, 7.5};                 // metres between probes, the fine box and the coarse one
        int counts[2][3] = {{24, 8, 24}, {24, 8, 24}};   // probes along x, y (up), z
        int probesPerFrame = 1024;                    // updated a frame (each 64 rays)
        Real hysteresis = 0.97;                       // how much of what a probe held stays at an update
        Real rayReach = 200.0;                        // metres a probe's ray may go
        Real normalBias = 0.6, viewBias = 0.3;        // metres a surface's sample point moves off it, and toward the eye
                                                      // (about a quarter of the fine spacing: DDGI's proportion)
        Real fadeProbes = 2.0;                        // the coarse box's edge fades to the sky over this many probes
    };
    virtual void setGlobalIllumination(const GiSettings& /*settings*/) {}
    // THE GROUND UNDER THE PROBES (ADR-0627): the terrain is not in the near scene, so a probe's ray that goes down and
    // meets nothing lands on the ground there -- its height per probe column, which the engine samples (the one ground
    // rule, terrain_ground.h). giGroundColumns: the columns box `box` wants round `camera` (the first one's x, z, the
    // spacing, how many along x and z); false when the probes are off. setGiGround: their heights, x fastest.
    virtual bool giGroundColumns(int /*box*/, const Vec3& /*camera*/, double& /*x0*/, double& /*z0*/, double& /*spacing*/, int& /*nx*/,
                                 int& /*nz*/) const { return false; }
    virtual void setGiGround(int /*box*/, double /*x0*/, double /*z0*/, double /*spacing*/, int /*nx*/, int /*nz*/,
                             const std::vector<float>& /*heights*/) {}
    // THE PROBES READ BACK (`gi?`, gi_dump.h): requestGiDump copies them once at the next update; giDump hands over the
    // last copy (false: none yet)
    virtual void requestGiDump() {}
    // THE ROOM PROBES (room-probes plan): the light probes inside the rooms round the camera, each room's grid whole
    // (roomGrids: `positions` every grid point, `placed` which are probes -- the rest are never gathered nor read), the
    // grids themselves (where each one's points start, its box and its counts: rooms first, each storey's open space
    // after them), and a key naming the set -- the same key again keeps the probes gathered; an empty set frees them.
    // A grid in the last set as well (the same box and counts: a storey kept as the camera climbs) keeps its probes and
    // their light; a new one's light comes in over `ramp` seconds once gathered, and a dropped one's goes over the same.
    // At most 8,192 points and 128 grids.
    struct RoomProbeGrid {
        float centre[2] = {0, 0}, u[2] = {1, 0};   // the box in plan: its middle and its long axis (world XZ)
        float halfU = 0, halfV = 0, floorY = 0, ceilY = 0, inset = 0.35f;
        float ramp = 0.5f;
        int count[3] = {1, 1, 1};                  // points along u, up, across
        int first = 0;                             // its first point in `positions`
    };
    virtual void setRoomProbes(const std::vector<Vec3>& /*positions*/, const std::vector<uint8_t>& /*placed*/,
                               const std::vector<RoomProbeGrid>& /*grids*/, uint64_t /*key*/) {}
    virtual bool giDump(GiProbeDump& /*out*/) const { return false; }
    virtual void setRayScene(const RayNear& /*staticNearestFirst*/, uint64_t /*staticRevision*/, const RayNear& /*moversNearestFirst*/,
                             float /*memoryShare*/, const float /*rules*/[7]) {}

    // THE GPU CROWD (the 100k plan's mid-range band on compute): far travellers placed by a compute shader from their
    // route and clock -- see shaders/vulkan/crowd.comp. The caller keeps the data; a backend copies what changed.
    //   kinds:  what each traveller is drawn as (mesh, material, height above the road, how far it is drawn)
    //   links:  6 floats per road link (its from and to ends, heights included), the routes' geometry
    //   routes: 2 uints per entry (link, the route's running distance at that link's start, as float bits)
    //   agents: one CrowdAgent per traveller slot; `dirty` the slots changed since the last call (all: everything)
    // A backend without it returns false from supportsGpuCrowd and the caller places them itself (CityRenderSystem::placeFarCrowd).
    struct CrowdKind {
        MeshHandle mesh;
        RenderMaterial material;
        float yOffset = 0.0f;
        float maxDistance = 2000.0f;
        float minDistance = 0.0f;   // stand-ins are for distance: none nearer than this
        bool castsShadow = false;   // drawn into the shadow cascades too (the near walkers', ADR-0528)
        // SKINNED ON THE GPU (ADR-0691, #407 step 2): `mesh` is a bind-pose body whose vertices carry their joints and
        // weights in the texcoord (packSkinInfluences), posed by each record's clips (setCrowdClips)
        bool skinned = false;
    };
    struct CrowdAgent {   // 32 bytes, as crowd.comp reads it
        uint32_t routeOff = 0, routeLen = 0;
        float dist0 = 0, t0 = 0, speed = 0, side = 0;
        uint32_t kind = 0, live = 0;   // live: bit 0; bits 8..15 how wet, 0..255 (ADR-0616)
    };
    // A POSED WALKER (ADR-0528): a near person, slid by crowd.comp from where it was to where it is (its heights and
    // headings both ends), drawn as `kind` at `scale`. A tick record (ADR-0528: a walker with no capsule) slides
    // along the sim's tick; a STEP record (`flags` & kPosedStep: a walker with a body, ADR-0691) along the engine's
    // fixed step, as an entity is drawn between its last two step poses.
    // ITS POSE (ADR-0691) on a skinned kind: clip A at time tA, blended over clip B at tB by `blend` (A's weight),
    // each from its value at the slide's start (0) to its end (1); times run on unwrapped (a loop wraps on the GPU).
    // clipB = kNoClip: A alone. 80 bytes, as crowd.comp reads it.
    static constexpr uint32_t kNoClip = 0xFFFFu;
    static constexpr uint32_t kPosedStep = 1u;
    struct CrowdPosed {
        float from[3] = {0, 0, 0}, to[3] = {0, 0, 0};
        float yawFrom = 0, yawTo = 0;   // atan2(heading.x, heading.y), as the CPU poses
        float scale = 1;
        uint32_t kind = 0;
        float wet = 0;                  // how wet (ADR-0616)
        uint32_t clips = kNoClip | (kNoClip << 16);   // clip A (low 16 bits), clip B (high): setCrowdClips' indices
        float tA0 = 0, tA1 = 0, tB0 = 0, tB1 = 0;
        float blend0 = 1, blend1 = 1;
        uint32_t flags = 0;
        float pad = 0;
    };
    // THE CLIPS THE CROWD IS POSED BY (ADR-0691): each clip sampled at a fixed rate into `frames` -- per frame
    // kCrowdJoints joints, each 12 floats (an affine skinning matrix's three rows), the body's framing folded in --
    // and looped by the GPU between its frames.
    static constexpr uint32_t kCrowdJoints = 24;
    struct CrowdClip {
        uint32_t firstFrame = 0, frames = 1;
        float fps = 30, duration = 0;   // (frames / fps = duration for a loop)
    };
    virtual bool supportsGpuCrowd() const { return false; }
    // FLAG_IMPOSTOR_VIEWS drawn: without it the forest's far trees are the crossed cards
    virtual bool supportsImpostorViews() const { return false; }
    // The physical sky (ADR-0367) drawn, its real-units light and night exposure with it: where it is not,
    // DayNightSystem runs the classic day model instead (a physical night under the old shaders is a white screen).
    // Vulkan and Metal; WebGPU runs the classic day.
    // LOCAL EXPOSURE (ADR-0812): how much of the way the picture's wide bright parts, and its wide dark ones, are brought
    // toward mid grey, and the most either is moved (stops). Zeros: one exposure for all of it. Metal so far.
    struct LocalExposure {
        float highlights = 0.0f, shadows = 0.0f, most = 1.5f;
    };
    LocalExposure localExposure;
    virtual bool supportsPhysicalSky() const { return false; }
    // FLAG_LOD_BAND drawn (the dithered band): without it a surface draws whole, so a caller crossfading two
    // models with it would draw both at once
    virtual bool supportsLodBand() const { return false; }
    // How many point and spot lights a frame may hand setLights (besides the sun): a forward renderer loops a fixed
    // 32 in every pixel (one slot is the sun's); a clustered one (ADR-0361) lights each pixel from its own short list,
    // so thousands. LightSystem sizes its budgets to it (ADR-0362).
    virtual int lightCapacity() const { return 31; }
    virtual void setCrowdKinds(const std::vector<CrowdKind>& /*kinds*/) {}
    virtual void setCrowdLinks(const std::vector<float>& /*sixPerLink*/) {}
    virtual void setCrowdRoutes(const std::vector<uint32_t>& /*pairs*/, std::size_t /*firstChanged*/) {}
    virtual void setCrowdAgents(const std::vector<CrowdAgent>& /*agents*/, const std::vector<uint32_t>& /*dirty*/,
                                bool /*all*/) {}
    virtual void setCrowdClock(float /*simSeconds*/) {}
    // The posed walkers (ADR-0528), all of them each time they change; and how far through the sim's tick the frame is
    // drawn (0..1, the slide's fraction: tick_slide.h)
    // `newTick`: the tick records are a new tick's (last frame's tick fraction was the tick before's). The step
    // records' clock: how far through the fixed step the frame is drawn, and last frame's in this step's terms.
    virtual void setCrowdPosed(const std::vector<CrowdPosed>& /*posed*/, bool /*newTick*/) {}
    virtual void setCrowdPosedClock(float /*tickFraction*/, float /*stepFraction*/, float /*stepPrevFraction*/) {}
    virtual void setCrowdClips(const std::vector<float>& /*frames*/, const std::vector<CrowdClip>& /*clips*/) {}
    virtual uint32_t crowdTravellers() const { return 0; }   // live records last uploaded (telemetry)
    virtual uint32_t crowdDrawn() const { return 0; }        // instances the GPU emitted, a frame or two ago

    // Set (or clear, via `enabled = false`) the planetary atmosphere glow pass
    // (procedural-planet-plan P3). Backends without the pass ignore it. No-op default.
    virtual void setAtmosphere(const AtmosphereRenderParams& /*atmosphere*/) {}

    // Draw one CDLOD terrain node (ADR-0036): a world-space mesh (identity
    // transform) whose vertices carry a baked morph target in Vertex::tangent.
    // morphStart/morphEnd is the camera-distance band over which the terrain
    // vertex shader morphs the node toward the coarser level. The default falls
    // back to a plain draw (no morph) so backends without a terrain pipeline still
    // render the node.
    virtual void drawTerrain(MeshHandle handle, const RenderMaterial& material,
                             float morphStart, float morphEnd) {
        (void)morphStart;
        (void)morphEnd;
        drawMesh(handle, Mat4(), material);
    }

    virtual void endFrame() = 0;

    // THE GAME UI LAYER. Textured quads in screen pixels, drawn after the
    // scene is tonemapped -- so no exposure, bloom or fog touches them -- and
    // before the debug UI, alpha-blended in submission order. Not ImGui: the
    // debug overlay is for developers and can be hidden; this is what a
    // player's tools (the map) draw with. A backend without the layer
    // ignores the list (Vulkan implements it).
    struct UiQuad {
        TextureHandle texture;            // invalid = solid colour
        // Corners TL, TR, BR, BL in FRAMEBUFFER pixels (x right, y down), so a
        // quad may rotate (a map's you-are-here arrow).
        float x[4] = {0, 0, 0, 0}, y[4] = {0, 0, 0, 0};
        float u[4] = {0, 1, 1, 0}, v[4] = {0, 0, 1, 1};
        // Multiplies the texel; display (sRGB-encoded) values, straight alpha.
        float r = 1, g = 1, b = 1, a = 1;
        // An axis-aligned quad from a pixel rectangle.
        static UiQuad rect(float x0, float y0, float x1, float y1) {
            UiQuad q;
            q.x[0] = x0; q.y[0] = y0; q.x[1] = x1; q.y[1] = y0;
            q.x[2] = x1; q.y[2] = y1; q.x[3] = x0; q.y[3] = y1;
            return q;
        }
    };
    // This frame's UI (drawn once, then cleared: submit every frame it shows). Each call ADDS to the frame's
    // list -- the map, the HUD, the watch's dial all submit -- drawn in the order submitted.
    virtual void submitUi(const std::vector<UiQuad>& /*quads*/) {}

    // Debug-UI (Dear ImGui) backend hooks — see ADR-0011. No-ops unless a
    // backend implements them and the build defines RT_ENABLE_IMGUI; engine
    // code never sees ImGui types. The per-frame new-frame/submit are handled
    // internally inside beginFrame()/endFrame(); only setup/teardown are here.
    // windowHandle is the same opaque native pointer passed to initialize().
    virtual void initDebugUi(void* /*windowHandle*/) {}
    virtual void shutdownDebugUi() {}

    // Runtime toggles for post-processing effects (debug/tuning)
    // XR world scale: how many world units the user traverses per real
    // meter. >1 makes the user FEEL larger (wider virtual IPD, longer
    // strides — the world reads smaller); 1 = life-size. Head-tracking
    // backends apply it to head/eye translations; ignored elsewhere.
    float xrWorldScale = 1.0f;

    bool ssaoEnabled = true;
    bool ssrEnabled = true;
    // the ray-traced reflections near the camera (ADR-0376): also need ray queries on the GPU (supportsRayQuery) and
    // the physical sky; the Debug window's SSR header switches it (ADR-0505)
    bool rayTracedReflectionsEnabled = true;
    bool reflectionProbesEnabled = true;

    // Cinematic sky runtime gates (AND-ed with the level's opt-in params, so a
    // HUD toggle can kill either without reloading). cloudStepsOverride > 0
    // replaces the level's view-march step count (quality/perf knob).
    bool skyScatteringEnabled = true;
    bool volumetricCloudsEnabled = true;
    int  cloudStepsOverride = 0;
    // THE WIND (ADR-0337, engine/wind.h): set each frame by DayNightSystem from the weather -- where the air goes (x, z,
    // unit), m/s at 10 m, and how squally. The clouds drift along it, grass and trees sway with it, the sea's wave
    // trains turn to it and grow with it.
    float windDir[2] = {0.94f, 0.34f};
    float windSpeed = 6.0f;
    float windGust = 0.35f;
    float windDrift[2] = {0.0f, 0.0f};   // m: how far the air has gone (Wind::drift): the gust patches' offset
    // THE RAIN AT THE CAMERA (ADR-0612, #377 step 2): set each frame by WeatherSimSystem from the weather's field -- mm an
    // hour falling where the camera is. Above 0 the rain map is kept (drawn top-down round the camera, again only when
    // the camera has moved a step); at 0 its pass is skipped and nothing reads it.
    float rainAtCamera = 0.0f;
    // THE WAVE CLOCK the shaders drew the last frame with (s: the globals' wind1.w -- the sway, the sea's whitecaps), set
    // by the backend each frame, so the CPU can read what was drawn (the spray off a breaking whitecap, ADR-0619)
    float windClock = 0.0f;
    // THE FALLING RAIN'S LOOK this frame (ADR-0633), set by RainSystem from wetness.lua's `rain` at the rain at the
    // camera: x how far the rain has fallen (m, on the frame's clock: the far streaks fall with the near drops), y the
    // far streaks' length, z their brightness, w the share of cells streaked; and rainWind: xy the drops' slope, the
    // wind's carry over their fall (m across per m down, world x and z: the near drops' own path), z the slant at most,
    // w how high above the ground under it a far streak may end (a share of its distance)
    float rainDrops[4] = {0.0f, 1.0f, 1.0f, 0.5f};
    float rainWind[4] = {0.0f, 0.0f, 1.2f, 0.15f};
    // which parts of it are drawn (RainSystem: the RT_RAIN_* switches, to price each): x the splash marks on wet ground,
    // y the far veil (1 drawn, 0 not)
    float rainParts[4] = {1.0f, 1.0f, 0.0f, 0.0f};
    // the far rain's sheets' radii (m, RainSystem's rings round the camera): which ring a sheet's pixel is, and where
    // the backend's rain-light pass works out the light on each ring (ADR-0668)
    float rainRings[4] = {4.0f, 7.0f, 12.0f, 22.0f};
    // A LIGHTNING FLASH lighting the clouds from inside (ADR-0635; LightningSystem, this frame): xyz where in the cloud
    // the channel's light is (m), w its light in engine units (cd / kLuxPerUnit, times the cloud's glow); 0: none
    float lightningFlash[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // SURFACES WET (ADR-0613/0614, #377 steps 3-4): the ground's wetness where the camera is (the weather's, set each
    // frame by WeatherSimSystem), 0 dry .. 1 soaked; the rain map is kept while it is above 0, and the shading reads
    // it with each material's porosity (`wetLook`, wetness.lua). At 0 the wet shading is skipped.
    float wetAtCamera = 0.0f;
    float wetForce = -1.0f;    // >= 0: held at that (the `wet` command: shots, tests); < 0 the weather's
    // ...and its puddles' fill (ADR-0634: filled later and slower than the film, the weather's), 0..1
    float puddleAtCamera = 0.0f;
    struct WetLook {
        float darken = 0.45f;         // a soaked, fully porous surface's albedo, x (water in the pores: darker)
        float soakedAt = 0.6f;        // the wetness the pores are full at (they fill first)
        float filmFrom = 0.35f;       // ...and a film of water on top grows from here to soaked
        float filmRoughness = 0.07f;  // the film's roughness (smooth water: the reflections show it)
        float wallFilm = 0.4f;        // a wall's share of the film a flat surface gets (the water runs off)
        float porousSmooth = 0.3f;    // a soaked porous surface's roughness lost before any film (x porosity)
        float porosity[24] = {};      // by RenderMaterial::Surface id: 0 a sheen only .. 1 soaks and darkens most
        float metal = 0.0f, glass = 0.0f, paint = 0.1f, foliage = 0.2f, grass = 0.25f;   // ...and with no surface id
        // how much of the film of water a surface keeps on top (1 all, 0 none: it soaks into soil, grass breaks it up),
        // by surface id, and for grass and foliage
        float film[24] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
        float filmGrass = 0.3f, filmFoliage = 0.6f;
        // PUDDLES (ADR-0615): from `puddleStart` wetness to soaked they grow to `puddleCover` of a paving's flat ground
        // (its dips, `puddleDipM` across) and the `puddleGutter` share of a carriageway beside each kerb; `puddleDarken`
        // the floor seen through; rain rings, `ripple` a second per m^2 per mm/h, `rippleM` across; which surfaces hold
        // them, by id (0: none)
        float puddleStart = 0.8f, puddleCover = 0.3f, puddleDipM = 5.0f, puddleGutter = 0.12f, puddleDarken = 0.55f;
        float ripple = 0.6f, rippleM = 0.18f;
        float puddleReflect = 0.03f, puddleEdge = 0.006f, puddleRim = 0.35f;   // reflectance, shore, the wet rim
        float porousFilmRoughness = 0.25f, porousRelief = 0.25f;   // a porous surface's film: rougher, its relief kept
        float clothes = 0.8f, clothesFilmRoughness = 0.35f;   // a person's clothes and hair wet (ADR-0616)
        float puddle[24] = {};
    } wetLook;
    // WHO IS UNDER COVER (ADR-0616): the rain map asked at points -- the heads of the people nearest the camera, nearest
    // first, at most kRainQueriesMax a frame -- answered a frame or two later, each with the point it was asked at (so a
    // reader can tell an answer for someone who has since moved). `open` 1 where the rain reaches, 0 under cover. While
    // the map is not kept (dry) nothing is asked and nothing comes back.
    struct RainQuery { float x = 0, y = 0, z = 0; uint32_t id = 0; };
    struct RainAnswer { float x = 0, y = 0, z = 0; uint32_t id = 0; float open = 1; };
    static constexpr int kRainQueriesMax = 256;
    virtual void queryRainCover(const std::vector<RainQuery>& /*nearestFirst*/) {}
    virtual std::vector<RainAnswer> rainCoverAnswers() { return {}; }   // (the answers back since the last call)

    // Resolution scale for the screen-space effect buffers (SSAO + SSR), a
    // fraction of the framebuffer. These effects are low/medium frequency, so
    // rendering them smaller and upscaling is a large perf win at little visual
    // cost. 1.0 = full res; 0.5 (default) = quarter the pixels. Backends that
    // support it clamp to a sane range and recreate the buffers when it changes.
    float postEffectScale = 0.5f;

    // HDR environment map (baked cubemap + IBL). When off, the renderer ignores a
    // bound HDR and falls back to the procedural sky + analytic IBL. Levels with no
    // "hdr" key clear it on load; this is the live override.
    bool environmentMapEnabled = true;

    // THE DEPTH PREPASS (ADR-0651). The near opaque scene is drawn once before the
    // lit pass, writing only depth and its surface normals; the lit pass then
    // draws those things depth-Equal with no write, so each pixel is shaded once
    // (alpha-cut foliage's overdraw included), and the ambient occlusion is
    // computed from it before the lighting, which applies it to indirect light
    // only. Vulkan and Metal: the near opaque scene (within the AO's reach) and the
    // terrain; off = no prepass and no ambient occlusion. WebGPU has none.
    // RT_NO_PREPASS=1 turns it off for an A/B.
    bool depthPrepassEnabled = true;

    // TEMPORAL ANTI-ALIASING (ADR-0661). The camera is shifted by a fraction of
    // a pixel each frame and each frame is blended into the ones before it (the
    // history), clamped to what the new frame shows round each pixel, so edges
    // are smooth and thin things stop shimmering. Vulkan by its own resolve, Metal
    // by Apple's MetalFX where the GPU has it (WebGPU: ignored). Off for the
    // debug views and the wireframe. RT_TAA=0 turns it
    // off for good (the A/B); `overlay taa on|off` and the Debug window's
    // checkbox switch it live.
    bool temporalAAEnabled = true;
    // THE MOTION OF MOVING THINGS (ADR-0662): the render system hands each moving draw's pose last frame to the
    // backend (drawMeshMoving), so the temporal resolve follows a car or a walker, not only the camera. Off (the A/B,
    // `overlay motion off`; RT_NO_MOTION=1 at start): every draw counts as still, as in ADR-0661. By source, bits (the
    // A/B one kind at a time, `overlay motion <0-7>`): 1 entities, 2 instance groups, 4 the GPU crowd.
    int motionSources = 7;
    // THE RESOLVE'S GUARDS (ADR-0663), bits: 1 the reactive mask (glass, rain, particles, water take more of the new
    // frame), 2 the open sky (the clouds keep their own history), 4 disocclusion (what a mover uncovered forgets it).
    // `overlay taaguards <0-7>` (on: 7) for the A/B.
    int taaGuards = 7;
    // THE UPSCALER'S PRESET (ADR-0664, 0665): how big the scene is drawn before it is rebuilt at the window's size --
    // 0 native (100 %, the engine's own TAA); FSR 2 (AMD's upscaler): 1 quality (67 %), 2 balanced (58 %),
    // 3 performance (50 %); DLSS (NVIDIA's, RTX GPUs, a build with the fetched SDK): 4 dlss-quality, 5 dlss-balanced,
    // 6 dlss-performance at the same shares, 7 dlaa (DLSS's anti-aliasing at 100 %). `upscale <name>` live;
    // RT_UPSCALE=<name> at start. Where DLSS cannot run its presets fall back to FSR 2 at the same size (DLAA to
    // native). On Metal every preset is Apple's MetalFX, at the same shares; a backend or a GPU without an upscaler
    // stays native. This field keeps what was asked for.
    int upscaleMode = 0;
    static int upscaleModeFromName(const std::string& name) {   // (a name or 0-7; -1: neither)
        static const char* const names[8] = {"native", "quality", "balanced", "performance",
                                             "dlss-quality", "dlss-balanced", "dlss-performance", "dlaa"};
        for (int i = 0; i < 8; ++i)
            if (name == names[i] || name == std::to_string(i)) return i;
        return -1;
    }
    static const char* upscaleModeName(int mode) {
        static const char* const names[8] = {"native", "quality", "balanced", "performance",
                                             "dlss-quality", "dlss-balanced", "dlss-performance", "dlaa"};
        return names[mode < 0 || mode > 7 ? 0 : mode];
    }
    // the preset the renderer is actually running (after any fallback); -1 where a backend does not say
    virtual int upscaleModeRunning() const { return -1; }
    // Forget the history: the next frame starts it afresh from itself. Called on
    // a teleport, a switch of camera and a level load; the backend also calls it
    // on a resize, a skip of the clock, and when the camera jumps or changes lens.
    virtual void resetTemporalHistory() {}

    // Vegetation draw-distance override (live tuning, to balance against fog).
    // 0 = use each scatter group's level-set drawDistance; >0 overrides all
    // groups this session. Applied by RenderSystem's per-instance cull.
    float vegetationDrawDistance = 0.0f;

    // Debug LAYER visibility mask (device: "turn layers on/off ... to debug
    // individual layers ... see the terrain underneath"). A Renderable /
    // InstanceGroup tagged with a RenderLayer bit is SKIPPED by RenderSystem
    // when that bit is set here. Layer 0 (untagged — terrain, sky, props) is
    // always drawn. Runtime-only; never serialized.
    uint32_t hiddenLayers = 0;

    // WHAT THE NEXT DRAWS ARE, for the counts only: the DrawClass number (engine/components.h) of the drawable
    // RenderSystem is about to submit. The Vulkan shadow statistics (RT_SHADOW_STATS=1) group each cascade's draws,
    // instances and triangles by it. Never changes what is drawn.
    uint8_t drawClassHint = 0;

    // Debug visualization: 0=normal, 1=AO only, 2=SSR only, 3=depth, 4=normals,
    // 5=shadow, 6=albedo, 7=facing (green=front / red=back), 8=shadow cascades
    int debugView = 0;
    // THE LIGHT PROBES' LIGHT ON SURFACES, live (ADR-0627; `overlay gi on|off`): off, surfaces take the sky's light as
    // without them, while the probes go on gathering -- the A/B in one viewer, the same moon and clouds either way
    bool giSurfaces = true;
    // THE LIGHT PROBES SHOWN (`overlay probes on|off`, the Debug window; room-probes plan step 0): a disc a probe, lit by
    // its stored light, ringed by its box (cyan fine, yellow coarse), magenta when dead; probesPick (`overlay probes at
    // x y z`) rings the probes that point reads in white, and probesPickOnly hides the rest
    bool showProbes = false;
    bool probesShaded = true;
    bool probesPickOnly = false;
    bool probesPickSet = false;
    float probesPick[3] = {0.0f, 0.0f, 0.0f};
    // WHAT A RAY'S HIT TAKES OF THE SCENE PASS'S LOOK, live (ADR-0640; `overlay hitlook on|off`): its procedural surface's
    // colour, the wet's darkening and the lamps round the camera, in the light probes' bounce and the reflections; off,
    // as before ADR-0640 -- the before/after in one viewer (RT_GI_HIT_SURFACES/WET/WORLD_LIGHTS=0 turn one off for good)
    bool rayHitLook = true;
    // THE EYE'S METER (ADR-0368/0643), set by DayNightSystem a frame: the share of the frame's pixels, darkest first,
    // whose mean luminance is metered (the rest left out), and how much more a pixel at the frame's middle counts
    float meterLow = 0.35f, meterHigh = 0.95f, meterCentre = 0.0f;
    // the input lock is on (Application, RT_INPUT_LOCK / `input lock`): the HUD's corner says so
    bool inputLockedBadge = false;

    // Wireframe: 0=off, 1=wireframe only, 2=wireframe overlaid on the shaded image
    int wireframe = 0;
    // Colour of the wireframe lines (both modes). Lines bypass lighting and draw
    // this flat colour, so they read clearly against the shaded surface.
    Vec3 wireframeColor{0.1f, 1.0f, 0.5f};

    // Lens effects of the active view's LensParams (docs/virtual-camera-plan.md):
    // a final image-space warp pass (distortion + chromatic aberration +
    // vignette) and a depth-based depth-of-field pass. DOF defaults off until
    // verified on-device.
    bool lensEffectsEnabled = true;
    bool dofEnabled = false;

    // Bloom
    bool bloomEnabled = true;
    struct BloomParams {
        float threshold = 1.0f;   // scene-referred radiance a pixel must exceed to bloom
        float knee      = 0.5f;   // soft shoulder around the threshold (no popping)
        // how much of the blurred bright pass is added to the picture. Real lenses
        // scatter a few percent; film/game references sit at 0.02-0.10.
        float intensity = 0.05f;
        // the lens flare the sun in the picture makes (ADR-0799, shaders/vulkan/lens_flare.glsl), read from the same
        // bright pass: 0 none, 1 a clean modern lens
        float flare = 1.0f;
    } bloomParams;

    // Tone mapping + color grade (the composite "Look" + view transform). The
    // grade (contrast/saturation) runs in scene-linear before the tone map, so it
    // is display-agnostic (HDR-ready). Tone map: 0 = ACES, 1 = AgX.
    int tonemapOperator = 0;
    struct GradeParams {
        float contrast   = 1.0f;   // log-space contrast around middle grey
        float saturation = 1.0f;   // saturation around luma
    } gradeParams;

    // Compact stats HUD visible during gameplay
    bool showHud = false;

    // Hide ALL ImGui panels (editor toolbar, debug overlay, city panel) —
    // screenshots want the scene, not the chrome. Seeded from RT_HIDE_UI at
    // init; the control channel's `overlay ui off` flips it at runtime. The
    // ImGui frame still runs (NewFrame/Render pair per frame); only the
    // composite is skipped, so no panel has to opt in.
    bool uiHidden = false;

    // Frame rate cap (0 = uncapped, otherwise target FPS like 30 or 60)
    int targetFps = 0;

    // Log-average luminance of the bound HDR environment (0 if none / procedural).
    // Set by EnvironmentLoader at load; drives the debug "Auto Exposure" button.
    float environmentAvgLuminance = 0.0f;

    // SSR tuning parameters
    struct SSRParams {
        float maxRayDist    = 20.0f;
        float thickness     = 0.3f;
        float thicknessFar  = 2.0f;
        float stride        = 2.0f;
        float blendStrength = 0.5f;
        float maxRoughness  = 0.6f;   // surfaces rougher than this don't reflect
    } ssrParams;

    // Ambient occlusion tuning (the `ssao.*` settings keys). Vulkan (GTAO, ADR-0651):
    // radius is how far (m) a surface looks for what hides its sky, intensity the
    // share of the computed occlusion applied (1 = all), directions the slices
    // round each pixel, steps the samples along each side of a slice, and Metal
    // the same; temporal is Metal's only and bias WebGPU's. aoFloor is the WebGPU interim (its composite
    // still multiplies the whole frame by the AO); Vulkan and Metal have no floor.
    struct SSAOParams {
        float radius    = 1.5f;
        float intensity = 0.8f;
        float bias      = 0.05f;
        float aoFloor   = 0.15f;   // (WebGPU) darkest the composite AO multiply can go
        int directions  = 4;       // angular samples -> less banding (live-tunable)
        int steps       = 5;       // radial samples -> smoother (live-tunable)
        float temporal  = 0.9f;    // history blend weight: higher = steadier but
                                   // more ghosting in motion; 0 disables temporal AO
        // Gone between these view depths (m, ADR-0128): contact shadow means nothing past a few hundred metres.
        static constexpr float FADE_NEAR = 120.0f, FADE_FAR = 350.0f;
    } ssaoParams;

    // Cascaded shadow maps (sun). The view frustum is split into `cascadeCount`
    // ranges out to `distance`; each gets its own shadow-map slice fit tightly to
    // it, so near geometry is crisp and far geometry stays covered (no slice).
    struct ShadowParams {
        float distance    = 150.0f;  // furthest range that receives sun shadows (m)
        int   cascadeCount = 3;      // 1..RT_MAX_CASCADES
        float splitLambda  = 0.6f;   // 0 = uniform splits, 1 = logarithmic
    } shadowParams;

    static std::unique_ptr<Renderer> create();
};


}  // namespace engine

#endif
