#include "level_loader.h"
#include "lights/light_kinds.h"   // lightGlowNits: the glows' real luminance (ADR-0369)
#include "../hash.h"   // lowbias32
#include "particles.h"
#ifdef RT_ENABLE_SCRIPTING
#include "scripting/furniture_library_lua.h"
#include "scripting/tree_recipes_lua.h"
#endif
#include "interaction.h"
#include "playground.h"
#include "furniture_draw.h"

#include "../profile.h"
#include "level_params.h"   // shared level-JSON -> params readers (both loaders)
#include "script_assets.h"
#include "lot_grow_setup.h"   // the lot pass's parameters from a level: one derivation for loader and bake
#include "city_grow.h"          // ONE grow, every host (Glenn: "for building the city should be one path right?")
#include "procgen/city/lot_cache.h"
#include "procgen/world/road_sign_build.h"   // shape:"road_signs" (ADR-0110)   // lots read back from a level bundle (ADR-0084 B)
#ifdef RT_ENABLE_SCRIPTING
#include "scripting/script_modules.h"
#endif
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <tinygltf/stb_image_write.h>   // the PNG writer the elevation maps use
                                        // (implementation lives in model_importer.cpp)
#include "procgen/earthwork.h"
#include "procgen/grass.h"
#include "procgen/stylized_tree.h"
#include "procgen/forest.h"
#include "procgen/tree_lods.h"      // a recipe tree's hero / mid / light levels         // "forest": real trees + impostors at island scale (ADR-0129)
#include "procgen/tree_cache.h"     // ...grown once, kept on disk
#include "procgen/branch_cards.h"   // the recipe trees' branch cards (one atlas a forest species)
#include "procgen/terrain_maps.h"
#include "procgen/rock_layers.h"     // the macro map's rock bands (ADR-0209)
#include "procgen/ground_clutter.h"  // grass layers of stones and twigs (ADR-0212)
#include "procgen/terrain_weather.h"
#include "procgen/trails.h"
#include "systems/nature_collider_system.h"   // NatureColliders (#55)
#include "procgen/ground_cover.h"
#include "procgen/ground_layers.h"
#include "procgen/stylized_rock.h"
#include "procgen/material_recipes.h"
#include "procgen/hydrology.h"   // rivers and lakes (ADR-0099)   // stone textures (the rock material)   // "kind":"stylized_rock" (the rock library)   // terrain layer textures (TerrainLayers surface)   // the cover decides grass density and tree biomes   // "kind":"stylized" species (the flora plan)            // the grass field's clumps (GrassSystem)          // the earthwork displacement field
#include "mesh_builder.h"
#include "asset_manager.h"
#include "character_spawn.h"
#include "procgen/terrain.h"
#include "procgen/terrain_lod.h"
#include "procgen/height_pyramid.h"   // baked ground (ADR-0095)
#include "residency.h"               // streamed building cells (ADR-0095)
#include "../job_system.h"   // lodSurfaceHeight: the drawn ground
#include "drawn_road.h"               // DrawnRoad: the road as built, for planting
#include "procgen/city/city_lots.h"
#include "procgen/city/far_pictures.h"  // grow buildings on the road net's blocks (ADR-0066)
#include "procgen/city/trades.h"     // one place per shop unit, of its trade (storefronts stage 1)
#include "procgen/city/shop_signs.h"  // ...its name on its fascia (stage 2)
#include "procgen/city/shape_grammar.h"   // shopFrontsOf
#include "procgen/city/building_collider.h"
#include "procgen/city/building_uses.h"
#include "procgen/city/tree_room.h"  // prism + door notches (ADR-0080)
#include "procgen/city/core_plan.h"          // coreReachesRoof / coreRoofHoles (the roof exit)
#include "procgen/city/building_records.h"   // CityBuildings runtime records (ADR-0080)
#include "procgen/city/roads/road_entity.h"
#include "procgen/city/roads/road_builder.h"   // one interface, several road builders
#include "procgen/city/road_semantics.h"   // editor-authored roads (shape:"road")
#include "bundle/bake.h"
#include "bundle/cache_use.h"
#ifdef RT_ROADS_LANES
#include "procgen/city/roads/lanes/lanes.h"     // the lanes road builder (ADR-0083/0089)
#include "procgen/city/roads/lanes/deck_mesh.h"
#include "procgen/city/roads/lanes/block_audit.h"  // sceneBlocks: city blocks straight from the pavement
#include "procgen/city/roads/lanes/city_producer.h" // the city as a bundle producer (ADR-0084)
#include "procgen/city/roads/road_model.h"          // the road model's planned layer at load (ADR-0420)
#include "procgen/city/roads/control_signs.h"       // the signs that follow from its facts (ADR-0424)
#include "procgen/city/roads/lanes/lots_producer.h" // the lot pass as the second producer (milestone B)
#include "procgen/city/roads/lanes/road_model_cache.h"   // obtainLevelRoadModel: the level's one road model (ADR-0435)
#include "bundle/bake.h"
#endif
#include "procgen/city/block_grade.h" // grade blocks to their streets (ADR-0075 P2)
#include "procgen/city/road_network.h" // extractBlocks (block grading)
#include "procgen/city/city_svg.h"
#include "procgen/city/architect.h"   // districtName (city map hub labels)
#include "procgen/city/road_mesh.h"
#include "procgen/city/street_furniture.h"   // build-time signal/lamp placement
#include "procgen/city/street_kit.h"  // trafficSignalProto, streetLamp
#include "procgen/city/street_signs.h"  // street name signs
#include "text/font.h"                  // signFont
#include "procgen/city/water_mesh.h"  // buildWaterMesh (ocean/lake surface)
#include "asset_root.h"               // assetPath: the map's control colours (road_attachments.json)
#include "procgen/lsystem.h"
#include "procgen/tree.h"
#include "procgen/tree_recipe.h"
#include "procgen/leaf_card.h"
#include "procgen/surface_maps.h"
#include "procgen/rock.h"
#include "procgen/scatter.h"
#include "procgen/terrain_field.h"   // HeightField (level ground sampler)
#include "procgen/proc_model.h"      // ProcModel (script model cache)
#include "model_spawn.h"             // the dresser, the model's colliders, the surface texture helpers
#include "prefab_stamp.h"            // a level's shape:"prefab" entity
#include "prefab_batch.h"            // kerb props: prefab copies in their street cell's batches (#315)
#include "scripting/prefab_list.h"   // findPrefab
#include "scripting/model_recipes.h" // obtainModel: a recipe's model.get
#ifdef RT_ENABLE_SCRIPTING
#include "scripting/script_vm.h"
#include "scripting/procgen_bindings.h"
#include "scripting/vehicle_spec.h"
#include "scripting/sign_kit_lua.h"   // the sign kit: the control signs' faces and models (ADR-0424)
#endif
#include "scripting/street_props_spec.h"   // (plain data: the reader itself needs scripting)
#include "model_importer.h"
#include "../proc_rng.h"
#include <sstream>
#include "components.h"
#include "vehicle_lamps.h"   // beaconCellPhase: the flash every beacon tier shares
#include "property_json.h"
#include "../log.h"
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <memory>
#include <unordered_map>
#include <array>
#include <iterator>
#include <tuple>
#include <utility>
#include <vector>

using json = nlohmann::json;

namespace engine {

// Files the current load has read. File-static rather than threaded through
// every helper: loading is single-threaded and the alternative is an extra
// out-param on a dozen call sites.
static std::vector<std::string> g_loadedScriptFiles;
// THE TREE TEXTURES uploaded this load, by content (Glenn's tree lab held 2197 textures, 4.9 GB: every tree uploaded
// its own copy of its species' leaf atlas and bark maps, at every level -- identical pictures). Cleared as a level
// load starts, as the renderer's textures are.
static std::unordered_map<uint64_t, TextureHandle> g_treeTextures;
static uint64_t textureKey(const TextureData& td) {
    uint64_t h = 1469598103934665603ull ^ (static_cast<uint64_t>(td.width) << 32 | static_cast<uint64_t>(td.height) << 8 | td.channels);
    const std::size_t n = td.pixels.size();
    const std::size_t step = std::max<std::size_t>(1, n / 65536);   // (every byte of a small one; 64k spread over a big one)
    for (std::size_t i = 0; i < n; i += step) h = (h ^ td.pixels[i]) * 1099511628211ull;
    return h ^ n;
}

// The level being loaded, for producers that are keyed by it (the lanes road builder asks the
// bundle for THIS level's city). Set once at the top of loadLevel, read far below.
static std::string g_levelPath;
static json g_levelRoot;

// THE CITY SIM'S MARKERS AND ITS RESIDENT WITH THE AGENT BRAIN (components.h CityMarker, CityResident; ADR-0441).
// `"markers"` is a list, or the name of a file beside the level that holds {"markers": [...]}. A row that cannot be
// read is left out and named in the log.
static void readCityMarkers(const json& cs, const std::string& levelPath, CitySimConfig& cfg) {
    json list;
    std::string where = "citysim.markers";
    if (cs.contains("markers") && cs["markers"].is_string()) {
        const std::string file = cs["markers"].get<std::string>();
        const std::size_t slash = levelPath.find_last_of('/');
        const std::string path = slash == std::string::npos ? file : levelPath.substr(0, slash + 1) + file;
        where = path;
        std::ifstream in(path);
        json root;
        try {
            in >> root;
        } catch (const std::exception&) {
            root = json();
        }
        if (root.is_object() && root.contains("markers")) list = root["markers"];
        else LOG_WARN << "citysim: the markers file " << path << " is missing or holds no \"markers\" list -- no markers";
    } else if (cs.contains("markers")) {
        list = cs["markers"];
    }
    if (list.is_array())
        for (const json& row : list) {
            CityMarker m;
            m.name = row.is_object() ? row.value("name", std::string()) : std::string();
            if (m.name.empty()) {
                LOG_WARN << where << ": a marker with no name -- left out";
                continue;
            }
            m.kind = row.value("kind", std::string());
            const std::string kerb = row.value("kerb", std::string("along"));
            if (row.contains("street") && row["street"].is_string() && row.contains("station") && row["station"].is_number() &&
                (kerb == "along" || kerb == "against")) {
                m.stated = true;
                m.street = row["street"].get<std::string>();
                m.station = row["station"].get<double>();
                m.dir = kerb == "along" ? 1 : -1;
            } else if (row.contains("at") && row["at"].is_array() && row["at"].size() == 2 && row["at"][0].is_number() &&
                       row["at"][1].is_number()) {
                m.x = row["at"][0].get<double>();
                m.z = row["at"][1].get<double>();
            } else {
                LOG_WARN << where << ": marker " << m.name
                         << " needs \"street\", \"station\" and \"kerb\" (along|against), or \"at\": [x, z] -- left out";
                continue;
            }
            cfg.markers.push_back(m);
        }
    // ONE RESIDENT, as a row of `residents` or as the older single `resident`.
    const auto readResident = [](const json& r, const std::string& at) {
        CityResident out;
        out.name = r.value("name", std::string());
        out.home = r.value("home", std::string());
        out.intent = r.value("intent", std::string());
        if (r.contains("traits") && r["traits"].is_array())
            for (const json& t : r["traits"])
                if (t.is_string()) out.traits.push_back(t.get<std::string>());
        out.drives = r.value("drives", true);
        if (r.contains("day") && r["day"].is_array())
            for (const json& stop : r["day"]) {
                if (!stop.is_object() || !stop.contains("at") || !stop["at"].is_string()) {
                    LOG_WARN << at << ".day: a stop needs \"at\": a marker's name -- left out";
                    continue;
                }
                CityResident::Stop s;
                s.at = stop["at"].get<std::string>();
                s.minutes = stop.value("minutes", 0.0);
                out.day.push_back(s);
            }
        return out;
    };
    if (cs.contains("resident") && cs["resident"].is_object()) {
        // the older form: one person in a household of their own, with one car near home unless "car" is false
        const json& r = cs["resident"];
        CityResident one = readResident(r, "citysim.resident");
        if (one.name.empty()) one.name = "resident";
        CityHousehold own;
        own.name = one.name;
        own.members.push_back(one.name);
        if (r.value("car", true)) own.cars.push_back(CityHousehold::Car{one.home, std::string()});
        cfg.residents.push_back(one);
        cfg.households.push_back(own);
    }
    if (cs.contains("residents") && cs["residents"].is_array())
        for (const json& r : cs["residents"]) {
            const std::string at = "citysim.residents[" + std::to_string(cfg.residents.size()) + "]";
            if (!r.is_object() || !r.contains("name") || !r["name"].is_string() || r["name"].get<std::string>().empty()) {
                LOG_WARN << at << ": a resident needs a \"name\" -- left out";
                continue;
            }
            cfg.residents.push_back(readResident(r, at));
        }
    if (cs.contains("households") && cs["households"].is_array())
        for (const json& h : cs["households"]) {
            if (!h.is_object()) continue;
            CityHousehold out;
            out.name = h.value("name", std::string());
            if (h.contains("members") && h["members"].is_array())
                for (const json& m : h["members"])
                    if (m.is_string()) out.members.push_back(m.get<std::string>());
            if (h.contains("cars") && h["cars"].is_array())
                for (const json& c : h["cars"]) {
                    if (!c.is_object() || !c.contains("near") || !c["near"].is_string()) {
                        LOG_WARN << "citysim.households: a car needs \"near\": the marker it starts beside -- left out";
                        continue;
                    }
                    out.cars.push_back(CityHousehold::Car{c["near"].get<std::string>(), c.value("space", std::string())});
                }
            cfg.households.push_back(out);
        }
    // A CROWD MADE FROM THE ROADS (ADR-0446): the file under assets/scripts that says what to make
    // THE CITY'S OWN HOUSEHOLDS, RUN BY THE BRAIN (ADR-0490): how many of their people
    cfg.brainPeople = std::max(-1, cs.value("brainPeople", -1));   // (every household, unless the level says: ADR-0499)
    if (cs.contains("brainHouseholds") && cs["brainHouseholds"].is_array())
        for (const auto& k : cs["brainHouseholds"]) if (k.is_string()) cfg.brainHouseholds.push_back(k.get<std::string>());
    cfg.drivableSpacesOnly = cs.value("drivableSpacesOnly", false);
    cfg.followOnLoad = cs.value("followOnLoad", false);
}


// parseVec3/parseOrientation and propagateWaterSeaLevel come from
// level_params.h — one definition for both this loader and the offline
// importer (their local copies had already drifted: exact-3 vs >=3 arrays).

// Applies a material block onto `mat` through the property layer: described
// fields only, missing keys leave values untouched (so a partial block acts
// as an override, e.g. on a glTF's imported materials). Levels written before
// the JSON-visitor migration spelled the checkerboard as a "flags" array —
// keep reading that form.
static void applyMaterial(const json& j, RenderMaterial& mat) {
    JsonReadVisitor reader(j);
    describeProperties(mat, reader);
    if (j.contains("flags")) {
        for (auto& flag : j["flags"]) {
            if (flag.get<std::string>() == "checkerboard")
                mat.flags |= RenderMaterial::FLAG_CHECKERBOARD;
        }
    }
    // Procedural surface from the library ("brick", "concrete", "asphalt", ...).
    if (j.value("brick", false)) mat.setSurface(RenderMaterial::Surface::Brick);
    if (j.contains("surface"))
        mat.setSurface(surfaceFromName(j["surface"].get<std::string>()));
}

static RenderMaterial parseMaterial(const json& j) {
    RenderMaterial mat;
    applyMaterial(j, mat);
    return mat;
}

// Surfaces whose geometry bakes its OWN meaningful UVs in the generator —
// FanTop (centred disc), VentGrille (plate-fitted with a margin), RoofShingle
// (slope-fitted: u along the eave, v up the slope). A world-planar re-UV would
// break exactly what those parameterizations encode.
static bool surfaceBakesOwnUVs(RenderMaterial::Surface s) {
    return s == RenderMaterial::Surface::FanTop ||
           s == RenderMaterial::Surface::VentGrille ||
           s == RenderMaterial::Surface::RoofShingle;
}

// A named material library: the level's top-level "materials" table, so entities
// can reference a shared material by name ("material": "brickWall") instead of
// repeating an inline block (ADR-0039).
using MaterialTable = std::unordered_map<std::string, RenderMaterial>;

static MaterialTable buildMaterialTable(const json& root) {
    MaterialTable table;
    if (root.contains("materials") && root["materials"].is_object())
        for (auto it = root["materials"].begin(); it != root["materials"].end(); ++it)
            table[it.key()] = parseMaterial(it.value());
    return table;
}

// Resolve an entity's material value onto `base`: a string references the named
// table; an object is an inline material/override; absent leaves base unchanged.
static RenderMaterial resolveMaterial(const json& matJson, const MaterialTable& table,
                                      RenderMaterial base = RenderMaterial()) {
    if (matJson.is_string()) {
        auto it = table.find(matJson.get<std::string>());
        if (it != table.end()) return it->second;
        LOG_WARN << "Material reference '" << matJson.get<std::string>()
                 << "' not found in the materials table; using default";
        return base;
    }
    if (matJson.is_object()) applyMaterial(matJson, base);
    return base;
}

// Primitive meshes are deduped + refcounted by the AssetManager: identical
// shape+size share one GPU upload across the whole level (and across loads,
// since the manager persists), and the caller clears it before each load so the
// previous level's meshes are freed.
static MeshHandle getOrCreateMesh(const std::string& shape, const json& sizeJ,
                                  AssetManager& assets) {
    MeshHandle handle = assets.acquirePrimitive(shape, parseVec3(sizeJ, Vec3(1, 1, 1)));
    if (!handle.valid()) LOG_ERROR << "Unknown shape: " << shape;
    return handle;
}

static Collider buildCollider(const std::string& shape, const json& sizeJ,
                               const json& physics) {
    Vec3 sz = parseVec3(sizeJ, Vec3(1, 1, 1));
    Collider c;

    if (shape == "sphere") {
        c.shape = ColliderShape::Sphere;
        c.radius = sz.x;
    } else if (shape == "capsule") {
        c.shape = ColliderShape::Capsule;
        c.radius = sz.x;
        c.halfHeight = sz.y * 0.5;
    } else {
        c.shape = ColliderShape::Box;
        c.halfExtent = sz * 0.5;
    }

    if (physics.contains("friction"))    c.friction    = physics["friction"].get<double>();
    if (physics.contains("restitution")) c.restitution = physics["restitution"].get<double>();
    return c;
}

// HOW TALL A STREET TREE MAY STAND, by kind: the room under a deck or a track its pit must have
static double streetTreeHeight(engine::StreetSpecies sp) {
    switch (sp) {
        case engine::StreetSpecies::RoyalPalm: return 15.0;
        case engine::StreetSpecies::CoconutPalm: return 12.0;
        default: return 9.0;
    }
}

// THE SURFACE CDLOD DRAWS (ADR-0280): what the player stands on and the leaf collider is built from -- the ONE
// drawn-ground sampler the vegetation, the dressing and the street furniture plant on. Not entityGround: that one is
// dilated over a cell, up to 0.4 m above the mesh on a hillside. Empty without a CDLOD terrain.
// - BAKED (ADR-0095): the pyramid IS the drawn ground (the baked mesher draws from it), read in ~9 hash lookups
//   where the field is evaluated in ~50 us over a city (its pads and earthwork) -- the grass's tiles over a town
//   took 40-110 ms each (ADR-0225). Past its edge, and with RT_GROUND_FIELD=1 (A/B), the field below.
// - The field: the leaf mesh's triangle under (x, z) (lodSurfaceHeight).
// BY POINTER: the closure is copied into every streamed chunk's preparer, and a by-value config copied the whole
// flatten set each time -- 40,000 street strips x 14,000 chunks was 44 GB and the OOM killer (2026-09-29).
static std::function<Real(Real, Real)> cdlodDrawnGround(World& world) {
    std::function<Real(Real, Real)> g;
    world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) {
        auto cfgp = std::make_shared<const TerrainLodConfig>(c);
        auto nz = std::make_shared<Noise>(c.seed);
        g = [cfgp, nz](Real x, Real z) {
            return lodSurfaceHeight(cfgp->params, *nz, x, z, cfgp->worldHalf, cfgp->numLods, cfgp->gridRes);
        };
        if (c.baked && !std::getenv("RT_GROUND_FIELD")) {
            std::shared_ptr<const pyramid::Pyramid> pyr = c.baked;
            g = [pyr, cfgp, nz](Real x, Real z) {
                if (pyr->finestAt(x, z)) return pyr->height(x, z);
                return lodSurfaceHeight(cfgp->params, *nz, x, z, cfgp->worldHalf, cfgp->numLods, cfgp->gridRes);
            };
        }
    });
    return g;
}

static void createEntityCommon(Entity e, const json& ent, World& world) {
    Transform t;
    if (ent.contains("position"))
        t.position = parseVec3(ent["position"]);
    if (ent.contains("scale"))
        t.scale = parseVec3(ent["scale"], Vec3(1, 1, 1));
    t.orientation = parseOrientation(ent);
    world.add<Transform>(e, t);
    world.add<PrevTransform>(e, PrevTransform{t});
}

static void addPhysics(Entity e, const json& ent, const std::string& shape,
                       World& world) {
    if (!ent.contains("physics")) return;
    auto& phys = ent["physics"];

    auto sizeJ = ent.contains("size") ? ent["size"] : json::array({1, 1, 1});
    Collider c = buildCollider(shape, sizeJ, phys);
    world.add<Collider>(e, c);

    RigidBody rb;
    std::string motion = phys.value("motion", "static");
    if (motion == "dynamic")        rb.motion = BodyMotion::Dynamic;
    else if (motion == "kinematic")  rb.motion = BodyMotion::Kinematic;
    else                             rb.motion = BodyMotion::Static;
    rb.lockRotation = phys.value("lockRotation", false);
    world.add<RigidBody>(e, rb);
}

// Authoring provenance for the editor's LevelWriter (docs/edit-mode-plan.md).
static SourceSpec buildSourceSpec(const json& ent, const std::string& shape) {
    SourceSpec spec;
    spec.id = ent.value("id", 0u);
    spec.parentId = ent.value("parent", 0u);
    spec.name = ent.value("name", std::string());
    spec.shape = shape;
    spec.size = parseVec3(ent.value("size", json()), Vec3(1, 1, 1));
    if (ent.contains("material") && ent["material"].is_string())
        spec.materialName = ent["material"].get<std::string>();   // shared asset ref
    if (ent.contains("physics")) {
        const auto& phys = ent["physics"];
        spec.hasPhysics = true;
        spec.motion = phys.value("motion", "static");
        spec.friction = phys.value("friction", 0.5);
        spec.restitution = phys.value("restitution", 0.0);
        spec.lockRotation = phys.value("lockRotation", false);
    }
    return spec;
}

// Spawn a procgen "document" entity: a transform + SourceSpec carrying the
// recipe, with no mesh of its own. LevelWriter only serialises SourceSpec
// entities, so this is what lets a generated scene survive the editor's
// save-then-reload (Play): the render/instance entities a generator emits are
// runtime companions, dropped on save and regenerated from this recipe on load.
// The city and script (ADR-0042) loaders anchor on one of these; the tree folds
// the same role into its bark entity (which is also a Renderable).
static Entity spawnDocumentEntity(const json& ent, const std::string& shape,
                                  const std::string& recipe, World& world) {
    Entity doc = world.create();
    createEntityCommon(doc, ent, world);
    SourceSpec spec = buildSourceSpec(ent, shape);
    spec.recipe = recipe;
    world.add<SourceSpec>(doc, spec);
    return doc;
}

// An editor-authored road (shape:"road", ADR-0049): a RoadEntity (control nodes +
// look) baked to a carriageway mesh and carried as a first-class DOCUMENT entity,
// so the inspector can widen it and the viewport can drag its nodes — the editor
// regenerates the mesh through onEdited. Drapes on the level terrain (`ground`).
// Split a WORLD-SPACE mesh into grid-cell chunks by triangle centroid, so the
// per-Renderable frustum/AABB cull (render_system) drops city blocks instead of
// treating a district-wide merged mesh as one always-visible draw (plan
// metropolis-scale P1.1/P1.3). Vertices are duplicated per chunk (cheap: a
// vertex is shared by few triangles); materialIndex carries over.
// Where a building's tiers change over: the full facade to `first`, the flat one to `second`, the far city past that.
// RT_BUILDING_TIERS=first,second (metres) moves them for one run, so each tier can be seen from the same spot.
static std::pair<double, double> buildingTiers(const json& cs) {
    std::pair<double, double> t{cs.value("detailDistance", 700.0), cs.value("facadeDistance", 0.0)};
    if (const char* e = std::getenv("RT_BUILDING_TIERS")) std::sscanf(e, "%lf,%lf", &t.first, &t.second);
    return t;
}
// THE BUILDINGS' SHADOW PAIR (ADR-0808): in the widest shadow map, 22 cm a texel, a building's outline (ADR-0800) casts for the
// whole building, as a tree's far form does for the tree (ADR-0584).
// RT_FAR_SHADOWS=0: the buildings themselves, the A/B.
static bool outlinesCast(const json& cs) {
    static const bool off = [] { const char* e = std::getenv("RT_FAR_SHADOWS"); return e && e[0] == '0'; }();
    return !off && cs.value("detailDistance", 700.0) > 0;
}
constexpr float kNeverIn = 1e6f;   // metres: a far half that fades in past everything is in the widest map alone
// The far half of a pair: cast in the widest map, drawn nowhere.
static RenderMaterial farShadowMaterial() {
    RenderMaterial m;
    m.flags = RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_SHADOW_FAR_HALF | RenderMaterial::FLAG_LOD_BAND;
    m.lodIn0 = kNeverIn;
    m.lodIn1 = 2.0f * kNeverIn;
    return m;
}
// A lot that is drawn far off as a building's outline: not a park or a green.
static bool hasOutline(const engine::LotBuilding& lot) { return lot.height >= 1.5 && lot.pad.size() < 3; }
static constexpr Real kOutlineMargin = 1.5;   // metres from a building's plan that its outline stands for: sills, canopies, steps
// The parts an outline stands for: walls, roofs, their glass and frames, what is inside -- on a building. The same parts off
// one (a fence, a lamp pole, a shed: outsidePlans) and the plant on the roofs have no outline, and go on casting their own.
static bool isBuildingShell(PartId part) {
    switch (part) {
        case PartId::Wall: case PartId::Glass: case PartId::GlassLit: case PartId::Trim: case PartId::Roof: case PartId::Door:
        case PartId::Brick: case PartId::Concrete: case PartId::Stucco: case PartId::Metal: case PartId::Siding: case PartId::Shingle:
        case PartId::Interior: case PartId::InteriorFloor: case PartId::InteriorFloorTile: case PartId::InteriorFloorMarble:
        case PartId::InteriorFloorCarpet: case PartId::Detail: return true;
        default: return false;
    }
}
// Aviation-beacon chunks are cut this fine so a roof's lamps flash on their own phase (skyscrapers v2 M4).
static constexpr double kBeaconChunk = 24.0;
static constexpr double kPaneEmission = 0.22;   // a lit pane's at full, before the physical sky's nits (the note where it is set)
static constexpr int kRoomAtlasSide = 1024;   // pixels: 4 x 4 rooms
// The ROOM ATLAS for interior-mapped panes (skyscrapers v2, the faked tier): four
// rooms in a 2x2 grid of 256 px tiles, each tile a 2x2 of 128 px faces — back
// wall (0,0), ceiling (128,0), floor (0,128), side wall (128,128) — in the
// order mesh.frag's FLAG_INTERIOR_MAP samples them. Two offices, two flats:
// a bright ceiling fixture, dimmer walls, a dark floor, a desk or shelf band
// on the back wall, everything falling off with depth so the room reads deep.
// Values are LIGHT, not albedo: they multiply the pane's night emission.
static const std::vector<unsigned char>& roomAtlasPixels() {
    static std::vector<unsigned char> img;
    if (!img.empty()) return img;
    // 16 rooms in a 4x4 grid of 256 px tiles (offices in rows 0-1, flats in
    // rows 2-3), each tile a 2x2 of 128 px faces: back wall (0,0), ceiling
    // (128,0), floor (0,128), side wall (128,128) — the order mesh.frag's
    // FLAG_INTERIOR_MAP samples them. Furniture is blobs: desks with a monitor
    // glow, shelves, a sofa, a rug, ceiling strips or a pendant, a door on the
    // side wall — everything falling off with depth. Values are LIGHT (they
    // multiply the pane's night emission), not albedo.
    const int n = kRoomAtlasSide, tile = 256, face = 128;
    img.assign(static_cast<std::size_t>(n) * n * 4, 255);
    auto put = [&](int x, int y, const Vec3& c) {
        const std::size_t o = (static_cast<std::size_t>(y) * n + x) * 4;
        img[o] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.x)) * 255);
        img[o + 1] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.y)) * 255);
        img[o + 2] = static_cast<unsigned char>(std::min(1.0, std::max(0.0, c.z)) * 255);
    };
    ProcRng h(9176u);
    auto rnd = [&]() { return h.next(); };
    for (int r = 0; r < 16; ++r) {
        const bool office = r < 8;
        const int tx = (r % 4) * tile, ty = (r / 4) * tile;
        // The palette, varied per room.
        const Real wl = office ? 0.60 + 0.12 * rnd() : 0.56 + 0.14 * rnd();
        const Vec3 wall = office ? Vec3(wl, wl, wl * 0.98) : Vec3(wl, wl * 0.93, wl * 0.82);
        const Vec3 fix = office ? Vec3(1.0, 1.0, 1.0) : Vec3(1.0, 0.95, 0.86);
        const Vec3 floorC = office ? Vec3(0.22, 0.24, 0.30) * (0.8 + 0.4 * rnd()) : Vec3(0.40, 0.30, 0.21) * (0.7 + 0.5 * rnd());
        const Vec3 dark(0.12, 0.11, 0.10);
        // Furniture placement (in face UV).
        const int desks = office ? 2 + static_cast<int>(rnd() * 2.0) : 0;
        const Real deskX[3] = {0.08 + rnd() * 0.1, 0.42 + rnd() * 0.1, 0.72 + rnd() * 0.1};
        const bool shelves = !office && rnd() < 0.6;
        const bool sofa = !office && rnd() < 0.7;
        const Real sofaX = 0.15 + rnd() * 0.4;
        const bool tv = !office && rnd() < 0.5;
        const bool pendant = !office;
        const Real doorU = 0.55 + rnd() * 0.3;
        for (int y = 0; y < face; ++y)
            for (int x = 0; x < face; ++x) {
                const Real u = (x + 0.5) / face, v = (y + 0.5) / face;
                // BACK WALL (u across, v down).
                {
                    Vec3 c = wall * 0.60;
                    if (office) {
                        // A dado band, desks against it with a monitor each.
                        if (v > 0.62) c = wall * 0.48;
                        for (int k = 0; k < desks; ++k) {
                            const Real dx = deskX[k];
                            if (u > dx && u < dx + 0.2 && v > 0.58 && v < 0.66) c = dark * 1.6;      // desk top
                            if (u > dx + 0.05 && u < dx + 0.13 && v > 0.44 && v < 0.56) c = Vec3(0.55, 0.65, 0.85);   // monitor
                        }
                        if (u > 0.30 && u < 0.70 && v > 0.14 && v < 0.36) c = wall * 0.90;   // whiteboard
                    } else {
                        if (shelves && u > 0.62 && u < 0.92 && v > 0.12 && v < 0.62) {
                            const Real row = std::fmod(v * 12.0, 1.0);
                            c = row < 0.18 ? dark * 1.8 : wall * 0.35 * (0.7 + 0.6 * std::fmod(u * 31.0, 1.0));
                        }
                        if (sofa && u > sofaX && u < sofaX + 0.32 && v > 0.60 && v < 0.78) c = Vec3(0.30, 0.22, 0.20);
                        if (tv && u > 0.18 && u < 0.46 && v > 0.30 && v < 0.48) c = Vec3(0.35, 0.45, 0.75);
                        if (!tv && u > 0.20 && u < 0.44 && v > 0.16 && v < 0.40) c = wall * 0.40;   // a picture
                    }
                    put(tx + x, ty + y, c);
                }
                // CEILING (u across, v = depth in): strips or a pendant, darker deeper.
                {
                    const Real fall = 1.0 - 0.45 * v;
                    Vec3 c = wall * 0.85 * fall;
                    if (office) {
                        if (v > 0.22 && v < 0.34 && u > 0.10 && u < 0.90) c = fix;
                        if (v > 0.62 && v < 0.74 && u > 0.10 && u < 0.90) c = fix * 0.9;
                    } else if (pendant) {
                        const Real du = u - 0.5, dv = v - 0.45;
                        if (du * du + dv * dv < 0.02) c = fix;
                        else if (du * du + dv * dv < 0.06) c = wall * 1.05 * fall;
                    }
                    put(tx + face + x, ty + y, c);
                }
                // FLOOR (u across, v = depth in): a rug or desk shadows, darker deeper.
                {
                    const Real fall = 1.0 - 0.5 * v;
                    Vec3 c = floorC * fall;
                    if (office) {
                        for (int k = 0; k < desks; ++k)
                            if (u > deskX[k] && u < deskX[k] + 0.2 && v > 0.70) c = floorC * 0.45 * fall;
                    } else if (u > 0.25 && u < 0.75 && v > 0.30 && v < 0.75) {
                        c = Vec3(0.34, 0.26, 0.30) * fall;   // a rug
                    }
                    put(tx + x, ty + face + y, c);
                }
                // SIDE WALL (u = depth in, v down): a door deep in, darker deeper.
                {
                    const Real fall = 1.0 - 0.5 * u;
                    Vec3 c = wall * 0.72 * fall;
                    if (u > doorU && u < doorU + 0.22 && v > 0.22) c = Vec3(0.28, 0.22, 0.18) * fall;
                    put(tx + face + x, ty + face + y, c);
                }
            }
    }
    return img;
}
static TextureHandle bakeRoomAtlas(Renderer& renderer) {
    return renderer.uploadTexture(kRoomAtlasSide, kRoomAtlasSide, 4, roomAtlasPixels().data());
}
// EACH ROOM'S LIGHT THROUGH ITS PANE, for the far city's pictures: the shader's own room box (3 m wide, 4 m deep, a storey
// high) looked into over the pane and over the directions a far pane is seen from, averaged.
static engine::RoomLights roomLights() {
    const std::vector<unsigned char>& img = roomAtlasPixels();
    const int tile = kRoomAtlasSide / 4, face = tile / 2;
    constexpr double kWide = 3.0, kHigh = 3.5, kDeep = 4.0;
    constexpr int kAcross = 6, kTurns = 7, kTilts = 3;
    constexpr double kMostTurn = 60.0, kMostTilt = 15.0;   // degrees off square
    engine::RoomLights out;
    for (int r = 0; r < 16; ++r) {
        Vec3 sum(0, 0, 0);
        int n = 0;
        for (int a = 0; a < kTurns; ++a)
            for (int e = 0; e < kTilts; ++e)
                for (int py = 0; py < kAcross; ++py)
                    for (int px = 0; px < kAcross; ++px) {
                        const double turn = kMostTurn * (2.0 * a / (kTurns - 1) - 1) * M_PI / 180, tilt = kMostTilt * (2.0 * e / (kTilts - 1) - 1) * M_PI / 180;
                        const double ox = (px + 0.5) / kAcross, oy = (py + 0.5) / kAcross;   // (u across, v up, as fractions; depth in metres)
                        const double dx = std::tan(turn) / kWide, dy = std::tan(tilt) / std::cos(turn) / kHigh;
                        const double tx = dx > 0 ? (1 - ox) / dx : dx < 0 ? -ox / dx : 1e9, ty = dy > 0 ? (1 - oy) / dy : dy < 0 ? -oy / dy : 1e9;
                        const double t = std::min({tx, ty, kDeep});
                        const double x = ox + dx * t, y = oy + dy * t, z = t / kDeep;
                        double u, v;
                        int fx = 0, fy = 0;
                        if (t == kDeep) { u = x; v = 1 - y; }
                        else if (t == ty) { u = x; v = z; (dy > 0 ? fx : fy) = face; }
                        else { u = z; v = 1 - y; fx = fy = face; }
                        const auto at = [&](double f) { return std::clamp(static_cast<int>(f * face), 0, face - 1); };
                        const std::size_t o = (static_cast<std::size_t>(r / 4 * tile + fy + at(v)) * kRoomAtlasSide + (r % 4 * tile + fx + at(u))) * 4;
                        sum += Vec3(img[o], img[o + 1], img[o + 2]);
                        ++n;
                    }
        out[static_cast<std::size_t>(r)] = sum * (1.0 / (255.0 * n));
    }
    return out;
}
// The distant tier's lit-window map (skyscrapers v2 M4): `cells` x `cells` window
// cells, each an 8 px cell with a 5 x 5 px pane; a third of the panes lit, in the
// lit-glass tint palette (cool office whites, some fluorescent blue-white, warm
// incandescent, cream); the FIRST cell is always dark (the roof cap samples it).
// Alpha is 1 everywhere: only the emission channel reads it.
static TextureHandle bakeLitWindowMap(Renderer& renderer, int cells, uint32_t seed) {
    const int px = 8, n = cells * px;
    std::vector<unsigned char> img(static_cast<std::size_t>(n) * n * 4, 0);
    for (std::size_t i = 3; i < img.size(); i += 4) img[i] = 255;
    ProcRng h(seed);
    auto rnd = [&]() { return h.next(); };
    static const Vec3 tints[6] = {{1.0, 0.97, 0.92}, {0.92, 0.96, 1.0}, {0.80, 0.90, 1.0},
                                  {1.0, 0.85, 0.62}, {1.0, 0.92, 0.75}, {0.96, 0.98, 0.94}};
    for (int cy = 0; cy < cells; ++cy)
        for (int cx = 0; cx < cells; ++cx) {
            const double u = rnd();
            const bool lit = !(cx == 0 && cy == 0) && u < 0.34;
            if (!lit) continue;
            const Vec3 t = tints[static_cast<int>(rnd() * 5.999)];
            for (int y = 1; y < 6; ++y)
                for (int x = 2; x < 7; ++x) {
                    const std::size_t o = (static_cast<std::size_t>(cy * px + y) * n + (cx * px + x)) * 4;
                    img[o] = static_cast<unsigned char>(t.x * 255);
                    img[o + 1] = static_cast<unsigned char>(t.y * 255);
                    img[o + 2] = static_cast<unsigned char>(t.z * 255);
                }
        }
    return renderer.uploadTexture(n, n, 4, img.data());
}

static std::vector<RenderMesh> chunkMeshByCell(const RenderMesh& m, double cell) {
    std::vector<RenderMesh> out; for (MeshBuilder::CellChunk& c : MeshBuilder::chunkByCell(m, cell)) out.push_back(std::move(c.mesh)); return out;
}

#ifdef RT_ROADS_LANES
// WHAT A LANE-BUILT CITY PUBLISHES TO THE REST OF THE LOAD (ADR-0084/0089). A builder that
// paves a city hands back more than meshes: the ground it conformed (which is the ground the
// lots grade on and the building pads sample, when the level has no terrain of its own), the
// blocks its pavement left, and the freeway right-of-way the lot pass keeps out of. They are
// read far apart — the terrain pre-pass, the lot grow, the entity pass — so they live here.
// ONE struct so a level load resets every member at once: a second level used to inherit the
// first city's blocks, right-of-way and ground.
struct LanesPublished {
    HeightField ground;                    // the lab's conformed terrain (a lab level's ground)
    // THE PAVEMENT'S FOOTPRINT, published before the entities load. `terrain.flatten` is what
    // everything that asks "did the city grade here" reads — and it means two things at once,
    // "grade this" AND "do not scatter here". A builder that REPLACES the ground satisfies the
    // first and silently drops the second, so the vegetation scatter planted trees down the
    // middle of the roads (Glenn, 2026-09-20: "There are trees in the roadways"). The deck IS
    // the footprint, so consumers that run before the RoadDeck components exist read it here.
    RoadDeckField deck;
    // The city's ROADS as the lot pass reads them (the road model's streets and the drawn deck: lots_producer.h
    // lotRoadInputs, over the level's one road model). Filled only when the lots are grown in place; a load that reads its lots from the bundle
    // never asks.
    engine::LotRoadInputs lotRoads;
    // The sidewalk the builder actually PAVED. The lot pass reads LotParams::sidewalkWidth
    // to reach its paved plates out to the band and to walk every door to the pavement; it
    // was only ever filled from a lattice net's look, so on a lane-built city it stayed 0
    // and both passes silently did nothing.
    double pavedSidewalk = 0.0;
    std::function<bool(Real, Real, Real*)> sidewalkTop;   // the drawn sidewalk's top (lanesSidewalkTop)
    double sidewalk = 4.0;                 // the citysim sidewalk, read before entities load
    std::vector<engine::Poly2> blocks;     // the lab's city blocks: the pavement's holes, inset by the sidewalk
    std::vector<std::vector<engine::Vec2>> water;   // rivers and lakes the blocks stand back from (ADR-0104)
    int ordinal = 0;                       // lanelab entities seen in this load: the bundle section namespace
    engine::bundle::LevelInputs inputs;    // the level, for the producers' keys
    std::shared_ptr<engine::bundle::Bundle> bundle;   // the level's city bundle, obtained on the first lanelab entity
    std::string bundleStatus;
    // THE LEVEL'S ROAD MODEL (ADR-0435), obtained once a load by lanesLevelRoads below: what the loader publishes as
    // LevelRoadModel and what the lot pass grown in place reads.
    engine::roads::lanes::LevelBuiltRoads roads;
    bool roadsObtained = false;
};
static LanesPublished g_lanes;

// The level's road model, made on first asking in a load by the one function that makes it (road_model_cache.h): read
// from its cache or built. Says once what it found.
static const engine::roads::lanes::LevelBuiltRoads& lanesLevelRoads() {
    if (g_lanes.roadsObtained) return g_lanes.roads;
    g_lanes.roadsObtained = true;
    g_lanes.roads = engine::roads::lanes::obtainLevelRoadModel(g_lanes.inputs, engine::roads::lanes::levelRoadModelCacheDir());
    for (const std::string& n : g_lanes.roads.notes) LOG_WARN << "[roads] road model: " << n;
    std::string checked;
    for (const engine::roads::lanes::VehicleSize& v : g_lanes.roads.vehicles.vehicles) {
        char b[128];
        std::snprintf(b, sizeof b, "%s%s %.2f m / %.2f m / %.2f m", checked.empty() ? "" : ", ", v.tag.c_str(), v.turningRadius, v.width, v.length);
        checked += b;
    }
    if (!checked.empty())
        LOG_INFO << "[roads] road model: turns checked for (tag, tightest turning radius / width / length) " << checked;
    const std::string line = engine::roads::lanes::describeLevelRoadModel(g_lanes.roads);
    if (g_lanes.roads.model) LOG_INFO << "[roads] road model, lane level: " << line;
    else LOG_WARN << "[roads] road model: " << line;
    return g_lanes.roads;
}

#endif

// Which analytic surface dresses a builder's named mesh. The names come from the builder
// (the lanes one splits a cell's mesh per material); this is the one place the two
// vocabularies meet. An unnamed or plain "road" mesh gets no surface: the lattice's
// carriageway is vertex-coloured and asks for RoadMarkings itself.
static RenderMaterial::Surface surfaceForRoadMaterial(const std::string& name) {
    using S = RenderMaterial::Surface;
    if (name == "asphalt") return S::Carriageway;                        // worn as its street is
    if (name == "freeway") return S::Freeway;                            // worn lane by lane
    if (name == "shoulder") return S::RoadShoulder;                      // the hard shoulder
    if (name == "concrete") return S::Concrete;                          // parapets, piers, girders, slab sides
    if (name.rfind("paint_", 0) == 0) return S::RoadPaint;               // white and yellow, worn
    if (name == "sidewalk") return S::KerbedWalk;                        // a kerbstone and concrete flags, laid along the street
    if (name == "terrain") return S::TerrainGround;                      // the lab's ground: micro-relief over the baked grass colour
    if (name == "guardrail") return S::CorrugatedMetal;                  // a W-beam is corrugated; the loader keeps it dull
    if (name == "ballast") return S::Asphalt;                            // crushed stone: asphalt's grain over its own colour (cobblestone read as blotches)
    if (name == "sleeper") return S::Concrete;                           // concrete sleepers
    if (name == "platform") return S::Pavement;                          // a platform is paving
    return S::None;                                                      // median grass slabs
}

// What a road mesh is underfoot (footsteps, engine/audio/footsteps.h), by the same names.
static ColliderSurface colliderSurfaceForRoadMaterial(const std::string& name) {
    if (name == "asphalt" || name == "freeway" || name == "shoulder") return ColliderSurface::Asphalt;
    if (name == "concrete" || name == "sidewalk") return ColliderSurface::Concrete;
    if (name == "terrain") return ColliderSurface::Terrain;
    if (name == "guardrail" || name == "station_steel") return ColliderSurface::Metal;
    if (name == "ballast") return ColliderSurface::Rock;
    if (name == "platform") return ColliderSurface::Concrete;
    if (name.find("median") != std::string::npos || name.find("grass") != std::string::npos) return ColliderSurface::Grass;
    return ColliderSurface::Unknown;
}

#ifdef RT_ROADS_LANES
// EVERYTHING A CITY BUILDER HANDS BACK BESIDES ITS MESHES. A builder that paves a whole
// city knows four things a mesher does not: the ground it made (GroundPlan::replace), the
// blocks its pavement left, the freeway right-of-way the lots must keep out of, and the
// graph everything routes on. The lattice returns none of them and nothing here fires.
// Both spellings of a lane-built city — shape:"lanelab" and shape:"road" with
// `"builder": "lanes"` — come through this one function (docs/road-module-plan.md).
static void publishCityProducts(const roads::RoadBuilder& b, const roads::RoadBuildInput& in,
                                const roads::RoadProducts& built, const RoadDeckField* drawnDeck, World& world) {
    (void)drawnDeck;   // (the street map was made over it, ADR-0425; it went with #306)
    // A builder that paves the whole city publishes it; a mesher carves the ground it was given and publishes nothing.
    // That is the test, not the entity's shape and not a build flag (ADR-0085's hazard).
    if (!b.pavesCity()) return;
    ++g_lanes.ordinal;                  // a city was loaded
    // The ground the builder MADE, for the lot pass and the building pads when the level
    // has no terrain of its own (a lab level: the builder's grid IS the ground).
    const roads::GroundPlan gp = b.ground(in);
    if (gp.replaces()) {
        auto grid = std::make_shared<engine::roads::lanes::HeightGrid>();
        grid->x0 = gp.replace->x0; grid->y0 = gp.replace->y0; grid->res = gp.replace->res;
        grid->nx = gp.replace->nx; grid->ny = gp.replace->ny; grid->z = gp.replace->z;
        g_lanes.ground = [grid](double x, double z) { return grid->sample(x, z); };
    }
    if (!built.holes.empty()) {
        // The holes stop at the back of the drawn sidewalk; the block begins just behind it and the
        // lot pass gets roadMargin 0. (Same derivation as the terrain pre-pass, below.)
        g_lanes.blocks = engine::roads::lanes::blocksFromHoles(built.holes, 1.5, engine::roads::lanes::kBlockMarginBehindSidewalk,
                                                               engine::roads::lanes::kMinBlockWidth, &g_lanes.water);
        LOG_INFO << "[roads] " << g_lanes.blocks.size() << " city blocks from " << built.holes.size()
                 << " pavement holes";
    }
    // THE CITY'S ROAD MODEL AND ITS STREET MAP, from the graph the bake was built from (cityEntities + loadCityGraph).
    // (The old driving's own second laying of the lanes went with it: ADR-0461.)
    {
        using namespace engine::roads::lanes;
        std::size_t cityNumber = 0;   // this city's place among the level's lane-built cities (and in its road model)
        for (const CityEntity& e : cityEntities(in.level)) {
            const std::size_t cityOfLevel = cityNumber++;
            if (e.entityIndex != in.entityIndex) continue;
            try {
                RoadLabGraph g = loadCityGraph(e);
                // THE ROAD MODEL (ADR-0420, ADR-0435): this city's part of the level's one road model, made once a load by the
                // one function that makes it (lanesLevelRoads: obtainLevelRoadModel) and published here as one city of the
                // level's one LevelRoadModel, in the order the level lists its cities. The first city's is the built model
                // (lanes, turns, the lane level the driving reads) when its road file states enough; else the planned layer.
                engine::LevelRoadModel* models = nullptr;
                world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) { if (!models) models = &m; });
                if (!models) models = &world.add<engine::LevelRoadModel>(world.create(), engine::LevelRoadModel{});
                const LevelBuiltRoads& levelRoads = lanesLevelRoads();
                std::shared_ptr<engine::RoadModel> model = cityOfLevel < levelRoads.cities.size() ? levelRoads.cities[cityOfLevel] : nullptr;                if (!model) throw std::runtime_error("the level's road model has no city " + std::to_string(cityOfLevel));
                if (cityOfLevel == 0) models->laneLevelReport = describeLevelRoadModel(levelRoads);
                std::size_t named = 0;
                for (std::size_t s = 0; s < model->streets.size(); ++s) named += engine::streetName(*model, engine::ModelStreetId(static_cast<uint32_t>(s))).empty() ? 0 : 1;
                LOG_INFO << "[roads] road model (" << (model->built ? "built" : "planned layer") << "): " << model->junctions.size() << " junctions, " << model->streets.size()
                         << " streets, " << named << " of them named";
                // What the road file does not state or states wrongly (ADR-0427: a file whose junctions' arms are not marked as
                // listed in their ring, and the like): said once here, since only the lane level refuses such a file.
                if (!model->problems.empty()) {
                    constexpr std::size_t kProblemsShown = 8;
                    LOG_WARN << "[roads] the road model of city " << models->cities.size() << " has " << model->problems.size()
                             << " problem" << (model->problems.size() == 1 ? "" : "s") << ":";
                    for (std::size_t i = 0; i < model->problems.size() && i < kProblemsShown; ++i)
                        LOG_WARN << "[roads]   " << model->problems[i];
                    if (model->problems.size() > kProblemsShown)
                        LOG_WARN << "[roads]   and " << (model->problems.size() - kProblemsShown) << " more";
                }
                models->cities.push_back(std::move(model));
                // (The street map made from the model and the drawn deck, ADR-0425, went with #306. Its signals: the stated controls, read by the furniture and the driving; a file stating none lights
                // nothing)
                if (!models->controlsStated())
                    LOG_WARN << "[roads] " << e.graphPath << " states no junction's control: no junction is lit. State them once: "
                             << "city_plan controls " << e.graphPath << " rules/lab.lua --layout --write --controls-only";
            } catch (const std::exception& ex) {
                LOG_WARN << "[roads] road model: " << ex.what();
            }
        }
    }
}
#endif

// A BUILT ROAD BECOMES ENTITIES. A builder returns a LIST of meshes: the lattice welds a
// city into one, a city builder splits it by render cell and material — the granularity the
// building chunks use, so the frustum cull drops blocks instead of treating a district as
// one always-visible draw. `host` takes the first mesh when the caller has an entity that
// must carry it (a road entity carries the SourceSpec, the recipe and the deck); otherwise
// every mesh gets its own entity at the same transform.
// Static collision comes from the SAME triangles (ADR-0059, Playable Scenes): ground roads
// could borrow the terrain's, but an elevated deck has nothing under it. Paint is drawn and
// never driven on — a 2 mm lip reads as a step under a wheel.
static void spawnRoadMeshes(const json& ent, std::vector<roads::RoadMesh>& meshes,
                            const Renderable& proto, World& world, Renderer& renderer, AssetManager& assets,
                            const std::string& tag, Entity host, bool hostTakesFirst) {
    std::size_t spawned = 0;
    for (std::size_t mi = 0; mi < meshes.size(); ++mi) {
        roads::RoadMesh& rm = meshes[mi];
        if (rm.mesh.vertices.empty()) continue;
        static const bool noTrackKit = std::getenv("RT_NO_TRACK_KIT") != nullptr;   // A/B: the sleepers' and rails' cost
        if (noTrackKit && (rm.name == "sleeper" || rm.name == "rail")) continue;
        const bool onHost = hostTakesFirst && spawned == 0;
        const Entity me = onHost ? host : world.create();
        if (!onHost) createEntityCommon(me, ent, world);
        ++spawned;
        Renderable mr = proto;
        // the road is large static world geometry (it was Unset: drawn to the far plane, outside the static draw index
        // and invisible to everything that picks by class -- the reflection rays among them, ADR-0376). No level limits
        // the structure class, so it is drawn as far as before
        if (mr.drawClass == DrawClass::Unset) mr.drawClass = DrawClass::Structure;
        mr.material.albedo = rm.albedo;
        mr.material.roughness = rm.roughness;
        mr.material.metallic = rm.metallic;
        // The lattice's carriageway is vertex-coloured and asks for the paint shader itself;
        // a city builder's meshes are named and the name picks the analytic surface.
        if (rm.markings) mr.material.setSurface(RenderMaterial::Surface::RoadMarkings);
        else mr.material.setSurface(surfaceForRoadMaterial(rm.name));
        if (!rm.kerbs.empty()) {   // the street's distance from its kerbs, by world position (kerb_coords.h)
            std::vector<uint8_t> texels(rm.kerbs.grey.size() * 4, 255);
            for (std::size_t i = 0; i < rm.kerbs.grey.size(); ++i) texels[4 * i] = rm.kerbs.grey[i];
            mr.material.aoMap = renderer.uploadTextureSharp(rm.kerbs.nx, rm.kerbs.nz, texels.data());
            mr.material.worldMapCell = static_cast<float>(roads::kKerbMapCell);
            mr.material.worldMapOrigin[0] = static_cast<float>(rm.kerbs.lo.x - 0.5 * roads::kKerbMapCell);
            mr.material.worldMapOrigin[1] = static_cast<float>(rm.kerbs.lo.y - 0.5 * roads::kKerbMapCell);
        }
        mr.mesh = assets.acquireMesh(rm.mesh, tag + ":" + rm.name + ":" + std::to_string(mi));
        // a station's lamps: dark by day, lit on the dusk ramp with the street lamps (their light: RailStop::lamps)
        const bool nightLamp = rm.name == "station_lamp";
        if (nightLamp) mr.material.emission = Vec3(0, 0, 0);
        world.add<Renderable>(me, mr);
        if (nightLamp) {
            engine::NightGlow ng{Vec3(0.95, 0.97, 1.0) * 5.0};
            ng.nits = engine::lightGlowNits("station_lamp_head");
            world.add<engine::NightGlow>(me, ng);
        }
        if (!rm.collidable) continue;
        MeshCollider mc;
        mc.append(rm.mesh);
        mc.friction = rm.friction;
        mc.surface = colliderSurfaceForRoadMaterial(rm.name);
        world.add<MeshCollider>(me, mc);
    }
    // A road that built nothing still IS one: the host keeps its (mesh-less) Renderable so the
    // editor can select it, exactly as before there was a list.
    if (spawned == 0 && hostTakesFirst) world.add<Renderable>(host, proto);
}

static void loadRoadEntity(const json& ent, World& world, Renderer& renderer, AssetManager& assets,
                           int index, const HeightField& drapeGround, int entityIndex = -1) {
    const json roadBlock = ent.contains("road") ? ent["road"] : json::object();
    // The entity's RoadEntity carries the look the builder's products are drawn with (its sidewalk and curb,
    // copied from the builder's bands below). Its graph stays empty: a lane-built city's streets are its road model's,
    // and every reader asks that model (the street map made from it, ADR-0425, went with #306). (Roads drawn as nodes in the level, and the old
    // grower's "generate" recipe, retired with ADR-0267.)
    RoadEntity net;
    if (roadBlock.contains("nodes") || roadBlock.contains("generate"))
        LOG_ERROR << "[roads] this level's road carries authored nodes or a \"generate\" recipe: both retired (ADR-0267); "
                     "plan the city with city_plan and name its lanes graph";

    Entity e = world.create();
    createEntityCommon(e, ent, world);

    SourceSpec spec = buildSourceSpec(ent, "road");
    // Preserve the ORIGINAL block as the saved form, so load→save is a no-op.
    spec.recipe = roadBlock.dump();
    world.add<SourceSpec>(e, spec);
    world.add<RoadEntity>(e, net);                      // the look the builder's products are drawn with

    Renderable r;
    r.renderLayer = engine::LayerRoads;              // debug layer toggle
    r.material.albedo = Vec3(1, 1, 1);               // hue carried in vertex colour
    r.material.roughness = 0.93f;
    if (net.look.markings)                           // lane paint via the surface shader
        r.material.setSurface(RenderMaterial::Surface::RoadMarkings);
    // WHICH BUILDER IS DATA (roads module, docs/road-module-plan.md): the road
    // block's "builder" names it, default "lanes" -- the one builder since the lattice
    // retired (2026-10-14). The builder owes the surface, the deck it
    // rides and the kerb band; the mesher's own curb band outlines ride along
    // for the city map, so the sidewalks drawn are the sidewalks built.
    roads::RoadBuildInput buildIn;
    buildIn.road = &net;
    buildIn.ground = drapeGround;
    buildIn.options = roadBlock;
    buildIn.level = g_levelRoot;      // the lanes builder is produced per level
    buildIn.levelPath = g_levelPath;
    buildIn.ordinal = index;
    buildIn.entityIndex = entityIndex;
    roads::RoadBuilder& builder = roads::roadBuilderFor(roadBlock);
    roads::RoadProducts built = builder.build(buildIn);
    // A CITY BUILDER KNOWS ITS OWN SIDEWALK. The entity's `look` is the recipe's, and a road
    // built from a baked graph has no recipe — so the citysim read a default 3.5 m band beside
    // a 5 m city and put its bays, poles and crosswalks in the wrong place. Take the width the
    // builder actually paved.
    if (built.bands.sidewalkWidth > 0) {
        net.look.sidewalk = built.bands.sidewalkWidth;
        if (built.bands.curbHeight > 0) net.look.curb = built.bands.curbHeight;
        if (engine::RoadEntity* stored = world.get<engine::RoadEntity>(e)) stored->look = net.look;
    }
    RoadDeckField deck = std::move(built.deck);
    if (!built.bands.loops.empty()) {
        engine::RoadBandDebug band;
        band.loops = std::move(built.bands.loops);
        band.mouthGaps = std::move(built.bands.mouthGaps);
        band.sidewalkWidth =
            built.bands.sidewalkWidth > 0 ? built.bands.sidewalkWidth : net.look.sidewalk;
        world.add<engine::RoadBandDebug>(e, std::move(band));
    }

    spawnRoadMeshes(ent, built.meshes, r, world, renderer, assets, "road:" + std::to_string(index), e, true);
    // The deck the mesh rode, for everything that must stand ON it (RoadDeck).
    if (!deck.empty()) world.add<RoadDeck>(e, RoadDeck{std::move(deck)});
    if (!built.rails.empty()) world.add<RailTracks>(e, RailTracks{built.rails});
#ifdef RT_ROADS_LANES
    {
        const RoadDeck* drawn = world.get<RoadDeck>(e);
        publishCityProducts(builder, buildIn, built, drawn ? &drawn->field : nullptr, world);
    }
#endif
}


#ifdef RT_ROADS_LANES
// A LANE-BUILT CITY, THE LAB'S SPELLING. shape:"lanelab" IS shape:"road" with
// `"builder": "lanes"` and the lanelab block as the road block — one path, two spellings
// (docs/road-module-plan.md phase 3). It keeps its own spelling because a level is
// content: the entity round-trips as a DOCUMENT entity, {"lanelab": {"graph": "<path>"}}
// or the inline graph spec itself (recognised by its "edges"), so a save writes back what
// was authored rather than rewriting Glenn's levels under him.
//
// Everything else — obtaining the city through the bundle (ADR-0084), the per-cell meshes
// with their colliders, the conformed ground, the blocks, the freeway right-of-way and the
// road graph — is the roads module's, reached through the same interface any road entity
// uses. There is no second implementation here any more.
static void loadLanesEntity(const json& ent, World& world, Renderer& renderer, AssetManager& assets, int index,
                            int entityIndex) {
    const json block = ent.contains("lanelab") ? ent["lanelab"] : json::object();
    const Entity doc = spawnDocumentEntity(ent, "lanelab", block.dump(), world);
    json roadBlock = block;
    roadBlock["builder"] = "lanes";

    const auto t0 = std::chrono::steady_clock::now();
    RoadEntity net;                       // the lanes builder plans from its graph, not from nodes
    roads::RoadBuildInput in;
    in.road = &net;
    in.options = roadBlock;
    in.level = g_levelRoot;
    in.levelPath = g_levelPath;
    in.ordinal = index;
    in.entityIndex = entityIndex;
    roads::RoadBuilder& b = roads::roadBuilderFor(roadBlock);
    roads::RoadProducts built = b.build(in);

    Renderable proto;
    proto.renderLayer = engine::LayerRoads;              // debug layer toggle
    std::size_t tris = 0;
    for (const roads::RoadMesh& rm : built.meshes) tris += rm.mesh.indices.size() / 3;
    spawnRoadMeshes(ent, built.meshes, proto, world, renderer, assets,
                    "lanelab:" + std::to_string(index), doc, false);
    // THE DECK, on this spelling too. The citysim stands everything it places on the RoadDeck
    // components it finds in the world, and reads the sidewalk band off a RoadEntity's look —
    // so a lab level needs both as much as a road-entity one does.
    if (!built.bands.loops.empty()) {
        engine::RoadBandDebug band;
        band.loops = built.bands.loops;
        band.mouthGaps = built.bands.mouthGaps;
        band.sidewalkWidth = built.bands.sidewalkWidth;
        world.add<engine::RoadBandDebug>(doc, std::move(band));
    }
    if (built.bands.sidewalkWidth > 0) {
        net.look.sidewalk = built.bands.sidewalkWidth;
        if (built.bands.curbHeight > 0) net.look.curb = built.bands.curbHeight;
    }
    if (!built.deck.empty()) world.add<RoadDeck>(doc, RoadDeck{std::move(built.deck)});
    if (!built.rails.empty()) {
        LOG_INFO << "[lanelab] e" << index << ": " << built.rails.size() << " rail tracks";
        world.add<RailTracks>(doc, RailTracks{built.rails});
    }
    world.add<RoadEntity>(doc, net);      // an empty graph, but its LOOK is the city's
    {
        const RoadDeck* drawn = world.get<RoadDeck>(doc);
        publishCityProducts(b, in, built, drawn ? &drawn->field : nullptr, world);
    }
    LOG_INFO << "[lanelab] e" << index << ": " << built.meshes.size() << " cell meshes, " << tris
             << " triangles, loaded in "
             << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
}
#endif

// A hero parametric tree (shape: "tree"): a real, collidable object you can
// bounce off or shoot at, distinct from the instanced vegetation scatter. The
// bark is one mesh (procedural bark texture, opaque) with a static triangle
// MeshCollider; the leaves are a second entity at the same transform (alpha-cut
// cards, no collision). docs/lsystem-botany-plan.md.
static void loadTreeEntity(const json& ent, World& world, Renderer& renderer,
                           AssetManager& assets, int index) {
    uint32_t seed = 0;
    TreeParams tp = readTreeParams(ent, seed);

    // A RECIPE TREE (tree_recipe.h; the tree lab): "tree": {"recipe": "oak", "seed": 3, "set": {"lobeDepth": 0}} --
    // the species from assets/scripts/tree_recipes.lua, the seed drawing within its ranges, `set` pinning knobs
    //
    // ITS LEVELS OF DETAIL (Glenn, 2026-10-17: "hero trees have everything wielded. And then mid level doesn't have
    // to wield them all and then furthest would be cards"): a recipe with near foliage (a leaf kit or sprays) and no
    // `foliage` pinned grows TWICE -- the HERO (joints at every fork of wood, leaves one by one or sprays) drawn to
    // kLodHeroOut, and the MID (joints on the trunk and main limbs only, crossed cards) from there out, the two
    // crossfading per pixel over the band (FLAG_LOD_BAND) and each culled outside its own range. "lod": false keeps
    // the one tree (the lab's comparison rows pin foliage and get the one they pin).
    constexpr float kLodBand0 = 24.0f, kLodBand1 = 30.0f;
    std::string barkStyle = ent.contains("tree") ? ent["tree"].value("barkStyle", std::string()) : std::string();
    struct Level { TreeMesh tm; LeafCardAtlas atlas; float in0 = 0, in1 = 0, out0 = 0, out1 = 0; Real minD = 0, maxD = 0; };
    std::vector<Level> levels;
    bool fromRecipe = false;
#ifdef RT_ENABLE_SCRIPTING
    if (ent.contains("tree") && ent["tree"].contains("recipe")) {
        std::string path;
        const TreeRecipeBook& book = shippedTreeRecipes(&path);
        if (!path.empty() && std::find(g_loadedScriptFiles.begin(), g_loadedScriptFiles.end(), path) == g_loadedScriptFiles.end())
            g_loadedScriptFiles.push_back(path);   // (the script watcher reloads the level on an edit)
        const std::string name = ent["tree"]["recipe"].get<std::string>();
        // (its AGE: "tree": {"recipe": "oak", "age": "ancient"} -- tree_recipe.h TreeAge)
        const TreeRecipe* found = book.find(name);
        // (and its FORM: "form": "stand", a forest-grown tree -- TreeRecipe::forms)
        const TreeRecipe agedR = found ? formedRecipe(agedRecipe(*found, ent["tree"].value("age", std::string())),
                                                      ent["tree"].value("form", std::string()))
                                       : TreeRecipe{};
        if (const TreeRecipe* r = found ? &agedR : nullptr) {
            std::map<std::string, double> overrides;
            if (ent["tree"].contains("set") && ent["tree"]["set"].is_object())
                for (auto it = ent["tree"]["set"].begin(); it != ent["tree"]["set"].end(); ++it)
                    if (it.value().is_number()) overrides[it.key()] = it.value().get<double>();
            if (barkStyle.empty()) barkStyle = r->bark;
            RecipeLodBands bands;
            bands.hero0 = kLodBand0; bands.hero1 = kLodBand1;
            for (RecipeTreeLevel& rl : growRecipeLevels(*r, seed, overrides, bands, ent["tree"].value("lod", true))) {
                Level L;
                L.tm = std::move(rl.tree);
                L.atlas = std::move(rl.atlas);
                L.in0 = rl.in0; L.in1 = rl.in1; L.out0 = rl.out0; L.out1 = rl.out1;
                L.minD = rl.minDistance; L.maxD = rl.maxDistance;
                levels.push_back(std::move(L));
            }
            fromRecipe = true;
        } else {
            LOG_WARN << "tree e" << index << ": no recipe '" << name << "' in tree_recipes.lua";
            return;
        }
    }
#endif
    if (!fromRecipe) {
        Level L;
        L.tm = growTree(tp, seed);
        levels.push_back(std::move(L));
    }
    if (barkStyle.empty()) barkStyle = "oak";
    if (levels.empty() || levels.front().tm.branches.vertices.empty()) return;

    auto upload = [&](const TextureData& td) -> TextureHandle {   // (once a load per picture: g_treeTextures)
        if (td.pixels.empty()) return TextureHandle{};
        const uint64_t key = textureKey(td);
        auto it = g_treeTextures.find(key);
        if (it != g_treeTextures.end()) return it->second;
        const TextureHandle t = renderer.uploadTexture(td.width, td.height, td.channels, td.pixels.data());
        g_treeTextures.emplace(key, t);
        return t;
    };
    // the bark's maps, once for all its levels
    TextureHandle barkAlbedo, barkNormal;
    {
        // THE BARK by kind (material_recipes.h: furrowed, plated, smooth, papery, ringed; the old style names map on),
        // one tile a kind (cached), else the old per-style maps
        BarkKind barkKind;
        if (barkKindFromName(barkStyle, barkKind)) {
            const BarkTextures bt = barkTextures(barkKind, 1u);
            barkAlbedo = upload(bt.albedo);
            barkNormal = upload(bt.normal);
        } else {
            BarkMaps bm = barkMaps(barkStyleFromName(barkStyle), 256, seed);
            barkAlbedo = upload(bm.albedo);
            barkNormal = upload(bm.normal);
        }
    }
    auto banded = [](RenderMaterial& m, Renderable& r, const Level& L) {
        if (L.in1 > L.in0 || L.out1 > L.out0) {
            m.flags |= RenderMaterial::FLAG_LOD_BAND;
            m.lodIn0 = L.in0; m.lodIn1 = L.in1; m.lodOut0 = L.out0; m.lodOut1 = L.out1;
        }
        r.minDistance = L.minD;
        r.drawDistance = L.maxD;
    };

    for (std::size_t li = 0; li < levels.size(); ++li) {
        const Level& L = levels[li];
        const TreeMesh& tm = L.tm;
        const std::string key = "tree:" + std::to_string(index) + ":" + std::to_string(seed) + ":" + std::to_string(li);
        // Bark entity: textured. The FIRST level's is the tree's *document* entity -- it carries the SourceSpec (with
        // the recipe) so the whole tree round-trips through the LevelWriter -- and its collider (the LAST level's mesh:
        // the cheapest wood, the same limbs). The others are runtime companions regenerated from the recipe on load.
        {
            Entity e = world.create();
            createEntityCommon(e, ent, world);
            if (li == 0) {
                SourceSpec spec = buildSourceSpec(ent, "tree");
                if (ent.contains("tree")) spec.recipe = ent["tree"].dump();
                world.add<SourceSpec>(e, spec);
            }
            Renderable r;
            r.mesh = assets.acquireMesh(tm.branches, key + ":bark");
            r.material.albedo = Vec3(1, 1, 1);   // bark color is baked into vertex color
            r.material.roughness = 1.0f;
            r.material.albedoMap = barkAlbedo;
            r.material.normalMap = barkNormal;
            if (tm.barkBlend) r.material.flags |= RenderMaterial::FLAG_UV_BLEND;   // (a trunk zone's bark crossfades)
            if (ent.contains("material")) applyMaterial(ent["material"], r.material);
            banded(r.material, r, L);
            world.add<Renderable>(e, r);
            if (li == 0) {
                const TreeMesh& phys = levels.back().tm;
                MeshCollider mc;
                mc.vertices = phys.collisionVertices;
                mc.indices = phys.collisionIndices;
                mc.surface = ColliderSurface::Wood;
                if (ent.contains("physics"))
                    mc.friction = ent["physics"].value("friction", mc.friction);
                world.add<MeshCollider>(e, mc);
            }
        }
        // Leaf entity: alpha-cut cards (or sprays, or leaves one by one) at the same transform, no collision.
        if (!tm.leaves.vertices.empty()) {
            Entity e = world.create();
            createEntityCommon(e, ent, world);
            Renderable r;
            r.mesh = assets.acquireMesh(tm.leaves, key + ":leaves");
            r.material.albedo = Vec3(1, 1, 1);   // leaf color is baked into vertex color
            r.material.roughness = 0.7f;
            if (!L.atlas.albedo.pixels.empty()) {
                r.material.albedoMap = upload(L.atlas.albedo);
                r.material.normalMap = upload(L.atlas.normal);
            } else {
                r.material.albedoMap = upload(leafTexture(128));
            }
            r.material.flags |= RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_FOLIAGE;
            if (tm.foliage >= 1) r.material.flags |= RenderMaterial::FLAG_TWO_SIDED;   // (sprays, leaves: one winding)
            banded(r.material, r, L);
            world.add<Renderable>(e, r);
        }
    }
}

// A procedural city (shape:"city", ADR-0038): spawn the generated geometry as
// renderable entities (one per material part + roads + trees + ground) and a
// static Box collider per building, so the player walks the streets and bumps
// into buildings. Optionally draped on the level's terrain (the City Arena),
// which already carries its own walk-surface MeshCollider.

#ifdef RT_ENABLE_SCRIPTING
// Run a script entity's recipe into `out`. An on-terrain recipe gets the level's
// ground sampler injected as the `ground` global so it drapes + conforms the
// engine terrain (ADR-0044). Pure model build — no ECS side effects — so the
// loader can pre-run it for cut/fill footprints before the terrain is meshed.
static bool runScriptModel(const json& ent, const std::string& levelDir,
                           const HeightField* ground, ProcModel& out) {
    std::string file = ent.value("file", std::string());
    std::string code = file.empty() ? std::string() : loadScriptCode(file, levelDir);
    if (code.empty()) {
        LOG_WARN << "script entity: cannot read '" << file << "'";
        return false;
    }
    if (const std::string path = resolveScriptPath(file, levelDir); !path.empty())
        g_loadedScriptFiles.push_back(path);
    // A FRESH VM per script entity, deliberately. Every shipped level has one
    // such entity, so the module re-parse is once per load; and the shared-VM
    // alternative leaks `args`/`ground` from one entity into the next (see
    // level_scene.cpp's ensureVm, which sets them only when present).
    ScriptVM vm;
    openProcgenLibrary(vm);
    openModuleLoader(vm, makeModuleSource(levelDir, &g_loadedScriptFiles));
    openModelFiles(vm, makeModelFileSource(levelDir));
    openModelStore(vm, [levelDir](const std::string& name, std::string* why) { return obtainModel(name, levelDir, why); });
    vm.setGlobalNumber("seed", ent.value("seed", 0.0));
    if (ent.contains("opts")) setRecipeArgs(vm, ent["opts"].dump());
    if (ground != nullptr) setGlobalHeightField(vm, "ground", *ground);
    std::string err;
    if (!runProcgenModelValue(vm, code, out, &err)) {
        LOG_ERROR << "script entity '" << file << "': " << err;
        return false;
    }
    return true;
}
#endif

// ROAD SIGNS (shape:"road_signs", ADR-0110): a sign plan (road_signs.h, e.g. `city_plan
// island-cities`' signs.json) built -- faces baked into atlas pages CACHED under cache/road_signs by
// their content (a level loads them, it does not letter them), posts and gantries on the ground.
static void loadRoadSignsEntity(const json& ent, const std::string& levelDir, World& world, Renderer& renderer,
                                AssetManager& assets, const HeightField* ground) {
    {
        // Document entity, as shape:"script" has: the sign meshes below are runtime companions with no
        // SourceSpec, so without it the editor's save dropped the whole entity from the level.
        json recipe;
        for (const char* k : {"file", "signs"})
            if (ent.contains(k)) recipe[k] = ent[k];
        spawnDocumentEntity(ent, "road_signs", recipe.dump(), world);
    }
    const engine::Font* font = engine::signFont();
    if (!font) { LOG_WARN << "[roadsigns] no sign font: no road signs"; return; }
    std::vector<engine::IslandSign> signs;
    if (ent.contains("signs")) signs = engine::roadSignsFromJson(ent["signs"]);
    else if (ent.contains("file")) {
        const std::string rel = ent["file"].get<std::string>();
        std::ifstream in(levelDir.empty() ? rel : levelDir + "/" + rel);
        if (!in) in.open(rel);
        if (!in) { LOG_WARN << "[roadsigns] cannot read " << rel; return; }
        json j;
        in >> j;
        signs = engine::roadSignsFromJson(j.contains("signs") ? j["signs"] : j);
    }
    if (signs.empty()) return;
    const auto t0 = std::chrono::steady_clock::now();
    const engine::RoadSignAtlas atlas = engine::bakeRoadSignAtlas(signs, *font, "cache/road_signs");
    // WHAT A SIGN STANDS ON (#92, Glenn: "planted but not visible by cars on the elevated freeway ... Signs that
    // hang overhead a freeway are buried in the road"): the road deck where there is one -- the freeway's first,
    // since a freeway sign serves the freeway -- else the terrain. Standing every sign on the terrain put the
    // viaduct's signs on the ground under it and its gantries' boards inside the deck.
    auto decks = std::make_shared<std::vector<engine::RoadDeckField>>();
    world.each<engine::RoadDeck>([&](Entity, engine::RoadDeck& d) { decks->push_back(d.field); });
    const auto terrainAt = [ground](double x, double z) { return ground && *ground ? (*ground)(x, z) : 0.0; };
    const engine::RoadClass freewayClass = engine::RoadClass::Freeway;
    auto freewayDeckAt = [decks, freewayClass](double x, double z, double margin, double* y) {
        for (const engine::RoadDeckField& f : *decks)
            if (f.heightOn(x, z, margin, &freewayClass, 0.0, 1e9, y)) return true;
        return false;
    };
    const std::function<double(double, double)> groundAt = [decks, terrainAt, freewayDeckAt](double x, double z) {
        double y;
        if (freewayDeckAt(x, z, 2.0, &y)) return y;
        for (const engine::RoadDeckField& f : *decks)
            if (f.heightAt(x, z, 1.0, &y)) return y;
        return terrainAt(x, z);
    };
    // A ROADSIDE freeway sign where the freeway is up on a viaduct moves onto the deck's edge: stepping in from
    // where it was planned (beside the pavement) toward the carriageway, to the first freeway deck standing
    // well above the ground at the sign
    {
        int onDeck = 0;
        for (engine::IslandSign& s : signs) {
            const bool freewaySign = s.kind == "advance" || s.kind == "route" || s.kind == "distance" || s.kind == "gore";
            if (!freewaySign || s.mount != "roadside" || decks->empty()) continue;
            const double gy = terrainAt(s.at.x, s.at.y);
            double y;
            if (freewayDeckAt(s.at.x, s.at.y, 0.5, &y)) continue;   // already on it
            // across the travel direction, both ways (the plan is mirrored into the world: which side the
            // carriageway lies is not assumed), nearest deck first
            const engine::Vec2 across(s.facing.y, -s.facing.x);
            bool moved = false;
            for (int step = 1; step <= 14 && !moved; ++step)
                for (double sgn : {1.0, -1.0}) {
                    const engine::Vec2 in = across * sgn;
                    const engine::Vec2 p = s.at + in * static_cast<double>(step);
                    if (!freewayDeckAt(p.x, p.y, 0.0, &y)) continue;
                    if (y > gy + 3.0) { s.at = p + in * 0.6; ++onDeck; }   // just inside the deck edge: the parapet line
                    moved = true;
                    break;
                }
        }
        if (onDeck > 0) LOG_INFO << "[roadsigns] " << onDeck << " roadside sign(s) moved up onto the elevated freeway's deck";
    }
    const engine::RoadSignMeshes sm = engine::buildRoadSignMeshes(signs, atlas, groundAt, ent.value("carriageHalf", 11.0));
    std::vector<TextureHandle> pages;
    for (const engine::TextImage& pg : atlas.pages) pages.push_back(renderer.uploadTexture(pg.w, pg.h, 4, pg.rgba.data()));
    const double dist = ent.value("drawDistance", 900.0);
    int n = 0;
    for (const engine::RoadSignMeshes::Panels& p : sm.panels) {
        if (p.mesh.vertices.empty()) continue;
        InstanceGroup g;
        g.mesh = assets.acquireMesh(p.mesh, "roadsigns:faces:" + std::to_string(n++));
        g.material.albedo = Vec3(1, 1, 1);
        g.material.roughness = 0.45f;
        g.material.albedoMap = pages[static_cast<std::size_t>(p.page)];
        g.material.flags |= RenderMaterial::FLAG_ALPHA_TEST;   // the rounded corners and the air beside an exit tab
        g.transforms.push_back(Mat4());
        g.boundsCenter = p.centre;
        g.boundsRadius = static_cast<float>(p.radius + 1.0);
        g.drawDistance = dist;
        g.drawClass = engine::DrawClass::Furniture;
        world.add<InstanceGroup>(world.create(), g);
    }
    for (const engine::RoadSignMeshes::Steel& p : sm.steel) {
        if (p.mesh.vertices.empty()) continue;
        InstanceGroup g;
        g.mesh = assets.acquireMesh(p.mesh, "roadsigns:steel:" + std::to_string(n++));
        g.material.albedo = Vec3(1, 1, 1);   // colour rides the verts
        g.material.metallic = 0.6f;
        g.material.roughness = 0.45f;
        g.transforms.push_back(Mat4());
        g.boundsCenter = p.centre;
        g.boundsRadius = static_cast<float>(p.radius + 1.0);
        g.drawDistance = dist;
        g.drawClass = engine::DrawClass::Furniture;
        world.add<InstanceGroup>(world.create(), g);
    }
    LOG_INFO << "[roadsigns] " << signs.size() << " signs on " << atlas.pages.size() << " atlas page(s)"
             << (atlas.fromCache ? " (cached " : " (baked, cached as ") << atlas.key << ") in "
             << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
}

// A Lua recipe entity (shape:"script", ADR-0042): run the recipe and spawn its
// composable model — parts as Renderable entities, instance groups as
// InstanceGroups. The realtime twin of level_scene's bakeProcModel, so the same
// city.lua that renders offline also populates the viewer/editor. `prebuilt` is
// a model the loader already ran (on-terrain pre-pass); `ground` injects the
// level terrain for an on-terrain recipe run here.
static void loadScriptEntity(const json& ent, const std::string& levelDir,
                             World& world, Renderer& renderer, AssetManager& assets,
                             int index, const ProcModel* prebuilt = nullptr,
                             const HeightField* ground = nullptr) {
#ifdef RT_ENABLE_SCRIPTING
    std::string file = ent.value("file", std::string());

    // Document entity: carries the SourceSpec (recipe) so the shape:"script"
    // entity round-trips through the editor's save-then-reload. Without it the
    // recipe is dropped on Play→save and the world comes back empty on reload —
    // the same failure the tree (bark) and city (doc) entities avoid. The
    // render/instance entities spawned below are runtime companions, regenerated
    // from this recipe on load. Created before the file read so even a recipe
    // that fails to load (transient missing file) still round-trips.
    {
        json recipe;
        recipe["file"] = file;
        if (ent.contains("seed")) recipe["seed"] = ent["seed"];
        // Carry the recipe's `opts` so they survive the editor's save→reload: the
        // script reads them via setRecipeArgs (`args`), so dropping them here makes
        // e.g. a radial city fall back to city.lua's default grid on the next load.
        if (ent.contains("opts")) recipe["opts"] = ent["opts"];
        spawnDocumentEntity(ent, "script", recipe.dump(), world);
    }

    ProcModel localModel;
    const ProcModel* modelPtr = prebuilt;
    if (modelPtr == nullptr) {
        if (!runScriptModel(ent, levelDir, ground, localModel)) return;
        modelPtr = &localModel;
    }
    const ProcModel& model = *modelPtr;
    const std::string key = "script:" + std::to_string(index);
    // Optional world placement: recipe geometry is authored around the origin, so
    // an entity `position` [x,y,z] offsets the whole spawned model. A planet recipe
    // uses it to sit the body in front of the scene-view camera (which starts at a
    // fixed eye) instead of enclosing it. Parts are the render path; recipes that
    // also emit instances/colliders would need the same offset (none do today).
    Vec3 spawnOffset = ent.contains("position") ? parseVec3(ent["position"]) : Vec3(0, 0, 0);
    // What a mesh is made of, for the renderer (model_spawn.h): the model's parts and every used piece's parts go
    // through this, so a part looks the same placed once or many times.
    ModelDresser dresser(renderer, assets);
    auto dress = [&](const ProcMaterial& made, const RenderMesh& mesh, const std::string& meshKey, RenderMaterial& out) -> MeshHandle {
        return dresser.dress(made, mesh, meshKey, out);
    };

    for (std::size_t i = 0; i < model.parts.size(); ++i) {
        const ProcPart& part = model.parts[i];
        // The full level only: a model's lower levels of detail are picked by distance once a model is drawn as one
        // thing (the prefab's drawing, #191 step 7); separate part entities would each switch at their own distance.
        if (part.mesh.vertices.empty() || part.level != 0) continue;
        Entity e = world.create();
        // The part's entity sits at the node the part hangs on. The root's frame is no move and no turn, so a flat
        // model's geometry stays world-space. (A textured part's tiling is laid in its node's space, so the pattern
        // stays with the piece.)
        const ProcFrame at = model.nodeFrame(part.node);
        Transform t;
        t.position = spawnOffset + at.position;
        t.orientation = at.rotation;
        world.add<Transform>(e, t);
        world.add<PrevTransform>(e, PrevTransform{t});
        Renderable r;
        r.mesh = dress(model.materialOf(part), part.mesh, key + ":part" + std::to_string(i), r.material);
        world.add<Renderable>(e, r);
        // Optional axial spin (procedural-planet-plan): an `angularVelocity`
        // [x,y,z] (axis · rad/s) on the entity makes MotionSystem rotate each part
        // about its origin. A planet recipe's parts are world-space centred on the
        // origin, so this spins the body on its axis. No RigidBody, so MotionSystem
        // (not physics) integrates it.
        if (ent.contains("angularVelocity")) {
            Vec3 av = parseVec3(ent["angularVelocity"]);
            if (av.lengthSquared() > 0.0) world.add<Velocity>(e, Velocity{Vec3(), av});
        }
    }

    // Used pieces (proc_model.h ProcUse): each part of a piece is one instanced draw, placed at every copy. A piece
    // of one mesh on its root is the instance group this grew from.
    const std::vector<ProcDrawnPiece> drawn = drawnPieces(model);
    for (std::size_t gi = 0; gi < drawn.size(); ++gi) {
        const ProcDrawnPiece& d = drawn[gi];
        if (d.part->mesh.vertices.empty() || d.transforms.empty()) continue;
        InstanceGroup g;
        g.mesh = dress(d.piece->materialOf(*d.part), d.part->mesh, key + ":inst" + std::to_string(gi), g.material);
        g.transforms = d.transforms;
        Vec3 centroid(0, 0, 0);
        for (const Mat4& tr : g.transforms)
            centroid = centroid + Vec3(tr.m[0][3], tr.m[1][3], tr.m[2][3]);
        centroid = centroid / static_cast<Real>(g.transforms.size());
        Real spread = 0;
        for (const Mat4& tr : g.transforms)
            spread = std::max(spread,
                              (Vec3(tr.m[0][3], tr.m[1][3], tr.m[2][3]) - centroid).length());
        BoundingSphere mb = assets.meshBounds(g.mesh);
        g.boundsCenter = centroid;
        g.boundsRadius = spread + (mb.center.length() + mb.radius) * 1.5;
        world.add<InstanceGroup>(world.create(), g);
    }

    // Physics colliders (ADR-0042): the model's collision shapes and its used pieces', as static world geometry
    // (model_spawn.h, shared with a stamped prefab).
    spawnModelColliders(world, model);
#else
    (void)ent; (void)levelDir; (void)world; (void)renderer; (void)assets; (void)index;
    LOG_WARN << "script entity skipped (scripting disabled in this build)";
#endif
}

static void loadEntities(const json& entities, const json& root, World& world,
                         Renderer& renderer, AssetManager& assets,
                         const std::string& levelDir, bool editorMode,
                         const std::vector<std::pair<const json*, ProcModel>>*
                             scriptCache = nullptr,
                         const HeightField* ground = nullptr) {
    MaterialTable materials = buildMaterialTable(root);   // named "materials" table
    SurfaceTexCache surfaceTex;   // one bake+upload per surface across the load
    int treeIndex = 0;
    // Where each entity sits in the level's array: a builder produced per LEVEL finds its
    // own section of the bundle by this (roads::lanes::cityOrdinalForEntity).
    int entityIndex = -1;
    int scriptIndex = 0;
    int roadIndex = 0;
    ModelDresser prefabDresser(renderer, assets);   // one for the load: a material's maps go up once for every stamped prefab
    for (auto& ent : entities) {
        ++entityIndex;
        // Hero parametric tree: a collidable, textured object (not scatter).
        if (ent.value("shape", std::string()) == "tree") {
            loadTreeEntity(ent, world, renderer, assets, treeIndex++);
            continue;
        }
        // One character, playing a clip (held at "time" while editing): { "shape": "character", "character": { "kit", "body"?, "clip"?, "time"?, "look"?, "borrows"?, "holds"?, "recorded"?, "muscles"?, "solid"? } }.
        if (ent.value("shape", std::string()) == "character") {
            const json who = ent.value("character", json::object());
            // the document entity stands whether or not the kit is here, so saving the level never drops the character
            const Entity doc = spawnDocumentEntity(ent, "character", who.dump(), world);
            CharacterSpec spec;
            spec.kit = who.value("kit", spec.kit);
            spec.body = who.value("body", spec.body);
            spec.clip = who.value("clip", spec.clip);
            spec.time = who.value("time", spec.time);
            spec.look = who.value("look", spec.look);
            spec.borrows = who.value("borrows", spec.borrows);
            const json holds = who.value("holds", json::object());
            for (const auto& hold : holds.items()) {   // "hand.L": { "at": [x, y, z], "out"?: [x, y, z] }
                CharacterSpec::Hold& on = spec.holds[hold.key()];
                on.at = parseVec3(hold.value().value("at", json::array({0, 0, 0})));
                on.out = normalize(parseVec3(hold.value().value("out", json::array({0, 1, 0}))));
            }
            spec.recorded = who.value("recorded", spec.recorded);
            spec.muscles = who.value("muscles", spec.muscles);
            spec.solid = who.value("solid", spec.solid);
            std::string why;
            if (!spawnCharacter(world, renderer, assets, spec, *world.get<Transform>(doc), why))
                LOG_WARN << "character entity '" << ent.value("name", std::string()) << "' not drawn: " << why;
            continue;
        }
        // A city's roads (shape:"road", a lanes builder block): built by the road builder from the level's bundle.
        if (ent.value("shape", std::string()) == "road") {
            static const HeightField kFlat;
            loadRoadEntity(ent, world, renderer, assets, roadIndex++, ground ? *ground : kFlat, entityIndex);
            continue;
        }
#ifdef RT_ROADS_LANES
        // The lanes builder (ADR-0083): drivable, apart from the lattice mesher.
        if (ent.value("shape", std::string()) == "lanelab") {
            loadLanesEntity(ent, world, renderer, assets, roadIndex++, entityIndex);
            continue;
        }
#endif
        if (ent.value("shape", std::string()) == "road_signs") {
            loadRoadSignsEntity(ent, levelDir, world, renderer, assets, ground);
            continue;
        }
        // Lua recipe (ADR-0042): run the script and spawn its composable model —
        // the same shape:"script" the offline tracer renders, now in the viewer.
        // An on-terrain recipe was pre-run (for terrain grading) and is spawned
        // from the cache; others run now, with the level ground injected.
        // A stamped prefab (#191 step 7): { "shape": "prefab", "prefab": "crane", "position": [...] }. One entity of
        // a line in prefabs.lua: a model instance, the pieces that draw it and its collision bodies
        // (prefab_stamp.h). The entity itself is the document entity: it carries the SourceSpec the editor saves.
        if (ent.value("shape", std::string()) == "prefab") {
#ifdef RT_ENABLE_SCRIPTING
            // "prefab": "<name>" is a line in prefabs.lua. "prefab": { "recipe": "<script>", "args": {...},
            // "physics": "static" | "none", "script": "<behaviour>" } is a model straight from a recipe, for one
            // still being written (the editor's model studio): no line in either list yet.
            const json what = ent.contains("prefab") ? ent["prefab"] : json();
            Transform at;
            if (ent.contains("position")) at.position = parseVec3(ent["position"]);
            at.orientation = parseOrientation(ent);
            std::string why;
            Prefab prefab;
            bool found = false;
            std::string modelName;
            if (what.is_object()) {
                prefab.recipe = what.value("recipe", std::string());
                prefab.name = prefab.recipe;
                if (what.contains("args") && what["args"].is_object()) prefab.recipeArgs = what["args"].dump();
                prefab.body = what.value("physics", std::string("static")) == "none" ? Prefab::Body::None : Prefab::Body::Static;
                prefab.script = what.value("script", std::string());
                found = !prefab.recipe.empty();
                if (!found) why = "\"prefab\": { ... } needs a `recipe`";
                modelName = recipeModelName(prefab.recipe, prefab.recipeArgs);
            } else {
                found = findPrefab(what.is_string() ? what.get<std::string>() : std::string(), prefab, levelDir, &why);
                modelName = prefab.model;
                // (the list itself is watched, found or not: a line with a mistake in it can be mended and tried again)
                const std::string list = resolveScriptPath("prefabs.lua", levelDir);
                if (!list.empty() && std::find(g_loadedScriptFiles.begin(), g_loadedScriptFiles.end(), list) == g_loadedScriptFiles.end())
                    g_loadedScriptFiles.push_back(list);
            }
            const Entity stamped = found ? stampPrefab(world, &prefabDresser, prefab, at, levelDir, &why) : Entity();
            // What it was built from is watched, so an edit to its recipe (or to a library the recipe requires)
            // reloads the level, and a recipe that failed can be fixed and tried again.
            if (found) {
                for (const std::string& path : modelSourceFiles(modelName, levelDir))
                    if (std::find(g_loadedScriptFiles.begin(), g_loadedScriptFiles.end(), path) == g_loadedScriptFiles.end())
                        g_loadedScriptFiles.push_back(path);
                if (!prefab.script.empty()) {
                    const std::string behaviour = resolveScriptPath(prefab.script, levelDir);
                    if (!behaviour.empty() && std::find(g_loadedScriptFiles.begin(), g_loadedScriptFiles.end(), behaviour) == g_loadedScriptFiles.end())
                        g_loadedScriptFiles.push_back(behaviour);
                }
            }
            if (!stamped.valid()) {
                LOG_ERROR << "prefab entity '" << ent.value("name", std::string()) << "': " << why;
                continue;
            }
            // (stamped all the same: a recipe with a mistake in it, shown as it last built)
            if (!why.empty()) LOG_ERROR << "prefab entity '" << ent.value("name", std::string()) << "': " << why << " (showing the last one that built)";
            SourceSpec spec = buildSourceSpec(ent, "prefab");
            spec.recipe = what.dump();   // the writer gives it back as "prefab": <the same>
            world.add<SourceSpec>(stamped, spec);
#else
            LOG_WARN << "prefab entity skipped (scripting disabled in this build)";
#endif
            continue;
        }
        if (ent.value("shape", std::string()) == "script") {
            const ProcModel* pre = nullptr;
            if (scriptCache != nullptr)
                for (const auto& p : *scriptCache)
                    if (p.first == &ent) { pre = &p.second; break; }
            loadScriptEntity(ent, levelDir, world, renderer, assets, scriptIndex++,
                             pre, ground);
            continue;
        }
        // Group / null object: a named transform with no mesh, for parenting.
        if (ent.value("group", false) ||
            (ent.contains("shape") && ent["shape"].get<std::string>().empty()
             && !ent.contains("mesh"))) {
            Entity e = world.create();
            createEntityCommon(e, ent, world);
            SourceSpec spec = buildSourceSpec(ent, "");
            world.add<SourceSpec>(e, spec);
            continue;
        }

        if (ent.contains("mesh")) {
            std::string meshPath = ent["mesh"].get<std::string>();
            if (!meshPath.empty() && meshPath[0] != '/')
                meshPath = levelDir + "/" + meshPath;

            ImportedModel model = ModelImporter::load(meshPath, renderer);
            if (model.meshes.empty()) continue;

            for (size_t i = 0; i < model.meshes.size(); i++) {
                Entity e = world.create();
                createEntityCommon(e, ent, world);

                Renderable r;
                r.mesh = model.meshes[i].meshHandle;
                r.material = model.meshes[i].material;
                // Present keys override the imported material; absent ones
                // keep it (JsonReadVisitor's missing-key semantics). A string
                // value swaps in a shared material from the named table.
                if (ent.contains("material"))
                    r.material = resolveMaterial(ent["material"], materials, r.material);
                world.add<Renderable>(e, r);

                if (i == 0) {
                    addPhysics(e, ent, "box", world);
                    SourceSpec spec = buildSourceSpec(ent, "");
                    spec.meshFile = ent["mesh"].get<std::string>();
                    world.add<SourceSpec>(e, spec);
                }
            }
            continue;
        }

        std::string shape = ent.value("shape", "box");
        auto sizeJ = ent.contains("size") ? ent["size"] : json::array({1, 1, 1});

        Entity e = world.create();
        createEntityCommon(e, ent, world);
        world.add<SourceSpec>(e, buildSourceSpec(ent, shape));

        Renderable r;
        if (ent.contains("material"))
            r.material = resolveMaterial(ent["material"], materials);
        RenderMaterial::Surface surf = r.material.surface();
        if (surf != RenderMaterial::Surface::None) {
            // A material with a baked surface: give this entity its own mesh with
            // planar tiling UVs (the texture tiles at human scale) and bind the
            // baked PBR set, rather than the shared, untextured primitive.
            RenderMesh mesh = MeshBuilder::shape(shape, parseVec3(sizeJ, Vec3(1, 1, 1)));
            applyWorldPlanarUVs(mesh, 1.0 / surfaceWorldTileSize(surf));
            r.mesh = assets.acquireMesh(mesh, "");   // unkeyed: per-entity UVs
            bindSurfaceMaps(r.material, bakeSurfaceTextures(renderer, surf, surfaceTex));
        } else {
            r.mesh = getOrCreateMesh(shape, sizeJ, assets);
        }
        addPhysics(e, ent, shape, world);
        // What rays may meet goes by class (lights.lua raytrace.hits): with none, a floor or a wall was missing from every
        // reflection and bounced no light
        const RigidBody* body = world.get<RigidBody>(e);
        r.drawClass = body && body->motion != BodyMotion::Static ? DrawClass::SimBody : DrawClass::Structure;
        world.add<Renderable>(e, r);
    }

    // Levels authored before stable ids (or with gaps) get them now, so the
    // editor's parenting always has something to reference.
    assignMissingDocumentIds(world);

    if (!editorMode) {
        // PLAY flattens the hierarchy: bake each entity's composed world
        // transform into its Transform and drop the parent link, so the
        // runtime (render, physics) never walks a hierarchy and bodies are
        // created in world space. Compute all world matrices first, then
        // assign, so the result is independent of iteration order.
        std::vector<std::pair<Entity, Mat4>> baked;
        world.each<Transform, SourceSpec>([&](Entity e, Transform&, SourceSpec& s) {
            if (s.parentId != 0) baked.emplace_back(e, worldMatrix(world, e));
        });
        for (auto& [e, m] : baked) {
            Transform flat = transformFromMatrix(m);
            *world.get<Transform>(e) = flat;
            if (auto* prev = world.get<PrevTransform>(e)) prev->value = flat;
            world.get<SourceSpec>(e)->parentId = 0;
        }
    }
}

static void loadPlayer(const json& player, World& world) {
    Entity e = world.create();

    Transform t;
    if (player.contains("position"))
        t.position = parseVec3(player["position"]);

    // The player walks on a CharacterVirtual (collide-and-slide capsule that
    // steps up curbs/stairs), not a dynamic rigid body — a dynamic capsule is
    // stopped dead by a kerb. The collider block keeps the same capsule
    // dimensions it always had.
    CharacterController cc;
    if (player.contains("collider")) {
        auto& col = player["collider"];
        cc.radius = col.value("radius", 0.3);
        cc.halfHeight = col.value("halfHeight", 0.6);   // 1.8 m tall with the radius, like the walkers
    }
    // 0.55 default (roads-v2.1 R4): belt-and-braces with block grading — a
    // curb+lift step tops ~0.5 on slopes; the player must always mount a
    // sidewalk (drive feedback: "player can't walk up onto a sidewalk").
    cc.stepHeight = player.value("stepHeight", 0.55);

    // CDLOD terrain: snap the spawn to just above the surface at its XZ so the
    // character settles onto the ground rather than spawning embedded (below the
    // surface) or falling from far above. Scoped to CDLOD (static-chunk levels
    // have no TerrainLodConfig and keep the authored y).
    const TerrainLodConfig* tc = nullptr;
    world.each<TerrainLodConfig>(
        [&](Entity, TerrainLodConfig& cfg) { if (!tc) tc = &cfg; });
    if (tc && !std::getenv("RT_SPAWN")) {   // RT_SPAWN is taken verbatim (a floor of a tower, say)
        Noise noise(tc->seed);
        double surface = terrainHeight(tc->params, noise, t.position.x, t.position.z);
        t.position.y = surface + cc.radius + cc.halfHeight + 1.0;   // drop ~1 m on
    }

    world.add<Transform>(e, t);
    world.add<PrevTransform>(e, PrevTransform{t});
    world.add<CharacterController>(e, cc);
    world.add<ControlledBy>(e, ControlledBy{0});
}

static void loadLighting(const json& lighting, RenderView& view) {
    auto& l = view.lighting;

    if (lighting.contains("sun")) {
        auto& sun = lighting["sun"];
        l.sun.direction  = parseVec3(sun["direction"], l.sun.direction);
        l.sun.color      = parseVec3(sun["color"], l.sun.color);
        l.sun.intensity  = sun.value("intensity", l.sun.intensity);
        l.sun.castsShadow = sun.value("castsShadow", true);
        // Static-sun truth for the dusk predicates: a level authored at dusk
        // must read as dusk. The day/night cycle overwrites this per frame
        // when enabled (and may hang the MOON in slot 0, which is why the
        // predicates read this and never sun.direction).
        l.solarElevation = static_cast<float>(l.sun.direction.y);
    }

    if (lighting.contains("pointLights")) {
        l.pointLights.clear();
        for (auto& pl : lighting["pointLights"]) {
            PointLight p;
            p.position  = parseVec3(pl["position"]);
            p.color     = parseVec3(pl["color"], Vec3(1, 1, 1));
            p.intensity = pl.value("intensity", 1.0f);
            p.range     = pl.value("range", p.range);
            l.pointLights.push_back(p);
        }
    }

    if (lighting.contains("spotLights")) {
        l.spotLights.clear();
        for (auto& sl : lighting["spotLights"]) {
            SpotLight s;
            s.position       = parseVec3(sl["position"]);
            s.direction      = parseVec3(sl["direction"]);
            s.color          = parseVec3(sl["color"], Vec3(1, 1, 1));
            s.intensity      = sl.value("intensity", 1.0f);
            s.range          = sl.value("range", s.range);
            s.innerConeAngle = sl.value("innerConeAngle", 0.3f);
            s.outerConeAngle = sl.value("outerConeAngle", 0.5f);
            s.castsShadow    = sl.value("castsShadow", false);
            l.spotLights.push_back(s);
        }
    }

    if (lighting.contains("shadow")) {
        auto& sh = lighting["shadow"];
        l.shadow.enabled    = sh.value("enabled", l.shadow.enabled);
        l.shadow.bias       = sh.value("bias", l.shadow.bias);
        l.shadow.normalBias = sh.value("normalBias", l.shadow.normalBias);
        l.shadow.pcfRadius  = sh.value("pcfRadius", l.shadow.pcfRadius);
        // Cascade-fit overrides (0 = unset): a big world needs a longer shadow range.
        l.shadow.distance     = sh.value("distance", l.shadow.distance);
        l.shadow.cascadeCount = sh.value("cascades", l.shadow.cascadeCount);
        // Artistic response (ADR-0017 Phase 2)
        l.shadowArtistic.strength        = sh.value("strength", l.shadowArtistic.strength);
        l.shadowArtistic.ambientStrength = sh.value("ambientStrength", l.shadowArtistic.ambientStrength);
        if (sh.contains("tint"))
            l.shadowArtistic.tint = parseVec3(sh["tint"], l.shadowArtistic.tint);
    }

    l.exposure          = lighting.value("exposure", l.exposure);
    l.ambientMultiplier = lighting.value("ambientMultiplier", l.ambientMultiplier);
    if (lighting.contains("ambientTint"))
        l.ambientTint = parseVec3(lighting["ambientTint"], l.ambientTint);
}

static void loadPlayerSpawn(const json& player, World& world,
                            AssetManager& assets) {
    Entity e = world.create();
    Transform t;
    if (player.contains("position"))
        t.position = parseVec3(player["position"]);
    world.add<Transform>(e, t);
    world.add<PrevTransform>(e, PrevTransform{t});
    world.add<PlayerSpawn>(e);

    Renderable gizmo;
    gizmo.mesh = assets.acquireMesh(MeshBuilder::capsule(0.3f, 0.8f),
                                    "playerspawn:capsule");
    gizmo.material.albedo = Vec3(0.2, 0.8, 0.3);   // green = "you start here"
    gizmo.material.roughness = 0.5f;
    world.add<Renderable>(e, gizmo);
}

// (parseTerrainParams moved to level_params.cpp as readTerrainParams — the
// ONE parse both this loader and the offline importer use.)

// Procedural terrain (ADR-0021 persistence: the document stores the recipe —
// seed + params — and the engine regenerates the mesh at load, rather than
// serializing the geometry). The terrain entity carries no SourceSpec, so the
// LevelWriter never writes it back as a document entity (it stays a regenerated
// runtime object); its GPU mesh is owned by the AssetManager and freed on the
// next clear().
// TERRAIN LAYERS (procgen/ground_layers.h): when the terrain's cover bakes WEIGHTS into its
// vertex colour (TerrainParams::coverWeights), give its material the four layer textures --
// grass, dirt, sand, rock, in the albedo, MR, normal and AO slots -- and the TerrainLayers
// surface. Built once per palette and seed, cached on disk. False = not layered (as before).
static bool applyGroundLayers(RenderMaterial& m, const TerrainParams& p, Renderer* renderer) {
    if (!p.cover || !p.coverWeights || !renderer) return false;
    const GroundCoverParams& gp = p.cover->params();
    const int size = 512;
    auto upload = [&](GroundLayer layer, const Vec3& base) {
        const TextureData td = groundLayerTextureCached(layer, base, size, gp.seed);
        return renderer->uploadTexture(td.width, td.height, td.channels, td.pixels.data());
    };
    m.albedoMap = upload(GroundLayer::Grass, gp.grass);
    m.metallicRoughnessMap = upload(GroundLayer::Dirt, gp.dirt);
    m.normalMap = upload(GroundLayer::Sand, gp.sand);
    {   // the rock: its four sub-layers in one atlas (ADR-0210)
        const TextureData td = groundRockAtlasCached(gp.rock, size, gp.seed);
        m.aoMap = renderer->uploadTexture(td.width, td.height, td.channels, td.pixels.data());
    }
    m.albedo = Vec3(1, 1, 1);
    m.roughness = 0.95f;
    m.metallic = 0.0f;
    m.setSurface(RenderMaterial::Surface::TerrainLayers);
    m.seaLevelOver = static_cast<float>(p.seaLevel);   // (-1e30 with no sea: nothing is under it)
    return true;
}

// Chunked terrain (ADR-0034 Phase 1): a grid of independently-meshed chunks, each
// with its own tight AABB so frustum culling rejects off-screen chunks, replacing
// the single origin-centred tile + concentric LOD rings. Near chunks (within the
// collider radius) carry a static collider so the player walks on them. Opt-in via
// the level's "chunks" key; without it, loadTerrain keeps the legacy single tile.
static void loadChunkedTerrain(const TerrainParams& p, const Noise& noise,
                               const json& t, World& world, AssetManager& assets, Renderer* renderer) {
    int chunksPerSide = t.value("chunks", 1);
    float chunkSize = t.value("chunkSize", p.size);
    int res = t.value("chunkResolution", p.resolution);
    // Default collider coverage: the central chunk and its immediate neighbours.
    float colliderRadius = t.value("colliderRadius", chunkSize * 1.5f);

    RenderMaterial material;
    bool hasMat = t.contains("material");
    if (hasMat) applyMaterial(t["material"], material);
    else {
        material.albedo = Vec3(0.42, 0.5, 0.32);
        material.roughness = 0.95f;
    }

    applyGroundLayers(material, p, renderer);
    auto chunks = generateTerrainChunks(p, noise, chunksPerSide, chunkSize, res,
                                        colliderRadius);
    for (TerrainChunk& chunk : chunks) {
        Entity e = world.create();
        world.add<Transform>(e, Transform{});             // mesh is world-space
        world.add<PrevTransform>(e, PrevTransform{Transform{}});
        if (chunk.collider) {
            MeshCollider mc;
            mc.append(chunk.mesh);
            mc.surface = ColliderSurface::Terrain;
            world.add<MeshCollider>(e, mc);
        }
        Renderable r;
        r.mesh = assets.acquireMesh(chunk.mesh, "terrain_chunk_" +
                                    std::to_string(chunk.cx) + "_" +
                                    std::to_string(chunk.cz));
        r.material = material;
        world.add<Renderable>(e, r);
    }
}

// CDLOD heightfield terrain (ADR-0036, open-world Phase 1c): stamp a single
// TerrainLodConfig the TerrainLodSystem drives each frame (selection + morph +
// streaming-ready cache), instead of static chunk entities. Opt-in via the terrain
// block's "cdlod" key (an object of overrides, or `true` for defaults). The
// TerrainLodSystem also maintains a moving window of near-node colliders (ADR-0036)
// so the player walks on the surface.
// THE BAKED GROUND'S CONTENT KEY (ADR-0095): everything the field reads -- the whole level JSON
// (terrain, roads, grading, earthwork all come from it), the lane city's bundle (the carved grid),
// every flatten the loader assembled, and a code tag bumped when the height code changes.
static constexpr const char* kBakedGroundCodeTag = "2026-10-21.2";   // 10-21.2: the road grid in a corridor along the roads, the full-resolution ground beyond (ADR-0221)   // 09-26.1: .1: the snowline wanders (lobes, aspect, tongues; ADR-0118)
static constexpr const char* kHydroCarveCodeTag = "2026-09-25.shelf";   // sea mouths carry their channel across the shelf
static uint64_t bakedGroundKey(const json& root, const TerrainParams& p) {
    using namespace engine::bundle;
    uint64_t h = fnv1aStr(std::string("rt-baked-ground/") + kBakedGroundCodeTag);
    // only what shapes the GROUND: the terrain block (relief, erosion, rivers, cdlod), and below the river
    // carve, the road bundle and every flatten (grading, pads). It hashed the whole level before, so a
    // tweak to the lighting, or the editor handing the loader its re-serialised document of the same level,
    // rebuilt the island's 345 MB ground from scratch
    // (the block minus what only paints the ground or stands on it -- a cover-palette or forest tweak must not
    // rebuild the 345 MB pyramid; rivers and trails stay: the carve and the trail refine shape the heights)
    if (root.contains("terrain")) {
        nlohmann::json tb = root["terrain"];
        for (const char* k : {"groundCover", "material", "forest"}) tb.erase(k);
        h = fnv1aStr(tb.dump(), h);
    }
    // the river carve's own code tag: only levels with rivers re-bake when it changes
    if (p.hydro) h = fnv1aStr(std::string("hydro/") + kHydroCarveCodeTag, h);
    // ...and the weathered ground's (ADR-0126): a regrown ground under an unchanged terrain block kept the
    // OLD pyramid, metres off the new ground -- the player, placed on the new one, stood under the drawn
    // (and collided) old one and fell through the world (Glenn: "there's a lot of falling through the floor")
    // the weathered ground: its own content key, not a re-listed tag (it folds the backend and the relief)
    if (root.contains("terrain") && root["terrain"].contains("weather")) h = fnv1aStr(std::string("weather/") + weatheredGroundKey(root["terrain"]), h);
#ifdef RT_ROADS_LANES
    if (g_lanes.bundle) h = fnv1aStr(g_lanes.bundle->manifest().value("key", std::string()), h);
#endif
    for (const TerrainFlatten& f : p.flatten) {
        for (const Vec3& v : f.polygon) { h = fnv1a(&v.x, sizeof(v.x), h); h = fnv1a(&v.z, sizeof(v.z), h); }
        const double nums[] = {f.c, f.dx, f.dz, f.falloff, f.cutBatter, f.fillBatter};
        h = fnv1a(nums, sizeof(nums), h);
        const int ints[] = {static_cast<int>(f.falloffMode), f.priority};
        h = fnv1a(ints, sizeof(ints), h);
    }
    return h;
}

static void loadCdlodTerrain(const TerrainParams& p, const json& t, World& world, uint64_t groundKey, Renderer* renderer) {
    TerrainLodConfig cfg;
    cfg.params = p;
    cfg.seed = t.value("seed", 0u);
    {
        // Height sanity sweep of the FINAL params (flattens folded) — the same
        // field every CDLOD node samples. Catches a garbage flatten plane or a
        // broken eroded base before it renders as mystery geometry.
        Noise sn(cfg.seed);
        const double half = t.contains("cdlod") && t["cdlod"].is_object()
                                ? t["cdlod"].value("worldHalf", 1024.0)
                                : 1024.0;
        double mn = 1e30, mx = -1e30;
        for (int j = -4; j <= 4; ++j)
            for (int i = -4; i <= 4; ++i) {
                double h = terrainHeight(p, sn, half * i / 4.0, half * j / 4.0);
                mn = std::min(mn, h);
                mx = std::max(mx, h);
            }
        LOG_INFO << "[terrain] final field 9x9 sweep: h [" << mn << ", " << mx
                 << "] over half-extent " << half;
    }
    const json& c = t["cdlod"];
    if (c.is_object()) {
        cfg.worldHalf = c.value("worldHalf", cfg.worldHalf);
        cfg.numLods = c.value("numLods", cfg.numLods);
        cfg.gridRes = c.value("gridRes", cfg.gridRes);
        cfg.rangeFactor = c.value("rangeFactor", cfg.rangeFactor);
        cfg.colliderRadius = c.value("colliderRadius", cfg.colliderRadius);
    }
    if (t.contains("material")) applyMaterial(t["material"], cfg.material);
    else {
        cfg.material.albedo = Vec3(0.42, 0.5, 0.32);
        cfg.material.roughness = 0.95f;
    }
    // Give the ground its natural-surface material (micro-relief + roughness) unless
    // the level authored a specific surface. The biome colour stays in the vertex
    // colour; this only adds the normal/roughness detail (Surface::TerrainGround).
    if (cfg.material.surface() == RenderMaterial::Surface::None)
        cfg.material.setSurface(RenderMaterial::Surface::TerrainGround);
    applyGroundLayers(cfg.material, p, renderer);
    // BAKED GROUND (ADR-0095): the final field -- every flatten folded in -- sampled once into
    // a height pyramid, and the CDLOD grid becomes the pyramid's (1 m at the finest level,
    // refined only where the ground needs it). RT_BAKED_TERRAIN=0 draws the formula instead.
    const char* bakedEnv = std::getenv("RT_BAKED_TERRAIN");
    if (c.is_object() && c.value("baked", false) && !(bakedEnv && bakedEnv[0] == '0')) {
        const auto t0 = std::chrono::steady_clock::now();
        const pyramid::PyramidSpec spec = bakedPyramidSpec(cfg.worldHalf);
        // Cached by content (cache/terrain, like the erosion cache): a hit maps the tiles back
        // instead of sampling the field ~70 M times. RT_NOCACHE=1 always builds.
        uint64_t key = groundKey;
        {
            const double sp[] = {spec.originX, spec.originZ, spec.cell0, spec.tolerance, static_cast<double>(spec.levels)};
            key = engine::bundle::fnv1a(sp, sizeof(sp), key);
        }
        // TRAILS refine the ground they cross to the finest cells (ADR-0134): their worn earth is drawn
        // from the cover per vertex, and a smooth meadow's tiles would lose it between vertices
        pyramid::RefineFn refine;
        if (cfg.params.cover && cfg.params.cover->params().trails && !cfg.params.cover->params().trails->empty()) {
            const std::shared_ptr<const TrailNetwork> tr = cfg.params.cover->params().trails;
            refine = [tr](double x0, double z0, double x1, double z1, int) {
                const double cx = 0.5 * (x0 + x1), cz = 0.5 * (z0 + z1), r = 0.5 * std::hypot(x1 - x0, z1 - z0);
                return tr->distance(cx, cz, r + 3.0) < r + 3.0;
            };
            const char tag[] = "trails-refine-v1";
            key = engine::bundle::fnv1a(tag, sizeof(tag), key);
        }
        const char* nocacheEnv = std::getenv("RT_NOCACHE");
        const bool useCache = groundKey != 0 && !(nocacheEnv && nocacheEnv[0] == '1');
        const std::string cachePath = "cache/terrain/" + engine::bundle::hex16(key) + ".pyramid";
        auto pyr = std::make_shared<pyramid::Pyramid>();
        std::string cacheErr;
        const bool hit = useCache && std::filesystem::exists(cachePath) && pyramid::readPyramidBundle(cachePath, key, *pyr, &cacheErr);
        if (!hit) {
            auto noise = std::make_shared<Noise>(cfg.seed);
            const TerrainParams& tp = cfg.params;
            *pyr = pyramid::buildPyramid(
                spec, [&](double x, double z, double step) { return lodVertexHeight(tp, *noise, x, z, step); }, &sharedJobs(), refine);
            if (useCache && !pyramid::writePyramidBundle(*pyr, key, cachePath, &cacheErr))
                LOG_WARN << "[terrain] baked ground not cached: " << cacheErr;
        }
        if (useCache) engine::bundle::noteCacheUse(cachePath, "pyramid");
        // THE WORLD MAPS, over the authored world, each cached beside the tiles (cache/terrain/<key>.wmap):
        //   the NORMAL MAP (ADR-0205): the drawn ground's slope per texel, the far ground's shading -- a texel of
        //     max(2 m, the world / 8192), or the cdlod block's "normalTexel";
        //   the COVER MAP (ADR-0208): the ground-cover weights per texel (grass, dirt, sand, snow), the far ground's
        //     layers -- twice the normal map's texel; keyed on the whole terrain block too (the cover's palette, the
        //     forest's litter, the trails and the rivers' shores all paint it) and kTerrainCoverCodeTag;
        //   the MACRO MAP (ADR-0208): the ground maps' convexity and wetness at the cover map's texels (their own grid
        //     is the weather's, 10 m or 5 m), shading every distance.
        {
            constexpr const char* kTerrainCoverCodeTag = "terrain-cover-map-v1";
            const double extent = 2.0 * cfg.worldHalf;
            const double nTexel = std::max(c.value("normalTexel", std::max(2.0 * spec.cell0, extent / 8192.0)), extent / 16384.0);
            auto worldMap = [&](const char* what, const std::string& tag, int size, uint64_t baseKey,
                                const std::function<TerrainWorldMap()>& bake) {
                const auto t0 = std::chrono::steady_clock::now();
                uint64_t k = baseKey;
                const double kp[] = {extent, static_cast<double>(size)};
                k = engine::bundle::fnv1a(kp, sizeof(kp), k);
                k = engine::bundle::fnv1aStr(tag, k);
                const std::string path = "cache/terrain/" + engine::bundle::hex16(k) + ".wmap";
                auto m = std::make_shared<TerrainWorldMap>();
                const bool hit = useCache && readTerrainWorldMap(path, k, *m);
                if (!hit) {
                    *m = bake();
                    if (useCache && !writeTerrainWorldMap(*m, k, path)) LOG_WARN << "[terrain] " << what << " not cached: " << path;
                }
                if (useCache) engine::bundle::noteCacheUse(path, std::string("wmap:") + what);
                LOG_INFO << "[terrain] " << what << ": " << m->size << "^2 (" << m->texel() << " m, " << m->channels << " channels), "
                         << m->texels.size() / 1048576 << " MB, " << (hit ? "read from " : "baked and cached as ") << path << " in "
                         << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
                return std::shared_ptr<const TerrainWorldMap>(m);
            };
            const std::shared_ptr<const pyramid::Pyramid> pc = pyr;
            const int nSize = std::max(16, static_cast<int>(std::ceil(extent / nTexel)));
            cfg.normalMap = worldMap("normal map", "terrain-normal-map-v2", nSize, key, [&] {
                return bakeTerrainNormalMap([pc](double x, double z) { return pc->height(x, z); }, -cfg.worldHalf, -cfg.worldHalf,
                                            extent, nSize);
            });
            const TerrainParams& tp = cfg.params;
            if (tp.cover && tp.coverWeights) {
                const int cSize = std::max(16, nSize / 2);
                const std::shared_ptr<const TerrainWorldMap> nm = cfg.normalMap;
                const Noise cnoise(cfg.seed);
                cfg.coverMap = worldMap("cover map", std::string(kTerrainCoverCodeTag) + t.dump(), cSize, key, [&] {
                    return bakeTerrainWorldMap(4, [&](double x, double z, uint8_t* out) {
                        const double y = pc->height(x, z);
                        const Vec3 n = nm->normalAt(x, z);
                        const Vec3 w = terrainColor(x, z, y, n.y, cnoise, tp, n.x, n.z);
                        const double sn = terrainSnowWeight(x, z, y, n.y, tp, n.x, n.z);
                        auto b = [](double v) { return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)); };
                        out[0] = b(w.x); out[1] = b(w.y); out[2] = b(w.z); out[3] = b(sn);
                    }, -cfg.worldHalf, -cfg.worldHalf, extent, cSize);
                });
                if (const std::shared_ptr<const TerrainMaps> maps = tp.cover->params().maps) {
                    // ...and, where the ground grew from ROCK LAYERS (ADR-0209), the rock's bands: its tone (the
                    // light and dark beds a face shows) and how hard it is; mid-grey and soft where there are none
                    std::unique_ptr<RockLayers> rock;
                    if (t.contains("weather") && t["weather"].is_object() && t["weather"].contains("grow") &&
                        t["weather"]["grow"].is_object() && t["weather"]["grow"].contains("layers"))
                        rock = std::make_unique<RockLayers>(rockLayersFromJson(t["weather"]["grow"]["layers"]), t.value("seed", 0u) + 17u);
                    // ...and the STAINS (ADR-0213; the macro map's fourth channel): on a steep face, water running off a
                    // ledge or a facet's lip above streaks the rock dark below it -- walk up the fall line from each
                    // texel, the nearest convex break above (the maps' convexity) darkening it with distance, broken into
                    // streaks across the face (noise along the contour); and every crease (concave) a little dark too
                    const Noise stainNoise(t.value("seed", 0u) + 4271u);
                    const std::shared_ptr<const TerrainWorldMap> nmap = cfg.normalMap;
                    cfg.macroMap = worldMap("macro map", "terrain-macro-map-v7", cSize, key, [&] {
                        return bakeTerrainWorldMap(4, [&](double x, double z, uint8_t* out) {
                            const TerrainMapSample ms = maps->at(x, z);
                            auto b = [](double v) { return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)); };
                            out[0] = b(0.5 + 0.5 * ms.convex);
                            out[1] = b(ms.wet);
                            const double y = rock ? pc->height(x, z) : 0.0;
                            out[2] = b(rock ? rock->tone(x, z, y) : 0.5);
                            double stain = 0.0;
                            const Vec3 nrm = nmap->normalAt(x, z);
                            const double steep = std::clamp((1.0 - nrm.y - 0.25) / 0.25, 0.0, 1.0);   // ~40..60 deg
                            if (steep > 0.0) {
                                const double hl = std::hypot(nrm.x, nrm.z);
                                const double ux = -nrm.x / std::max(hl, 1e-6), uz = -nrm.z / std::max(hl, 1e-6);   // up the fall line
                                for (int k = 1; k <= 8; ++k) {
                                    const double d = 3.0 * k;
                                    const double cv = maps->at(x + ux * d, z + uz * d).convex;
                                    stain = std::max(stain, std::clamp(cv * 2.5, 0.0, 1.0) * (1.0 - d / 30.0));
                                }
                                const double across = x * uz - z * ux;   // along the contour
                                const double streak = std::clamp(0.5 + 1.4 * stainNoise.fbm2(across / 2.5, y / 40.0, 3), 0.0, 1.0);
                                stain *= steep * streak;
                            }
                            stain = std::max(stain, std::clamp(-ms.convex * 1.5, 0.0, 1.0) * 0.5);   // the creases
                            out[3] = b(stain);
                        }, -cfg.worldHalf, -cfg.worldHalf, extent, cSize);
                    });
                }
            }
        }
        const CdlodGeometry g = bakedCdlodGeometry(cfg.worldHalf);
        cfg.worldHalf = static_cast<float>(g.worldHalf);
        cfg.numLods = g.numLods;
        cfg.gridRes = g.gridRes;
        cfg.baked = pyr;
        int perLevel[24] = {};
        for (const auto& kv : pyr->tiles) ++perLevel[std::clamp(kv.first.level, 0, 23)];
        std::string lv;
        for (int l = 0; l < spec.levels; ++l) lv += " L" + std::to_string(l) + ":" + std::to_string(perLevel[l]);
        LOG_INFO << "[terrain] baked ground: " << pyr->tiles.size() << " tiles (" << pyr->sampleBytes() / 1048576
                 << " MB),"<< lv << "; " << spec.cell0 << " m finest, " << spec.extent() << " m square, "
                 << (hit ? "read from " : (useCache ? "built and cached as " : "built (no cache) "))
                 << (useCache ? cachePath : std::string()) << " in "
                 << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
    }
    Entity e = world.create();
    world.add<TerrainLodConfig>(e, cfg);
}

static void loadTerrain(const TerrainParams& p, const Noise& noise, const json& t,
                        World& world, AssetManager& assets, uint64_t groundKey = 0, Renderer* renderer = nullptr) {
    bool wantCdlod = t.contains("cdlod") &&
                     (t["cdlod"].is_object() ||
                      (t["cdlod"].is_boolean() && t["cdlod"].get<bool>()));
    if (wantCdlod) {
        loadCdlodTerrain(p, t, world, groundKey, renderer);
        return;
    }
    if (t.contains("chunks") && t["chunks"].get<int>() > 0) {
        loadChunkedTerrain(p, noise, t, world, assets, renderer);
        return;
    }
    Entity e = world.create();
    Transform tr;   // generated directly in world space
    world.add<Transform>(e, tr);
    world.add<PrevTransform>(e, PrevTransform{tr});

    // (a weathered ground, when the level has one, is already on p.erodedBase: generateTerrain samples it)
    RenderMesh terrainMesh = generateTerrain(p, noise);

    // Static collision from the same geometry, so the player walks on the
    // terrain instead of falling through (PhysicsSystem makes one static mesh
    // body). Inert when physics is disabled.
    MeshCollider mc;
    mc.append(terrainMesh);
    mc.surface = ColliderSurface::Terrain;
    world.add<MeshCollider>(e, mc);

    Renderable r;
    r.mesh = assets.acquireMesh(terrainMesh, "terrain");
    if (t.contains("material")) {
        applyMaterial(t["material"], r.material);
    } else {
        r.material.albedo = Vec3(0.42, 0.5, 0.32);   // muted green-brown default
        r.material.roughness = 0.95f;
    }
    if (r.material.surface() == RenderMaterial::Surface::None)
        r.material.setSurface(RenderMaterial::Surface::TerrainGround);   // ground micro-relief
    applyGroundLayers(r.material, p, renderer);
    world.add<Renderable>(e, r);

    // Distant LOD rings extend the terrain to the horizon (mountains/hills) at a
    // fraction of the triangle cost. Render-only (no collider — you never reach
    // them); regenerated runtime objects, no SourceSpec.
    int lodRings = t.value("lodRings", 0);
    if (lodRings > 0) {
        int lodCells = t.value("lodCells", 40);
        std::vector<RenderMesh> rings = generateTerrainLOD(p, noise, lodRings, lodCells);
        for (std::size_t i = 0; i < rings.size(); i++) {
            Entity re = world.create();
            world.add<Transform>(re, Transform{});
            world.add<PrevTransform>(re, PrevTransform{Transform{}});
            Renderable rr;
            rr.mesh = assets.acquireMesh(rings[i], "terrain_lod" + std::to_string(i));
            rr.material = r.material;
            world.add<Renderable>(re, rr);
        }
    }
}

// Vegetation: generate a few "species" meshes (L-system trees, noise rocks)
// once, then scatter them across the terrain as individual entities sharing
// each species' GPU mesh (AssetManager dedup). Per-entity rendering for now —
// instancing (the thousands-scale path) comes later. Carries no SourceSpec, so
// these are regenerated runtime objects, not document entities.
// FORESTS (procgen/forest.h, ADR-0129): the level's "forest" block. Real trees (real_tree.h) as
// instanced models near the camera, grouped per near cell; far, every tree is an impostor (two
// crossed side cards and a top card on one atlas), merged into one mesh per far cell; the two
// crossfade per pixel over [near - nearFade, near] (FLAG_LOD_BAND). Kept off the roads, the city's
// graded ground and the water, exactly as the scatter is.
// A RECIPE TREE'S LEVELS AS DRAWABLE PARTS (tree_lods.h; the forest's near trees and the city's street trees): each
// level's bark and leaves, banded to fade in and out at its own distances -- the last out over [lastOut0, lastOut1]
// and drawn to lastDrawM -- the bark in `wood` (its trunk zone's bark crossfading), the leaves in their level's atlas,
// uploaded once a species by foliage mode (`leafTex`)
struct RecipeTreePart { MeshHandle mesh; RenderMaterial mat; double drawM = 0, minM = 0; };
// THE SHADOW PAIR (ADR-0584): every level is the near half of its tree's shadow pair, and the far half -- what casts
// for the whole tree in the widest cascade -- is its last (lightest) level; or, with `impostorCasts`, the forest's
// impostor cards (flagged where they are made), and then the last level is a near half too
static std::vector<RecipeTreePart> recipeTreeParts(const std::vector<RecipeTreeLevel>& levels, const std::string& key,
                                                   const RenderMaterial& wood, const RenderMaterial& leafBase,
                                                   std::map<int, std::pair<TextureHandle, TextureHandle>>& leafTex,
                                                   double lastOut0, double lastOut1, double lastDrawM, Renderer& renderer,
                                                   AssetManager& assets, bool impostorCasts) {
    auto uploadTex = [&](const TextureData& td) -> TextureHandle {
        if (td.pixels.empty()) return TextureHandle{};
        return renderer.uploadTexture(td.width, td.height, td.channels, td.pixels.data());
    };
    std::vector<RecipeTreePart> parts;
    for (std::size_t li = 0; li < levels.size(); ++li) {
        const RecipeTreeLevel& L = levels[li];
        const bool last = li + 1 == levels.size();
        auto band = [&](RenderMaterial& m) {
            m.flags |= RenderMaterial::FLAG_LOD_BAND;
            m.flags |= last && !impostorCasts ? RenderMaterial::FLAG_SHADOW_FAR_HALF : RenderMaterial::FLAG_SHADOW_NEAR_HALF;
            m.lodIn0 = L.in0; m.lodIn1 = L.in1;
            m.lodOut0 = last ? static_cast<float>(lastOut0) : L.out0;
            m.lodOut1 = last ? static_cast<float>(lastOut1) : L.out1;
        };
        const double drawM = last ? lastDrawM : L.maxDistance;
        RecipeTreePart bark;
        bark.mat = wood;
        if (L.tree.barkBlend) bark.mat.flags |= RenderMaterial::FLAG_UV_BLEND;   // (a trunk zone's bark crossfades)
        band(bark.mat);
        bark.mesh = assets.acquireMesh(L.tree.branches, key + ":" + std::to_string(li) + ":bark");
        bark.drawM = drawM;
        bark.minM = L.minDistance;
        parts.push_back(bark);
        if (!L.tree.leaves.vertices.empty()) {
            auto it = leafTex.find(L.tree.foliage);
            if (it == leafTex.end())
                it = leafTex.emplace(L.tree.foliage, std::make_pair(uploadTex(L.atlas.albedo), uploadTex(L.atlas.normal))).first;
            RecipeTreePart leaf;
            leaf.mat = leafBase;
            leaf.mat.roughness = 0.7f;
            leaf.mat.albedoMap = it->second.first;
            leaf.mat.normalMap = it->second.second;
            leaf.mat.flags |= RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_FOLIAGE;
            if (L.tree.foliage >= 1) leaf.mat.flags |= RenderMaterial::FLAG_TWO_SIDED;
            band(leaf.mat);
            leaf.mesh = assets.acquireMesh(L.tree.leaves, key + ":" + std::to_string(li) + ":leaves");
            leaf.drawM = drawM;
            leaf.minM = L.minDistance;
            parts.push_back(leaf);
        }
    }
    return parts;
}

#ifdef RT_ENABLE_SCRIPTING
// THE CITY'S RECIPE TREES (the street trees and the parks' and yards', on every level since ADR-0670; Glenn, 2026-10-18:
// "everything needs to be in proportion"): a recipe at an age grown from each of `seeds` at the city's bands (hero to
// 24 m, mid to 60, light to 130, the last level out to `drawTo`), kept in the tree cache, as drawable parts and the
// tree's height. Empty: no such recipe.
// With `impostors` (the lot trees, ADR-0586): the far half of each tree's shadow pair is the forest's crossed impostor
// cards (appendImpostorShadow), not its light level -- the kit's `slot` in the variants' many-view pictures
// (bakeImpostorViews, the forest's builder), kept in the tree cache beside the levels under the same key, worn by
// `shadowMat`; the caller lays the cards per cell.
struct CityRecipeKit {
    std::vector<RecipeTreePart> parts;
    double height = 9.0;
    engine::TreeReach reach;   // how far it grows each way (tree_room.h)
    double trunkRadius = 0.1;  // at a walker's height: its collider's
    bool impostor = false;
    ImpostorSlot slot;
    RenderMaterial shadowMat;
};
static std::vector<CityRecipeKit> cityRecipeKits(const std::string& recipe, const std::string& age,
                                                 const std::vector<uint32_t>& seeds, const std::string& label, double drawTo,
                                                 Renderer& renderer, AssetManager& assets, bool* fromCache = nullptr,
                                                 bool impostors = false) {
    std::vector<CityRecipeKit> kits;
    std::string path;
    const TreeRecipeBook& book = shippedTreeRecipes(&path);
    const TreeRecipe* found = book.find(recipe);
    if (!found) return kits;
    const TreeRecipe rr = agedRecipe(*found, age);
    RecipeLodBands bands;
    bands.hero0 = 18; bands.hero1 = 24; bands.mid0 = 50; bands.mid1 = 60; bands.light0 = 110; bands.light1 = 130;
    const uint64_t ckey = recipeSpeciesKey(path, recipe, "city|" + age, seeds, bands);
    std::vector<std::vector<RecipeTreeLevel>> levels;
    const bool hit = loadRecipeSpecies(ckey, levels) && levels.size() == seeds.size();
    if (!hit) {
        levels.clear();
        BranchCardSet cards;
        for (uint32_t sd : seeds) levels.push_back(growRecipeLevels(rr, sd, {}, bands, true, &cards));
        if (ckey) saveRecipeSpecies(ckey, levels);
    }
    if (fromCache) *fromCache = hit;
    RenderMaterial wood;
    wood.albedo = Vec3(1, 1, 1);
    wood.roughness = 1.0f;
    BarkKind bk;
    TextureData barkAlbedo;
    if (barkKindFromName(rr.bark, bk)) {
        const BarkTextures bt = barkTextures(bk, 1u);
        barkAlbedo = bt.albedo;
        wood.albedoMap = renderer.uploadTexture(bt.albedo.width, bt.albedo.height, bt.albedo.channels, bt.albedo.pixels.data());
        wood.normalMap = renderer.uploadTexture(bt.normal.width, bt.normal.height, bt.normal.channels, bt.normal.pixels.data());
    }
    RenderMaterial leafBase;
    leafBase.albedo = Vec3(1, 1, 1);
    std::map<int, std::pair<TextureHandle, TextureHandle>> leafTex;
    // THE IMPOSTORS' PICTURES (ADR-0586): from the tree cache, or baked by the forest's builder and kept there
    std::vector<ImpostorSlot> slots;
    RenderMaterial shadowMat;
    if (impostors) {
        constexpr int kCellW = 80, kCellH = 160;   // (the forest's view cells)
        constexpr double kColour = 3.0;            // (the forest's colour scale: the shadow reads only the alpha)
        ImpostorViewAtlas views;
        if (!loadImpostorPictures(ckey, kCellW, kCellH, kColour, views, slots) || slots.size() != levels.size()) {
            std::vector<RealTree> trees;
            trees.reserve(levels.size());
            for (const auto& lv : levels) trees.push_back(impostorTreeOf(lv.back().tree));
            std::vector<const RealTree*> tp;
            std::vector<const TextureData*> fol, bark;
            for (std::size_t v = 0; v < levels.size(); ++v) {
                tp.push_back(&trees[v]);
                fol.push_back(&levels[v].back().atlas.albedo);
                bark.push_back(barkAlbedo.pixels.empty() ? nullptr : &barkAlbedo);
            }
            views = bakeImpostorViews(tp, fol, bark, kCellW, kCellH, kColour, slots);
            if (ckey) saveImpostorPictures(ckey, kCellW, kCellH, kColour, views, slots);
        }
        shadowMat.albedo = Vec3(1, 1, 1);
        shadowMat.roughness = 0.95f;
        shadowMat.albedoMap = renderer.uploadTexture(views.width, views.height, 4, views.colour.data());
        // the far half of the shadow pair (ADR-0584): fading in where the light level fades out, and in the widest
        // cascade casting for every tree, near ones too
        shadowMat.flags = RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_TWO_SIDED | RenderMaterial::FLAG_LOD_BAND |
                          RenderMaterial::FLAG_SHADOW_ONLY | RenderMaterial::FLAG_SHADOW_FAR_HALF;
        shadowMat.lodIn0 = static_cast<float>(drawTo - 40.0);
        shadowMat.lodIn1 = static_cast<float>(drawTo);
        shadowMat.lodOut0 = static_cast<float>(drawTo);
        shadowMat.lodOut1 = static_cast<float>(drawTo + 10.0);
    }
    for (std::size_t v = 0; v < levels.size(); ++v) {
        CityRecipeKit k;
        k.parts = recipeTreeParts(levels[v], label + ":" + std::to_string(v), wood, leafBase, leafTex, drawTo - 40.0, drawTo,
                                  drawTo + 10.0, renderer, assets, /*impostorCasts=*/impostors);
        if (impostors) {
            k.impostor = true;
            k.slot = slots[v];
            k.shadowMat = shadowMat;
        }
        k.height = 0.0;
        for (const RenderMesh* mm : {&levels[v].front().tree.branches, &levels[v].front().tree.leaves})
            for (const Vertex& vx : mm->vertices) k.height = std::max(k.height, static_cast<double>(vx.position.y));
        for (const Vertex& vx : levels[v].front().tree.branches.vertices)
            if (vx.position.y > 0.6 && vx.position.y < 1.4)
                k.trunkRadius = std::max(k.trunkRadius, static_cast<double>(std::hypot(vx.position.x, vx.position.z)));
        for (const RecipeTreeLevel& lv : levels[v]) {
            k.reach.add(lv.tree.branches);
            k.reach.add(lv.tree.leaves);
        }
        kits.push_back(std::move(k));
    }
    return kits;
}
#endif

// A BEACH TOWN'S SAND (and the town behind it): a coarse mask, `reach` m round each of the level's line hubs (a beach
// town's seafront) -- where the wild ground's scatter keeps off: the forest's trees and rocks, the stones clutter.
// Glenn: "people actually hanging out on the beach" -- a town's beach is sand to lie on, not a boulder field.
struct TownBeachMask {
    double x0 = 0, z0 = 0, cell = 10.0;
    int nx = 0, nz = 0;
    std::vector<char> on;
    bool covers(double x, double z) const {
        const int i = static_cast<int>(std::floor((x - x0) / cell)), j = static_cast<int>(std::floor((z - z0) / cell));
        return i >= 0 && j >= 0 && i < nx && j < nz && on[static_cast<std::size_t>(j) * nx + i];
    }
};
static std::shared_ptr<const TownBeachMask> townBeachMask(const json& root, double reach = 400.0) {
    std::vector<std::vector<engine::Vec2>> lines;
    if (root.contains("citysim") && root["citysim"].contains("districts") && root["citysim"]["districts"].contains("hubs"))
        for (const auto& hj : root["citysim"]["districts"]["hubs"])
            if (hj.contains("line") && hj["line"].is_array() && hj["line"].size() >= 2) {
                std::vector<engine::Vec2> L;
                for (const auto& q : hj["line"]) L.push_back(engine::Vec2(q[0].get<double>(), q[1].get<double>()));
                lines.push_back(std::move(L));
            }
    if (lines.empty()) return nullptr;
    auto m = std::make_shared<TownBeachMask>();
    double x1 = -1e30, z1 = -1e30;
    m->x0 = m->z0 = 1e30;
    for (const auto& L : lines)
        for (const engine::Vec2& v : L) { m->x0 = std::min(m->x0, (double)v.x - reach); m->z0 = std::min(m->z0, (double)v.y - reach); x1 = std::max(x1, (double)v.x + reach); z1 = std::max(z1, (double)v.y + reach); }
    m->nx = static_cast<int>(std::ceil((x1 - m->x0) / m->cell)) + 1;
    m->nz = static_cast<int>(std::ceil((z1 - m->z0) / m->cell)) + 1;
    m->on.assign(static_cast<std::size_t>(m->nx) * m->nz, 0);
    const int r = static_cast<int>(std::ceil(reach / m->cell));
    for (const auto& L : lines)
        for (std::size_t k = 0; k + 1 < L.size(); ++k) {
            const engine::Vec2 a = L[k], ab = L[k + 1] - L[k];
            const int ci = static_cast<int>((a.x - m->x0) / m->cell), cj = static_cast<int>((a.y - m->z0) / m->cell);
            const int extra = static_cast<int>(std::ceil(ab.length() / m->cell));
            for (int j = std::max(0, cj - r - extra); j <= std::min(m->nz - 1, cj + r + extra); ++j)
                for (int i = std::max(0, ci - r - extra); i <= std::min(m->nx - 1, ci + r + extra); ++i) {
                    const engine::Vec2 q(m->x0 + (i + 0.5) * m->cell, m->z0 + (j + 0.5) * m->cell);
                    const double t = std::clamp(engine::dot(q - a, ab) / std::max(1e-12, engine::dot(ab, ab)), 0.0, 1.0);
                    if ((a + ab * t - q).length() < reach) m->on[static_cast<std::size_t>(j) * m->nx + i] = 1;
                }
        }
    return m;
}

// `townBeaches` (townBeachMask): a beach town's sand and streets, where the forest and its rocks keep off
static void loadForest(const json& fj, const TerrainParams& terrain, const Noise& terrainNoise, World& world,
                       Renderer& renderer, AssetManager& assets, double placeDilate,
                       std::function<double(double, double)> drawnGround,
                       const std::vector<engine::Poly2>* sealedLots = nullptr,
                       const TownBeachMask* townBeaches = nullptr) {
    RT_PROFILE_ZONE_NAMED("loadForest");
    const auto t0 = std::chrono::steady_clock::now();
    const ForestParams fp = forestFromJson(fj);
    if (fp.species.empty()) return;
    auto groundAt = [&](double x, double z) {
        return drawnGround ? drawnGround(x, z) : terrainHeight(terrain, terrainNoise, x, z, placeDilate);
    };
    // THE VARIANTS: species-major, `vps` slots a species
    int vps = 1;
    for (const ForestSpecies& s : fp.species) vps = std::max(vps, s.variants);
    const int nVar = static_cast<int>(fp.species.size()) * vps;
    // a variant's near parts: its bark and leaves, or a recipe tree's levels' (tree_lods.h), each an instanced draw
    // `shade`: the impostor's colour scale -- a recipe tree's crown is darkened inside by real shadows, which the
    // impostor's picture (rasterised unlit, then lit as one card) never had
    struct Var { std::vector<RecipeTreePart> parts; int species = -1; ImpostorSlot slot; RealTree tree; double shade = 1.0; };
    std::vector<Var> vars(nVar);
    std::vector<TextureHandle> folTex(fp.species.size());
    std::vector<TextureData> folData(fp.species.size());
    std::vector<TextureData> barkData(fp.species.size());   // (a recipe's bark map, for its impostors' trunks)
    // THE NEAR MATERIALS: fading out over the band into the impostors
    RenderMaterial barkMat;
    barkMat.albedo = Vec3(1, 1, 1);
    barkMat.roughness = 0.92f; barkMat.metallic = 0.0f; barkMat.opacity = 1.0f;
    barkMat.flags = RenderMaterial::FLAG_LOD_BAND;
    barkMat.lodOut0 = static_cast<float>(fp.nearM - fp.nearFadeM);
    barkMat.lodOut1 = static_cast<float>(fp.nearM);
    auto uploadTex = [&](const TextureData& td) -> TextureHandle {
        if (td.pixels.empty()) return TextureHandle{};
        return renderer.uploadTexture(td.width, td.height, td.channels, td.pixels.data());
    };
    for (std::size_t s = 0; s < fp.species.size(); ++s) {
        const ForestSpecies& fs = fp.species[s];
        if (!fs.recipe.empty()) {
#ifdef RT_ENABLE_SCRIPTING
            // A RECIPE SPECIES: every variant grown at its levels, the last (the light tree) the impostor's picture
            std::string path;
            const TreeRecipeBook& book = shippedTreeRecipes(&path);
            if (!path.empty() && std::find(g_loadedScriptFiles.begin(), g_loadedScriptFiles.end(), path) == g_loadedScriptFiles.end())
                g_loadedScriptFiles.push_back(path);
            const TreeRecipe* found = book.find(fs.recipe);
            if (!found) {
                LOG_WARN << "[forest] no recipe '" << fs.recipe << "' in tree_recipes.lua";
                continue;
            }
            // (its age -- or each variant its own, dealt out by the mix's weights, the largest share first -- and its form)
            std::vector<std::string> variantAges(static_cast<std::size_t>(fs.variants), fs.age);
            // (a species grown both ways, forest.h formByDensity: its ages dealt over each half alike)
            const int dealN = fs.formByDensity ? std::max(1, fs.variants / 2) : fs.variants;
            if (!fs.ageMix.empty()) {
                double sum = 0.0;
                for (const auto& [a, w] : fs.ageMix) sum += std::max(0.0, w);
                std::vector<std::pair<double, std::size_t>> rem;
                std::vector<int> count(fs.ageMix.size(), 0);
                int dealt = 0;
                for (std::size_t k = 0; k < fs.ageMix.size() && sum > 0.0; ++k) {
                    const double share = dealN * std::max(0.0, fs.ageMix[k].second) / sum;
                    count[k] = static_cast<int>(share);
                    dealt += count[k];
                    rem.emplace_back(share - count[k], k);
                }
                std::stable_sort(rem.begin(), rem.end(), [](const auto& x, const auto& y) { return x.first > y.first; });
                for (std::size_t q = 0; dealt < dealN && q < rem.size(); ++q, ++dealt) count[rem[q].second]++;
                std::size_t v = 0;
                for (std::size_t k = 0; k < fs.ageMix.size(); ++k)
                    for (int c = 0; c < count[k] && v < static_cast<std::size_t>(dealN); ++c) variantAges[v++] = fs.ageMix[k].first;
                for (std::size_t w = static_cast<std::size_t>(dealN); w < variantAges.size(); ++w)
                    variantAges[w] = variantAges[w % static_cast<std::size_t>(dealN)];
            }
            std::vector<std::string> variantForms(variantAges.size(), fs.form);
            if (fs.formByDensity)
                for (int v = 0; v < dealN && v < fs.variants; ++v) variantForms[static_cast<std::size_t>(v)].clear();   // (open-grown)
            std::vector<TreeRecipe> variantRecipes;
            for (std::size_t v = 0; v < variantAges.size(); ++v)
                variantRecipes.push_back(formedRecipe(agedRecipe(*found, variantAges[v]), variantForms[v]));
            const TreeRecipe* r = &variantRecipes.front();
            // its levels' distances: a tree's the forest's; a bush's within its own shorter reach
            const double reach = fs.understory && fp.understoryM > 0 ? fp.understoryM : fp.nearM;
            const double reachFade = fs.understory && fp.understoryM > 0 ? 10.0 : fp.nearFadeM;
            RecipeLodBands bands;
            bands.hero0 = fp.heroM - fp.heroFadeM; bands.hero1 = fp.heroM;
            bands.mid0 = fp.midM - fp.midFadeM; bands.mid1 = fp.midM;
            if (fp.lightM > 0) { bands.light0 = fp.lightM - fp.lightFadeM; bands.light1 = fp.lightM; }
            if (fs.understory) {
                bands.light0 = bands.light1 = 0;   // (a bush's leaves are small: each level nearer)
                bands.hero0 = 0.15 * reach; bands.hero1 = 0.22 * reach;
                bands.mid0 = 0.40 * reach; bands.mid1 = 0.50 * reach;
            }
            RenderMaterial wood = barkMat;
            wood.roughness = 1.0f;
            BarkKind kind;
            if (barkKindFromName(r->bark, kind)) {
                const BarkTextures bt = barkTextures(kind, 1u);
                wood.albedoMap = uploadTex(bt.albedo);
                wood.normalMap = uploadTex(bt.normal);
                barkData[s] = bt.albedo;
            }
            std::map<int, std::pair<TextureHandle, TextureHandle>> leafTex;   // by foliage mode: one atlas a species
            BranchCardSet branchCards;   // (and one branch-card atlas: baked from the first variant, worn by all)
            // (the species' variants grown once and kept, procgen/tree_cache.h: read back if this recipe, age, seeds and
            // bands were grown before by this build, else grown here and written for the next load)
            std::vector<uint32_t> seeds;
            for (int v = 0; v < fs.variants; ++v) seeds.push_back(fp.seed * 977u + static_cast<uint32_t>(s * 131 + v * 17));
            std::string agesKey;
            for (std::size_t v = 0; v < variantAges.size(); ++v) agesKey += "|" + variantForms[v] + ":" + variantAges[v];
            const uint64_t cacheKey = recipeSpeciesKey(path, fs.recipe, agesKey, seeds, bands);
            std::vector<std::vector<RecipeTreeLevel>> cached, grown;
            const bool hit = loadRecipeSpecies(cacheKey, cached) && cached.size() == seeds.size();
            for (int v = 0; v < fs.variants; ++v) {
                Var& var = vars[s * vps + v];
                var.species = static_cast<int>(s);
                var.shade = 0.6;
                const uint32_t seed = seeds[static_cast<std::size_t>(v)];
                std::vector<RecipeTreeLevel> levels =
                    hit ? std::move(cached[static_cast<std::size_t>(v)])
                        : growRecipeLevels(variantRecipes[static_cast<std::size_t>(v)], seed, {}, bands, true, &branchCards);
                if (!hit && cacheKey) grown.push_back(levels);
                const std::string key = "forest:recipe:" + fs.recipe + ":" + std::to_string(fp.seed) + ":" + std::to_string(v);
                // (a forest tree's impostor casts for it in the widest cascade; a bush has none: its light level does)
                var.parts = recipeTreeParts(levels, key, wood, barkMat, leafTex, reach - reachFade, reach, reach + 10.0,
                                            renderer, assets, /*impostorCasts=*/!fs.understory);
                var.tree = impostorTreeOf(levels.back().tree);   // (the impostor's tree: the light level)
                if (folData[s].pixels.empty()) folData[s] = levels.back().atlas.albedo;
            }
            if (!hit && cacheKey && grown.size() == seeds.size()) saveRecipeSpecies(cacheKey, grown);
            LOG_INFO << "[forest] " << fs.recipe << " (" << agesKey << ")" << ": " << fs.variants
                     << " variants " << (hit ? "from the tree cache" : cacheKey ? "grown, cached" : "grown");
#endif
            continue;
        }
        folData[s] = realFoliageTexture(fs.species, 512, fp.seed + static_cast<uint32_t>(s) * 101u);
        folTex[s] = renderer.uploadTexture(folData[s].width, folData[s].height, folData[s].channels, folData[s].pixels.data());
        RenderMaterial leafMat = barkMat;
        leafMat.roughness = 0.85f;
        leafMat.flags |= RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_TWO_SIDED | RenderMaterial::FLAG_WIND;
        leafMat.albedoMap = folTex[s];
        for (int v = 0; v < fs.variants; ++v) {
            Var& var = vars[s * vps + v];
            var.species = static_cast<int>(s);
            var.tree = realTree(fs.species, fp.seed * 977u + static_cast<uint32_t>(s * 131 + v * 17), 0.0);
            const std::string key = std::string("forest:") + realSpeciesName(fs.species) + ":" + std::to_string(fp.seed) + ":" + std::to_string(v);
            var.parts.push_back({assets.acquireMesh(var.tree.bark, key + ":bark"), barkMat, fp.nearM + 10.0});
            var.parts.push_back({assets.acquireMesh(var.tree.foliage, key + ":leaves"), leafMat, fp.nearM + 10.0});
        }
    }
    // THE FOREST'S PICTURES FROM THE TREE CACHE (ADR-0670): both atlases below were drawn on the CPU at every load, the
    // trees themselves read back from the cache -- ~0.27 s a variant, the larger part of a small forest's load. Kept
    // beside the trees (tree_cache.h, as the city's recipe trees keep theirs, ADR-0586), keyed by everything that draws
    // them: the forest block, the recipe file, the variant count, the switches that change them, the engine's build.
    std::string recipeFileForKey;
    shippedTreeRecipes(&recipeFileForKey);
    const char* normalsEnv = std::getenv("RT_IMPOSTOR_NORMALS");
    const uint64_t picturesKey =
        recipeSpeciesKey(recipeFileForKey, "forest-pictures", fj.dump() + "|normals:" + (normalsEnv ? normalsEnv : ""),
                         {static_cast<uint32_t>(nVar)}, RecipeLodBands());
    // THE IMPOSTOR ATLAS: a block per variant, two side pictures (the second the tree turned a quarter, for the
    // crossed card) over the top picture; kAtlasCols blocks a row, so no side passes the 8192 px every GPU takes (one
    // row of them did past 128 variants: 16896 px, over Apple's 16384)
    constexpr int kAtlasCols = 64;
    const int cw = 128, sh = 256, th = 128, colourScale = 3;
    const int blockH = 2 * sh + th;
    const int aw = cw * std::clamp(nVar, 1, kAtlasCols), ah = blockH * std::max(1, (nVar + kAtlasCols - 1) / kAtlasCols);
    // the tree turned 90 deg about +y, (x, z) -> (z, -x): its side picture is the view the crossed card faces
    auto turned = [](const RealTree& t) {
        RealTree r = t;
        for (RenderMesh* m : {&r.bark, &r.foliage})
            for (Vertex& v : m->vertices) {
                v.position = Vec3(v.position.z, v.position.y, -v.position.x);
                v.normal = Vec3(v.normal.z, v.normal.y, -v.normal.x);
                v.tangent = Vec3(v.tangent.z, v.tangent.y, -v.tangent.x);
            }
        return r;
    };
    std::vector<uint8_t> atlas(static_cast<std::size_t>(aw) * ah * 4, 0);
    std::vector<uint8_t> normalAtlas(static_cast<std::size_t>(aw) * ah * 4, 0);   // #93: the crowns' normals
    for (std::size_t q = 0; q < normalAtlas.size(); q += 4) { normalAtlas[q] = 128; normalAtlas[q + 1] = 128; normalAtlas[q + 2] = 255; normalAtlas[q + 3] = 255; }
    const char* normalsMode = std::getenv("RT_IMPOSTOR_NORMALS");   // 0: none (A/B), side: the side cards only
    ImpostorViewAtlas crossedKept;
    std::vector<ImpostorSlot> crossedSlots;
    const bool crossedHit = loadImpostorPictures(picturesKey, cw, sh, colourScale, crossedKept, crossedSlots) &&
                            crossedSlots.size() == static_cast<std::size_t>(nVar) && crossedKept.width == aw && crossedKept.height == ah;
    if (crossedHit) {
        atlas = std::move(crossedKept.colour);
        normalAtlas = std::move(crossedKept.normal);
        for (int i = 0; i < nVar; ++i) vars[i].slot = crossedSlots[static_cast<std::size_t>(i)];
    }
    for (int i = 0; i < nVar && !crossedHit; ++i) {
        Var& var = vars[i];
        if (var.species < 0) continue;
        const int bx = (i % kAtlasCols) * cw, by = (i / kAtlasCols) * blockH;
        const std::size_t at = (static_cast<std::size_t>(by) * aw + bx) * 4;
        uint8_t* col = atlas.data() + at;
        uint8_t* nrm = normalAtlas.data() + at;
        renderImpostor(var.tree, folData[var.species], false, cw, sh, colourScale, col, aw * 4, nrm);
        const std::size_t row2 = static_cast<std::size_t>(sh) * aw * 4, rowTop = static_cast<std::size_t>(2 * sh) * aw * 4;
        renderImpostor(turned(var.tree), folData[var.species], false, cw, sh, colourScale, col + row2, aw * 4, nrm + row2);
        const bool topNormals = !(normalsMode && std::string(normalsMode) == "side");
        renderImpostor(var.tree, folData[var.species], true, cw, th, colourScale, col + rowTop, aw * 4,
                       topNormals ? nrm + rowTop : nullptr);
        ImpostorSlot& sl = var.slot;
        const double half = var.tree.crownRadius * 1.18 + 0.5;   // renderImpostor's framing
        sl.halfW = half;
        sl.height = var.tree.height * 1.03;
        sl.crownBase = var.tree.crownBase;
        const double eps = 0.5;
        sl.u0 = (bx + eps) / aw; sl.u1 = (bx + cw - eps) / aw;
        sl.v0 = (by + eps) / ah; sl.v1 = (by + sh - eps) / ah;
        sl.sv0 = (by + sh + eps) / ah; sl.sv1 = (by + 2 * sh - eps) / ah;
        sl.tu0 = sl.u0; sl.tu1 = sl.u1;
        sl.tv0 = (by + 2 * sh + eps) / ah; sl.tv1 = (by + blockH - eps) / ah;
    }
    if (!crossedHit && picturesKey) {
        ImpostorViewAtlas keep{aw, ah, atlas, normalAtlas};
        std::vector<ImpostorSlot> slots;
        for (int i = 0; i < nVar; ++i) slots.push_back(vars[i].slot);
        saveImpostorPictures(picturesKey, cw, sh, colourScale, keep, slots);
    }
    TextureHandle atlasTex = renderer.uploadTexture(aw, ah, 4, atlas.data());
    TextureHandle normalAtlasTex = renderer.uploadTexture(aw, ah, 4, normalAtlas.data());
    // MANY-VIEW IMPOSTORS (Glenn, 2026-10-18: "So can we make multi angle imposter cards"; forest.h): each variant
    // seen from kImpostorAzimuths round it at kImpostorElevations, a block of cells a variant, the blocks in a grid;
    // RT_IMPOSTOR_VIEWS=0 for the crossed cards above (the A/B)
    // ...and where the renderer cannot draw them: their card is data to any other shader (a red and yellow smear)
    const bool impViews = renderer.supportsImpostorViews() && !(std::getenv("RT_IMPOSTOR_VIEWS") && std::string(std::getenv("RT_IMPOSTOR_VIEWS")) == "0");
    if (impViews) {
        // (bakeImpostorViews, the one builder: the city's recipe trees bake theirs with it too, ADR-0586)
        std::vector<const RealTree*> viewTrees(nVar, nullptr);
        std::vector<const TextureData*> viewFol(nVar, nullptr), viewBark(nVar, nullptr);
        for (int i = 0; i < nVar; ++i) {
            const Var& var = vars[i];
            if (var.species < 0) continue;
            if (fp.species[static_cast<std::size_t>(var.species)].understory) continue;   // (bushes have no impostor)
            viewTrees[i] = &var.tree;
            viewFol[i] = &folData[var.species];
            viewBark[i] = &barkData[static_cast<std::size_t>(var.species)];
        }
        std::vector<ImpostorSlot> viewSlots;
        ImpostorViewAtlas views;   // (from the tree cache, under the pictures' key turned: ADR-0670)
        const uint64_t viewsKey = picturesKey ? (picturesKey ^ 0x9e3779b97f4a7c15ull) : 0;
        if (!loadImpostorPictures(viewsKey, 80, 160, colourScale, views, viewSlots) || viewSlots.size() != viewTrees.size()) {
            views = bakeImpostorViews(viewTrees, viewFol, viewBark, 80, 160, colourScale, viewSlots);
            if (viewsKey) saveImpostorPictures(viewsKey, 80, 160, colourScale, views, viewSlots);
        }
        for (int i = 0; i < nVar; ++i) {
            if (!viewTrees[i]) continue;
            ImpostorSlot& sl = vars[i].slot;
            const ImpostorSlot& vs = viewSlots[static_cast<std::size_t>(i)];
            sl.centreY = vs.centreY; sl.Rb = vs.Rb; sl.Hh = vs.Hh;
            sl.vu0 = vs.vu0; sl.vv0 = vs.vv0; sl.cellU = vs.cellU; sl.cellV = vs.cellV;
        }
        const int vw = views.width, vh = views.height;
        const std::vector<uint8_t>& vcol = views.colour;
        const std::vector<uint8_t>& vnrm = views.normal;
        if (const char* dump = std::getenv("RT_IMPOSTOR_DUMP")) {   // the views, over grey (a look at what the far trees wear)
            std::vector<uint8_t> rgb(static_cast<std::size_t>(vw) * vh * 3);
            for (std::size_t q = 0, n = static_cast<std::size_t>(vw) * vh; q < n; ++q) {
                const double a = vcol[q * 4 + 3] / 255.0;
                for (int k = 0; k < 3; ++k)
                    rgb[q * 3 + k] = static_cast<uint8_t>(std::clamp(vcol[q * 4 + k] / static_cast<double>(colourScale) * a + 110.0 * (1.0 - a), 0.0, 255.0));
            }
            stbi_write_png(dump, vw, vh, 3, rgb.data(), vw * 3);
        }
        atlasTex = renderer.uploadTexture(vw, vh, 4, vcol.data());
        normalAtlasTex = renderer.uploadTexture(vw, vh, 4, vnrm.data());
    }

    // WHERE: off the roads, the graded ground and the water
    FlattenGrid keepOut;
    if (!terrain.flatten.empty()) keepOut = buildFlattenGrid(terrain.flatten);
    std::vector<const RoadDeckField*> decks;
    world.each<engine::RoadDeck>([&](Entity, engine::RoadDeck& d) { if (!d.field.spines.empty()) decks.push_back(&d.field); });
    const engine::DrawnRoad drawnRoad = engine::gatherDrawnRoad(world, /*withHeights=*/true);   // (heights: what stands over a crown)
    const double margin = fj.value("clearMargin", 4.0);
    const TrailNetwork* trails = terrain.cover ? terrain.cover->params().trails.get() : nullptr;
    // ...and off the city lots' SEALED ground (a park's walks, a playground, a garden, a yard): the grass already
    // stays off it, the forest's trees grew through the playgrounds (the open lots, 2026-10-09)
    std::unordered_map<long long, std::vector<int>> sealedBins;
    constexpr double kSealBin = 32.0;
    auto sealKey = [](int i, int j) { return (static_cast<long long>(i) << 32) ^ static_cast<unsigned>(j); };
    if (sealedLots)
        for (std::size_t k = 0; k < sealedLots->size(); ++k) {
            const engine::Poly2& poly = (*sealedLots)[k];
            double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
            for (const engine::Vec2& v : poly) { x0 = std::min(x0, (double)v.x); x1 = std::max(x1, (double)v.x); z0 = std::min(z0, (double)v.y); z1 = std::max(z1, (double)v.y); }
            for (int j = static_cast<int>(std::floor((z0 - 2) / kSealBin)); j <= static_cast<int>(std::floor((z1 + 2) / kSealBin)); ++j)
                for (int i = static_cast<int>(std::floor((x0 - 2) / kSealBin)); i <= static_cast<int>(std::floor((x1 + 2) / kSealBin)); ++i)
                    sealedBins[sealKey(i, j)].push_back(static_cast<int>(k));
        }
    auto onSealedLot = [&](double x, double z) {
        if (sealedBins.empty()) return false;
        auto it = sealedBins.find(sealKey(static_cast<int>(std::floor(x / kSealBin)), static_cast<int>(std::floor(z / kSealBin))));
        if (it == sealedBins.end()) return false;
        for (int k : it->second) {
            const engine::Poly2& poly = (*sealedLots)[static_cast<std::size_t>(k)];
            if (engine::pointInPolygon(poly, engine::Vec2(x, z))) return true;
            for (std::size_t i = 0; i < poly.size(); ++i) {   // and a crown's width (1.5 m) off its edge
                const engine::Vec2 a = poly[i], b = poly[(i + 1) % poly.size()], ab = b - a;
                const double l2 = ab.x * ab.x + ab.y * ab.y;
                double s = l2 > 1e-12 ? ((x - a.x) * ab.x + (z - a.y) * ab.y) / l2 : 0;
                s = std::max(0.0, std::min(1.0, s));
                if (std::hypot(x - (a.x + ab.x * s), z - (a.y + ab.y * s)) < 1.5) return true;
            }
        }
        return false;
    };
    auto nearTownBeach = [&](double x, double z) { return townBeaches && townBeaches->covers(x, z); };
    auto exclude = [&](double x, double z) {
        if (terrain.hydro && terrain.hydro->isWet(x, z, 2.0)) return true;
        if (onSealedLot(x, z)) return true;
        if (nearTownBeach(x, z)) return true;
        if (trails && trails->distance(x, z, 3.0) < 2.5) return true;   // the trails stay open (ADR-0134)
        for (const RoadDeckField* d : decks) if (d->coversAny(x, z, margin)) return true;
        if (drawnRoad.near(x, z, margin)) return true;
        return !terrain.flatten.empty() && flattenCovers(keepOut, terrain.flatten, x, z, margin);
    };
    const GroundCover* cover = terrain.cover.get();
    const TerrainMaps* maps = cover ? cover->params().maps.get() : nullptr;
    std::vector<ForestTree> trees = placeForest(fp, terrain.size * 0.5, terrain.seaLevel, cover, maps, groundAt, exclude, vps);
    {   // ...AND CLEAR OF WHAT A CROWN WOULD REACH (Glenn, 2026-10-20: trees through the elevated platform and the trains):
        // the margin above is in plan only; a tree is its height and a crown 0.3 of it, and nothing drawn over it or a
        // train's room may be inside that (DrawnRoad::blocksTree, the street and lot trees' question too)
        const std::size_t before = trees.size();
        trees.erase(std::remove_if(trees.begin(), trees.end(), [&](const ForestTree& t) {
            const double h = vars[t.variant].tree.height * t.scale;
            return drawnRoad.blocksTree(t.pos.x, t.pos.z, t.pos.y, h, 0.3 * h);
        }), trees.end());
        if (trees.size() != before) LOG_INFO << "[forest] " << (before - trees.size()) << " trees left out under decks and in the trains' room";
    }
    {   // THE CENSUS (Glenn, 2026-10-19: "we don't plant a lot of spruces"): each species' share and its altitudes, and
        // with RT_FOREST_DUMP=path every tree as `x z alt species` (a map of what grows where)
        std::vector<std::vector<float>> alts(fp.species.size());
        std::FILE* dump = std::getenv("RT_FOREST_DUMP") ? std::fopen(std::getenv("RT_FOREST_DUMP"), "w") : nullptr;
        const double sea = terrain.seaLevel > -1e29 ? terrain.seaLevel : 0.0;
        for (const ForestTree& t : trees) {
            const int s = vars[t.variant].species;
            if (s < 0) continue;
            alts[static_cast<std::size_t>(s)].push_back(static_cast<float>(t.pos.y - sea));
            if (dump) std::fprintf(dump, "%.1f %.1f %.1f %d\n", t.pos.x, t.pos.z, t.pos.y - sea, s);
        }
        if (dump) std::fclose(dump);
        std::ostringstream os;
        for (std::size_t s = 0; s < alts.size(); ++s) {
            auto& a = alts[s];
            const ForestSpecies& fs = fp.species[s];
            os << " " << (fs.recipe.empty() ? realSpeciesName(fs.species) : fs.recipe.c_str());
            if (a.empty()) { os << " 0;"; continue; }
            std::sort(a.begin(), a.end());
            os << " " << a.size() << " (" << std::lround(100.0 * a.size() / std::max<std::size_t>(1, trees.size()))
               << "%, " << std::lround(a[a.size() / 10]) << "-" << std::lround(a[a.size() * 9 / 10]) << " m);";
        }
        LOG_INFO << "[forest] census:" << os.str();
        if (std::getenv("RT_FOREST_WHY")) {   // ...and per 100 m of altitude, each factor's mean over the land
            constexpr int kBands = 12;
            double sum[kBands][8] = {};
            const double half = terrain.size * 0.5;
            for (double z = -half; z < half; z += 50.0)
                for (double x = -half; x < half; x += 50.0) {
                    const double y = groundAt(x, z), alt = y - sea;
                    if (alt < 2.0) continue;
                    const double e = 1.5;
                    const double gx = (groundAt(x + e, z) - groundAt(x - e, z)) / (2 * e), gz = (groundAt(x, z + e) - groundAt(x, z - e)) / (2 * e);
                    const double slope = std::atan(std::sqrt(gx * gx + gz * gz)) * 180.0 / 3.14159265358979;
                    const ForestWhy w = forestWhy(fp, terrain.seaLevel, cover, maps, x, z, y, slope);
                    const int b = std::min(kBands - 1, static_cast<int>(alt / 100.0));
                    const double f[8] = {1, w.stand, w.soil, w.scree, w.treeline, w.slope, w.cover,
                                         w.stand * w.soil * w.scree * w.shore * w.treeline * w.slope * w.cover};
                    for (int k = 0; k < 8; ++k) sum[b][k] += f[k];
                }
            for (int b = 0; b < kBands; ++b)
                if (sum[b][0] > 0)
                    LOG_INFO << "[forest] why " << b * 100 << "-" << b * 100 + 100 << " m: land " << sum[b][0] * 0.0025 << " km2, stand "
                             << sum[b][1] / sum[b][0] << " soil " << sum[b][2] / sum[b][0] << " scree " << sum[b][3] / sum[b][0]
                             << " treeline " << sum[b][4] / sum[b][0] << " slope " << sum[b][5] / sum[b][0] << " cover "
                             << sum[b][6] / sum[b][0] << " => density " << sum[b][7] / sum[b][0];
        }
    }

    // TRUNK COLLIDERS (#55): a standing capsule per tree (not the understory), streamed round the player
    // by NatureColliderSystem
    NatureColliders natureColliders;
    for (const ForestTree& t : trees) {
        const Var& var = vars[t.variant];
        if (var.species < 0 || fp.species[static_cast<std::size_t>(var.species)].understory) continue;
        const double r = std::max(0.08, var.tree.trunkRadius / 1.45 * 1.1 * t.scale);
        const double h = std::clamp(var.tree.crownBase * t.scale, 1.5, 6.0);
        NatureCollider c;
        c.capsule = true;
        c.half = Vec3(r, 0.5 * h, r);
        c.centre = Vec3(t.pos.x, t.pos.y - 0.15 * t.scale + r + 0.5 * h, t.pos.z);
        c.orientation = Quat();
        natureColliders.add(c);
    }

    // NEAR: instanced models per (near cell, variant, part), fading out over the band
    const double nearCell = std::max(fp.cellM, 512.0);
    std::map<std::pair<int, int>, std::vector<std::vector<Mat4>>> nearCells;
    for (const ForestTree& t : trees) {
        const std::pair<int, int> key{static_cast<int>(std::floor(t.pos.x / nearCell)), static_cast<int>(std::floor(t.pos.z / nearCell))};
        auto& per = nearCells[key];
        if (per.empty()) per.resize(nVar);
        // yaw as appendImpostor turns it: local x -> (cos, 0, sin), local z -> (-sin, 0, cos)
        const double c = std::cos(t.yaw) * t.scale, sn = std::sin(t.yaw) * t.scale;
        Mat4 m;
        m.m[0][0] = c;  m.m[0][2] = -sn; m.m[0][3] = t.pos.x;
        m.m[1][1] = t.scale;            m.m[1][3] = t.pos.y - 0.15 * t.scale;
        m.m[2][0] = sn; m.m[2][2] = c;  m.m[2][3] = t.pos.z;
        per[t.variant].push_back(m);
    }
    std::size_t nearGroups = 0;
    for (auto& [key, per] : nearCells)
        for (int v = 0; v < nVar; ++v) {
            if (per[v].empty() || vars[v].species < 0) continue;
            Vec3 cen(0, 0, 0);
            for (const Mat4& m : per[v]) cen = cen + Vec3(m.m[0][3], m.m[1][3], m.m[2][3]);
            cen = cen / static_cast<Real>(per[v].size());
            Real spread = 0;
            for (const Mat4& m : per[v]) spread = std::max(spread, (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - cen).length());
            for (const RecipeTreePart& part : vars[v].parts) {
                InstanceGroup g;
                g.mesh = part.mesh;
                g.material = part.mat;
                // the near half of a shadow pair: its impostor's crossed cards cast for it in the widest cascade
                // (ADR-0584) -- not a bush's, which has no impostor
                if (!fp.species[static_cast<std::size_t>(vars[v].species)].understory)
                    g.material.flags |= RenderMaterial::FLAG_SHADOW_NEAR_HALF;
                g.transforms = per[v];
                g.boundsCenter = cen;
                g.boundsRadius = spread + vars[v].tree.height * 1.3;
                g.drawDistance = part.drawM;
                g.minDistance = part.minM;
                g.drawClass = engine::DrawClass::Scenery;
                g.renderLayer = engine::LayerFoliage;
                world.add<InstanceGroup>(world.create(), g);
                ++nearGroups;
            }
        }

    // FAR: every tree's impostor, merged per far cell, fading in over the band
    RenderMaterial farMat;
    farMat.albedo = Vec3(1, 1, 1);
    farMat.roughness = 0.95f; farMat.metallic = 0.0f; farMat.opacity = 1.0f;
    farMat.albedoMap = atlasTex;
    if (std::getenv("RT_IMPOSTOR_NORMALS") == nullptr || std::string(std::getenv("RT_IMPOSTOR_NORMALS")) != "0")
        farMat.normalMap = normalAtlasTex;   // #93; RT_IMPOSTOR_NORMALS=0 for the A/B
    farMat.flags = RenderMaterial::FLAG_ALPHA_TEST | RenderMaterial::FLAG_TWO_SIDED | RenderMaterial::FLAG_LOD_BAND;
    farMat.lodIn0 = static_cast<float>(fp.nearM - fp.nearFadeM);
    farMat.lodIn1 = static_cast<float>(fp.nearM);
    farMat.lodOut0 = static_cast<float>(fp.farM * 0.85);
    farMat.lodOut1 = static_cast<float>(fp.farM);
    if (impViews) {
        farMat.normalMap = normalAtlasTex;   // (the views' normals always: mesh.frag reads them)
        farMat.flags |= RenderMaterial::FLAG_IMPOSTOR_VIEWS;
    }
    RenderMaterial farShadowMat = farMat;   // (a many-view impostor's shadow: crossed cards, nothing else)
    farShadowMat.flags = (farMat.flags & ~RenderMaterial::FLAG_IMPOSTOR_VIEWS) | RenderMaterial::FLAG_SHADOW_ONLY;
    // ...the far half of the shadow pair: in the widest cascade it casts for every tree, near ones too (ADR-0584)
    if (impViews) farShadowMat.flags |= RenderMaterial::FLAG_SHADOW_FAR_HALF;
    else farMat.flags |= RenderMaterial::FLAG_SHADOW_FAR_HALF;
    std::map<std::pair<int, int>, RenderMesh> farCells, farShadowCells;
    for (const ForestTree& t : trees) {
        if (vars[t.variant].species < 0) continue;
        if (fp.species[static_cast<std::size_t>(vars[t.variant].species)].understory) continue;   // bushes: near only
        const std::pair<int, int> key{static_cast<int>(std::floor(t.pos.x / fp.cellM)), static_cast<int>(std::floor(t.pos.z / fp.cellM))};
        if (impViews) {
            appendImpostorViews(farCells[key], t, vars[t.variant].slot, vars[t.variant].shade / colourScale);
            appendImpostorShadow(farShadowCells[key], t, vars[t.variant].slot);
        } else {
            appendImpostor(farCells[key], t, vars[t.variant].slot, vars[t.variant].shade / colourScale);
        }
    }
    std::size_t farVerts = 0;
    for (int pass = 0; pass < 2; ++pass)
        for (auto& [key, mesh] : pass == 0 ? farCells : farShadowCells) {
            farVerts += mesh.vertices.size();
            mesh.materialIndex = 0;
            Entity e = world.create();
            world.add<Transform>(e, Transform{});
            world.add<PrevTransform>(e, PrevTransform{Transform{}});
            Renderable r;
            r.mesh = assets.acquireMesh(mesh, std::string(pass == 0 ? "forest:far:" : "forest:farshadow:") + std::to_string(fp.seed) + ":" +
                                                  std::to_string(key.first) + ":" + std::to_string(key.second));
            r.material = pass == 0 ? farMat : farShadowMat;
            r.drawDistance = fp.farM + fp.cellM;
            r.drawClass = engine::DrawClass::Scenery;
            r.renderLayer = engine::LayerFoliage;
            world.add<Renderable>(e, r);
        }
    // ROCKS (ADR-0131): the forest block's rock layers, instanced per cell, bedded and tilted
    std::size_t nRocks = 0;
    if (!fp.rocks.empty()) {
        // (the shore layer stands where the water meets the ground: the exclusion's water margin would
        // keep it off, so it asks the hydrology itself and skips only the roads and pads)
        std::function<double(double, double, double)> shoreAt;
        if (terrain.hydro) shoreAt = [h = terrain.hydro](double x, double z, double y) { return h->isWet(x, z, 0.0) ? 0.0 : h->shore(x, z, y); };
        auto excludeDry = [&](double x, double z) {
            if (nearTownBeach(x, z)) return true;   // (the shore layer too: a town's beach is sand)
            if (trails && trails->distance(x, z, 3.0) < 1.5) return true;
            for (const RoadDeckField* d : decks) if (d->coversAny(x, z, margin)) return true;
            if (drawnRoad.near(x, z, margin)) return true;
            return !terrain.flatten.empty() && flattenCovers(keepOut, terrain.flatten, x, z, margin);
        };
        const std::vector<PlacedRock> rocks = placeRocks(fp, terrain.size * 0.5, terrain.seaLevel, cover, maps, groundAt, exclude, shoreAt, excludeDry);
        nRocks = rocks.size();
        std::map<int, RenderMaterial> stoneMats;   // one texture set per stone
        struct RV { MeshHandle mesh; RenderMaterial mat; double bed = 0.22, size = 2.0; Vec3 lo, hi; };
        std::vector<std::vector<RV>> rv(fp.rocks.size());
        for (std::size_t li = 0; li < fp.rocks.size(); ++li) {
            const RockLayer& L = fp.rocks[li];
            StylizedRockParams rp;
            rockFamilyFromName(L.family, rp.family);
            rockMaterialFromName(L.stone, rp.material);
            rp.size = L.size;
            rp.moss = L.moss;
            const int sk = static_cast<int>(rp.material);
            RenderMaterial rockMat;
            rockMat.albedo = Vec3(1, 1, 1);
            rockMat.roughness = 1.0f; rockMat.metallic = 0.0f; rockMat.opacity = 1.0f;
            {
                const StoneKind kind = rp.material == RockMaterial::Sandstone ? StoneKind::Sandstone
                                     : rp.material == RockMaterial::Basalt    ? StoneKind::Basalt
                                                                              : StoneKind::Granite;
                auto it = stoneMats.find(sk);
                if (it == stoneMats.end()) {
                    const StoneTextures stt = stoneTextures(kind, 1u);
                    RenderMaterial m = rockMat;
                    m.albedoMap = renderer.uploadTexture(stt.albedo.width, stt.albedo.height, stt.albedo.channels, stt.albedo.pixels.data());
                    m.normalMap = renderer.uploadTexture(stt.normal.width, stt.normal.height, stt.normal.channels, stt.normal.pixels.data());
                    it = stoneMats.emplace(sk, m).first;
                }
                rockMat = it->second;
                rockMat.triplanarScale = 1.8f;
                rockMat.normalStrength = 0.8f;
                rockMat.variation = 0.6f;
                rockMat.topAmount = static_cast<float>(rp.moss >= 0 ? rp.moss : rockDefaultMoss(rp.material));
                rockMat.topThreshold = 0.5f;
            }
            for (int v = 0; v < L.variants; ++v) {
                RV r;
                const RenderMesh rockMesh = stylizedRock(fp.seed * 31u + static_cast<uint32_t>(li * 97 + v * 13), rp);
                r.lo = Vec3(1e30, 1e30, 1e30); r.hi = Vec3(-1e30, -1e30, -1e30);
                for (const Vertex& vx : rockMesh.vertices) {
                    r.lo = Vec3(std::min(r.lo.x, vx.position.x), std::min(r.lo.y, vx.position.y), std::min(r.lo.z, vx.position.z));
                    r.hi = Vec3(std::max(r.hi.x, vx.position.x), std::max(r.hi.y, vx.position.y), std::max(r.hi.z, vx.position.z));
                }
                r.mesh = assets.acquireMesh(rockMesh,
                                            "forest:rock:" + std::to_string(fp.seed) + ":" + std::to_string(li) + ":" + std::to_string(v));
                r.mat = rockMat;
                r.bed = rp.family == RockFamily::Pebbles ? 0.3 : 0.22;
                r.size = L.size;
                rv[li].push_back(r);
            }
        }
        std::map<std::tuple<int, int, int, int>, std::vector<Mat4>> cells;   // cell x, cell z, layer, variant
        for (const PlacedRock& r : rocks) {
            const RV& v = rv[r.layer][r.variant];
            // SETTLED ON THE GROUND (#54, Glenn: "some of the rock placement on mountains seems weird since
            // they're hovering or stuck up in a weird way"). It was bedded from the ground at its CENTRE and
            // tilted at random plus a share of the slope, so on scree the downhill side floated. Now: tilted
            // to the ground's own normal (a few degrees of jitter on top), and bedded to the LOWEST ground
            // under its footprint, so no edge hangs in the air.
            const double foot = 0.5 * std::max(v.hi.x - v.lo.x, v.hi.z - v.lo.z) * r.scale;
            const Seat seat = seatOnGround(groundAt, r.pos.x, r.pos.z, foot, v.bed * v.size * r.scale * 0.6);
            const Vec3 nrm = seat.normal;
            const Vec3 axis = cross(Vec3(0, 1, 0), nrm);
            const double al = axis.length();
            const Quat toGround = al > 1e-6 ? Quat::fromAxisAngle(axis * (1.0 / al), std::acos(std::clamp(nrm.y, -1.0, 1.0))) : Quat();
            const double jitter = std::min(0.12, static_cast<double>(r.tilt) * 0.4);   // a little of its own settle
            const Quat q = toGround * Quat::fromAxisAngle(Vec3(std::cos(r.tiltDir), 0, std::sin(r.tiltDir)), jitter) *
                           Quat::fromAxisAngle(Vec3(0, 1, 0), r.yaw);
            // the mesh's own bottom (lo.y, scaled) stands on the seat's base plane
            const Vec3 pos = Vec3(r.pos.x, seat.baseY, r.pos.z) - nrm * (v.lo.y * r.scale);
            cells[{static_cast<int>(std::floor(r.pos.x / fp.cellM)), static_cast<int>(std::floor(r.pos.z / fp.cellM)), r.layer, r.variant}]
                .push_back(Mat4::trs(pos, q, Vec3(r.scale, r.scale, r.scale)));
            // a collider for a rock you could stand on or walk into (not pebbles): its mesh box, a little inside
            const Vec3 half = (v.hi - v.lo) * (0.5 * 0.85 * r.scale);
            if (std::max({half.x, half.y, half.z}) >= 0.35 && v.hi.x > v.lo.x) {
                const Vec3 localC = (v.hi + v.lo) * 0.5;
                NatureCollider c;
                c.centre = pos + q.rotate(localC * r.scale);
                c.orientation = q;
                c.half = half;
                natureColliders.add(c);
            }
        }
        for (auto& [key, tf] : cells) {
            const RV& v = rv[std::get<2>(key)][std::get<3>(key)];
            Vec3 cen(0, 0, 0);
            for (const Mat4& m : tf) cen = cen + Vec3(m.m[0][3], m.m[1][3], m.m[2][3]);
            cen = cen / static_cast<Real>(tf.size());
            Real spread = 0;
            for (const Mat4& m : tf) spread = std::max(spread, (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - cen).length());
            InstanceGroup g;
            g.mesh = v.mesh;
            g.material = v.mat;
            g.transforms = std::move(tf);
            g.boundsCenter = cen;
            g.boundsRadius = spread + v.size * 2.0;
            g.drawDistance = fp.rocks[static_cast<std::size_t>(std::get<2>(key))].drawM;
            g.drawClass = engine::DrawClass::Scenery;
            g.renderLayer = engine::LayerFoliage;
            world.add<InstanceGroup>(world.create(), g);
        }
    }
    const std::size_t nColliders = natureColliders.shapes.size();
    world.add<NatureColliders>(world.create(), std::move(natureColliders));
    LOG_INFO << "[forest] " << nColliders << " collision shapes (trunks, rocks) for streaming; " << nRocks << " rocks; " << trees.size() << " trees, " << nVar << " variants, " << nearGroups << " near groups, "
             << farCells.size() << " far cells (" << farVerts * 32 / 1048576 << " MB of impostor vertices) in "
             << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
}

static void loadVegetation(const json& veg, const TerrainParams& terrain,
                           const Noise& terrainNoise, World& world,
                           Renderer& renderer, AssetManager& assets,
                           const std::string& levelDir,
                           const std::string& tag = "veg",
                           const std::vector<engine::LotBuilding>* lots = nullptr,
                           double placeDilate = 0.0,
                           std::function<double(double, double)> drawnGround = {}) {
    RT_PROFILE_ZONE_NAMED("loadVegetation");
    // Where a placement stands: the drawn mesh's surface when the terrain is CDLOD
    // (lodSurfaceHeight), else the dilate-matched field.
    auto groundAt = [&](double x, double z) {
        return drawnGround ? drawnGround(x, z)
                           : terrainHeight(terrain, terrainNoise, x, z, placeDilate);
    };
    if (!veg.contains("species") || !veg["species"].is_array()) return;

    // A species variant is now a multi-part model (ADR-0032): each part is one
    // {mesh, material} drawn as its own InstanceGroup over the shared transforms,
    // so bark (opaque) and leaves (alpha-cut) — or any N parts — scatter together.
    struct Part { MeshHandle mesh; RenderMaterial material; double minM = 0, drawM = 0; };   // (drawM 0: the block's drawDistance)
    struct Variant {
        std::vector<Part> parts;
        bool isRock = false;         // rocks get squash/scale variance + deeper bedding
        float xzRadius = 0.0f;       // canopy footprint, for scatter spacing
        float trunkHeight = 0.0f;    // measured mesh height (capsule collider)
        float trunkRadius = 0.0f;    // measured base footprint (capsule collider)
        bool collide = false;
        float colliderRadius = 0.0f; // 0 = auto from trunkRadius
        float colliderHeight = 0.0f; // 0 = auto from trunkHeight
        double colliderFriction = 0.8;
        uint32_t biomeMask = 0;      // bit per Biome where it may grow (0 = anywhere): "biome"
        int coverReq = -1;           // "cover": grass 0 / dirt 1 / sand 2 / rock 3 must be >= 0.3 here (-1 = any)
        int groundReq = -1;          // "ground" (ADR-0131, the ground's maps): scree 0 / outcrop 1 / field 2 / forest 3
        double bedFraction = 0.0;    // sink this fraction of its height into the ground (stones)
        double tiltDeg = 0.0;        // extra random tilt (stones settle at an angle)
    };
    std::vector<Variant> variantList;
    uint32_t vegSeed = veg.value("seed", 0u);

#ifdef RT_ENABLE_SCRIPTING
    // Lua flora species (ADR-0023): created on first use, with the procgen
    // builders and the shared flora library loaded, so a species can be
    // `{ "kind":"script", "script":"return flora.tree(seed, {species='oak'})" }`
    // (inline) or `"script":"trees/oak.lua"` (a level-relative chunk) that
    // returns a mesh, read per variant from a `seed` global. Mixed freely with
    // the C++ tree/rock species in the same scatter.
    std::unique_ptr<ScriptVM> scriptVm;
    auto ensureScriptVm = [&]() -> ScriptVM& {
        if (!scriptVm) {
            scriptVm = std::make_unique<ScriptVM>();
            openProcgenLibrary(*scriptVm);
            openModuleLoader(*scriptVm, makeModuleSource(levelDir, &g_loadedScriptFiles));
            // Was a bare ifstream on "assets/scripts/flora.lua", which is why a
            // level-relative flora.lua silently never worked. The shared resolver
            // honours the same candidates as every other script.
            const std::string src = loadScriptCode("flora.lua", levelDir);
            if (!src.empty()) {
                if (const std::string path = resolveScriptPath("flora.lua", levelDir);
                    !path.empty())
                    g_loadedScriptFiles.push_back(path);
                std::string err;
                if (!scriptVm->doString(src, &err))
                    LOG_ERROR << "flora.lua load failed: " << err;
            } else {
                LOG_WARN << "flora.lua not found; `flora.*` unavailable";
            }
        }
        return *scriptVm;
    };
#endif

    int speciesIndex = 0;
    for (const auto& s : veg["species"]) {
        std::string kind = s.value("kind", "tree");
        // Each species can emit several distinct meshes ("variants"); scatter
        // mixes them so the forest isn't one cloned model. For stochastic trees
        // the per-variant seed grows a different tree; for rocks it reshapes the
        // lumps/cuts. Each variant is one shared GPU mesh (instancing-friendly).
        int variants = std::max(1, s.value("variants", 1));

        // Tree grammar + turtle params (parsed once; the seed varies expansion).
        LSystem sys;
        if (s.contains("rules"))
            for (auto it = s["rules"].begin(); it != s["rules"].end(); ++it) {
                if (it.key().empty()) continue;
                char sym = it.key()[0];
                const auto& val = it.value();
                if (val.is_array())   // weighted: [{ "to": "...", "weight": w }, ...]
                    for (const auto& prod : val)
                        sys.rule(sym, prod.value("to", std::string()),
                                 prod.value("weight", 1.0));
                else
                    sys.rule(sym, val.get<std::string>());
            }
        TurtleParams tp;
        tp.length        = s.value("length", tp.length);
        tp.radius        = s.value("radius", tp.radius);
        tp.radiusTaper   = s.value("radiusTaper", tp.radiusTaper);
        tp.taper         = s.value("taper", tp.taper);
        tp.angleDeg      = s.value("angleDeg", tp.angleDeg);
        tp.segmentSlices = s.value("segmentSlices", tp.segmentSlices);
        tp.leafRadius    = s.value("leafRadius", tp.leafRadius);
        std::string axiom = s.value("axiom", std::string("F"));
        int iterations = s.value("iterations", 3);
        bool treeSdf = s.value("skin", std::string("cylinder")) == "sdf";
        double treeSmooth = s.value("smoothness", 0.12);
        int treeRes = s.value("sdfResolution", 40);
        // Canopy coloration: trunk color at the base fading to leaf color at the
        // top, baked into vertex colors (use a white material so it shows).
        Vec3 trunkColor = parseVec3(s.value("trunkColor", json::array({0.30, 0.22, 0.12})),
                                    Vec3(0.30, 0.22, 0.12));
        Vec3 leafColor = parseVec3(s.value("leafColor", json::array({0.18, 0.40, 0.15})),
                                   Vec3(0.18, 0.40, 0.15));

        // Rock params (parsed once).
        bool rockSdf = s.value("skin", std::string("displaced")) == "sdf";
        RockSdfParams rsp;
        rsp.baseRadius = s.value("radius", rsp.baseRadius);
        rsp.lumps      = s.value("lumps", rsp.lumps);
        rsp.cuts       = s.value("cuts", rsp.cuts);
        rsp.lumpScale  = s.value("lumpScale", rsp.lumpScale);
        rsp.smoothness = s.value("smoothness", rsp.smoothness);
        rsp.resolution = s.value("sdfResolution", rsp.resolution);
        rsp.faceted    = s.value("faceted", rsp.faceted);
        RockParams rp;
        rp.radius       = s.value("radius", rp.radius);
        rp.displacement = s.value("displacement", rp.displacement);
        rp.noiseScale   = s.value("noiseScale", rp.noiseScale);
        rp.octaves      = s.value("octaves", rp.octaves);

        RenderMaterial material;
        if (s.contains("material")) applyMaterial(s["material"], material);

        // Optional per-trunk capsule collider for this species (forest trees you
        // bounce off). Radius/height auto-measured from the mesh unless given.
        bool spCollide = s.value("collide", false);
        float spColRadius = s.value("colliderRadius", 0.0f);
        float spColHeight = s.value("colliderHeight", 0.0f);
        double spColFriction = s.value("colliderFriction", 0.8);
        bool spWind = s.value("wind", false);   // FLAG_WIND sway for this species
        // What the ground must be where it stands: "cover": "rock" | "dirt" | "sand" | "grass".
        int spCover = -1;
        if (s.contains("cover") && s["cover"].is_string()) {
            const std::string cv = s["cover"].get<std::string>();
            spCover = cv == "grass" ? 0 : cv == "dirt" ? 1 : cv == "sand" ? 2 : cv == "rock" ? 3 : -1;
            if (spCover < 0) LOG_WARN << "vegetation species: unknown cover '" << cv << "'";
        }
        // What the ground's MAPS say must be there (ADR-0131): "ground": "scree" (below cliffs) |
        // "outcrop" (bare convex rock) | "field" (open soil, sparse) | "forest" (under the canopy)
        int spGround = -1;
        if (s.contains("ground") && s["ground"].is_string()) {
            const std::string gd = s["ground"].get<std::string>();
            spGround = gd == "scree" ? 0 : gd == "outcrop" ? 1 : gd == "field" ? 2 : gd == "forest" ? 3 : -1;
            if (spGround < 0) LOG_WARN << "vegetation species: unknown ground '" << gd << "'";
        }
        // Where it grows (the ground-cover map's biomes): "biome": "beach" or ["lowland", "upland"].
        uint32_t spBiomes = 0;
        if (s.contains("biome")) {
            std::vector<std::string> names;
            if (s["biome"].is_string()) names.push_back(s["biome"].get<std::string>());
            else if (s["biome"].is_array()) for (const auto& b : s["biome"]) if (b.is_string()) names.push_back(b.get<std::string>());
            for (const std::string& n : names) {
                Biome b;
                if (biomeFromName(n, b)) spBiomes |= 1u << static_cast<uint32_t>(b);
                else LOG_WARN << "vegetation species: unknown biome '" << n << "'";
            }
        }
        if (spWind) material.flags |= RenderMaterial::FLAG_WIND;

        // Optional: this species' mesh comes from a Lua flora script (inline
        // chunk, or a level-relative .lua path), evaluated per variant.
        std::string scriptSpec = s.value("script", std::string());
        bool hasScript = !scriptSpec.empty();
        std::string scriptSource;
        if (hasScript) {
            const bool isPath = scriptSpec.size() > 4 &&
                                scriptSpec.compare(scriptSpec.size() - 4, 4, ".lua") == 0;
            if (isPath) {
                std::string p = scriptSpec;
                if (!p.empty() && p[0] != '/') p = levelDir + "/" + p;
                std::ifstream sf(p);
                if (sf) scriptSource.assign((std::istreambuf_iterator<char>(sf)),
                                            std::istreambuf_iterator<char>());
                if (scriptSource.empty()) LOG_ERROR << "Failed to load flora script: " << p;
            } else {
                scriptSource = scriptSpec;   // inline Lua chunk
            }
            hasScript = !scriptSource.empty();
#ifndef RT_ENABLE_SCRIPTING
            if (hasScript)
                LOG_WARN << "species 'script' ignored (scripting disabled)";
            hasScript = false;
#endif
        }

#ifdef RT_ENABLE_SCRIPTING
        // "kind": "recipe" (ADR-0780): a tree of tree_recipes.lua -- { "recipe": "oak", "age": "street" } -- at its levels
        // by distance, as the city's own trees are
        std::vector<CityRecipeKit> recipeModels;
        if (kind == "recipe") {
            const std::string recipe = s.value("recipe", std::string()), age = s.value("age", std::string());
            std::vector<uint32_t> seeds;
            for (int v = 0; v < variants; ++v) seeds.push_back(vegSeed + 1000u * static_cast<uint32_t>(speciesIndex) + 1u + static_cast<uint32_t>(v));
            const double drawTo = veg.value("drawDistance", 0.0);
            recipeModels = cityRecipeKits(recipe, age, seeds, tag + ":recipe:" + std::to_string(speciesIndex), drawTo > 0 ? drawTo : 600.0, renderer, assets);
            if (recipeModels.empty()) {
                LOG_WARN << "vegetation species: no tree recipe '" << recipe << "'";
                ++speciesIndex;
                continue;
            }
        }
#endif

        for (int v = 0; v < variants; v++) {
            uint32_t seed = vegSeed + 1000u * static_cast<uint32_t>(speciesIndex) + 1u + v;
            Variant var;
            var.biomeMask = spBiomes;
            var.coverReq = spCover;
            var.groundReq = spGround;
            var.collide = spCollide;
            var.colliderRadius = spColRadius;
            var.colliderHeight = spColHeight;
            var.colliderFriction = spColFriction;
            // Add one part; measure the canopy footprint (XZ radius, for scatter
            // spacing) and the trunk capsule (mesh height + base footprint).
            auto addPart = [&](const RenderMesh& m, const RenderMaterial& mat) {
                if (m.vertices.empty()) return;
                float r = 0.0f, maxY = 0.0f;
                for (const Vertex& vert : m.vertices) {
                    r = std::max(r, std::sqrt(static_cast<float>(
                            vert.position.x * vert.position.x +
                            vert.position.z * vert.position.z)));
                    maxY = std::max(maxY, static_cast<float>(vert.position.y));
                }
                var.xzRadius = std::max(var.xzRadius, r);
                var.trunkHeight = std::max(var.trunkHeight, maxY);
                // Base footprint: widest XZ in the lowest fifth (the trunk).
                float yThresh = 0.2f * maxY, baseR = 0.0f;
                for (const Vertex& vert : m.vertices)
                    if (vert.position.y <= yThresh)
                        baseR = std::max(baseR, std::sqrt(static_cast<float>(
                                vert.position.x * vert.position.x +
                                vert.position.z * vert.position.z)));
                var.trunkRadius = std::max(var.trunkRadius, baseR);
                Part p;
                p.mesh = assets.acquireMesh(
                    m, tag + ":" + std::to_string(speciesIndex) + ":" +
                           std::to_string(v) + ":" + std::to_string(var.parts.size()));
                p.material = mat;
                var.parts.push_back(p);
            };

            if (hasScript) {
#ifdef RT_ENABLE_SCRIPTING
                ScriptVM& vm = ensureScriptVm();
                vm.setGlobalNumber("seed", seed);   // the script reads `seed`
                std::vector<ScriptMeshPart> parts;
                std::string err;
                if (runProcgenModel(vm, scriptSource, parts, &err)) {
                    for (const ScriptMeshPart& sp : parts) {
                        if (!sp.mesh) continue;
                        RenderMaterial mat = material;   // species JSON default
                        if (sp.hasMaterial) {
                            mat = RenderMaterial();
                            mat.albedo = sp.albedo;
                            mat.roughness = sp.roughness;
                            mat.metallic = sp.metallic;
                            if (sp.alphaTest || sp.texture == "leaf")
                                mat.flags |= RenderMaterial::FLAG_ALPHA_TEST;
                            if (sp.texture.rfind("bark", 0) == 0) {
                                BarkMaps bm = barkMaps(barkStyleFromName(sp.texture), 256, seed);
                                if (!bm.albedo.pixels.empty())
                                    mat.albedoMap = renderer.uploadTexture(
                                        bm.albedo.width, bm.albedo.height,
                                        bm.albedo.channels, bm.albedo.pixels.data());
                                if (!bm.normal.pixels.empty())
                                    mat.normalMap = renderer.uploadTexture(
                                        bm.normal.width, bm.normal.height,
                                        bm.normal.channels, bm.normal.pixels.data());
                            } else if (sp.texture == "leaf") {
                                TextureData td = leafTexture(128);
                                if (!td.pixels.empty())
                                    mat.albedoMap = renderer.uploadTexture(
                                        td.width, td.height, td.channels, td.pixels.data());
                            }
                        }
                        if (spWind || sp.wind) mat.flags |= RenderMaterial::FLAG_WIND;
                        addPart(*sp.mesh, mat);
                    }
                } else {
                    LOG_ERROR << "flora script error: " << err;
                }
#endif
#ifdef RT_ENABLE_SCRIPTING
            } else if (kind == "recipe") {
                const CityRecipeKit& model = recipeModels[static_cast<std::size_t>(v)];
                for (const RecipeTreePart& pt : model.parts) var.parts.push_back({pt.mesh, pt.mat, pt.minM, pt.drawM});
                var.xzRadius = static_cast<float>(model.reach.widest());
                var.trunkHeight = static_cast<float>(model.height);
                var.trunkRadius = static_cast<float>(model.trunkRadius);
#endif
            } else if (kind == "stylized_rock") {
                // THE ROCK LIBRARY (procgen/stylized_rock.h): family boulder | slab | pebbles |
                // outcrop, "stone" granite | sandstone | basalt | mossy.
                StylizedRockParams rp;
                if (!rockFamilyFromName(s.value("family", std::string("boulder")), rp.family))
                    LOG_WARN << "stylized_rock: unknown family '" << s.value("family", std::string()) << "'";
                // "stone", not "material": a species' "material" is its render material (an object)
                if (!rockMaterialFromName(s.value("stone", std::string("granite")), rp.material))
                    LOG_WARN << "stylized_rock: unknown stone '" << s.value("stone", std::string()) << "'";
                rp.size = s.value("size", rp.size);
                rp.moss = s.value("moss", rp.moss);
                // Its look is a MATERIAL (ADR-0098): a triplanar stone texture (material_recipes.h),
                // per-instance variation, and moss as the top layer -- one texture set per stone.
                RenderMaterial rockMat;
                rockMat.albedo = Vec3(1, 1, 1);
                rockMat.roughness = 1.0f; rockMat.metallic = 0.0f; rockMat.opacity = 1.0f;
                {
                    const StoneKind sk = rp.material == RockMaterial::Sandstone ? StoneKind::Sandstone
                                       : rp.material == RockMaterial::Basalt    ? StoneKind::Basalt
                                                                                : StoneKind::Granite;
                    const StoneTextures stt = stoneTextures(sk, s.value("textureSeed", 1u));
                    rockMat.albedoMap = renderer.uploadTexture(stt.albedo.width, stt.albedo.height, stt.albedo.channels, stt.albedo.pixels.data());
                    rockMat.normalMap = renderer.uploadTexture(stt.normal.width, stt.normal.height, stt.normal.channels, stt.normal.pixels.data());
                    rockMat.triplanarScale = static_cast<float>(s.value("textureScale", 1.8));
                    rockMat.normalStrength = static_cast<float>(s.value("relief", 0.55));   // stylized: soft, not wet
                    rockMat.variation = static_cast<float>(s.value("variation", 0.6));
                    rockMat.topAmount = static_cast<float>(rp.moss >= 0 ? rp.moss : rockDefaultMoss(rp.material));
                    rockMat.topThreshold = static_cast<float>(s.value("mossThreshold", 0.5));
                    if (s.contains("topColor") && s["topColor"].is_array() && s["topColor"].size() == 3)
                        rockMat.topColor = Vec3(s["topColor"][0].get<double>(), s["topColor"][1].get<double>(), s["topColor"][2].get<double>());
                }
                addPart(stylizedRock(seed, rp), rockMat);
                var.bedFraction = rp.family == RockFamily::Pebbles ? 0.3 : 0.22;
                var.tiltDeg = rp.family == RockFamily::Outcrop ? 6.0 : 14.0;
            } else if (kind == "stylized") {
                // STYLIZED (procgen/stylized_tree.h): shape round | spreading | columnar |
                // flowering | pine | palm; bark and canopy are vertex-coloured, opaque parts.
                StylizedTreeParams stp;
                if (!stylizedShapeFromName(s.value("shape", std::string("round")), stp.shape))
                    LOG_WARN << "stylized species: unknown shape '" << s.value("shape", std::string()) << "', using round";
                stp.height = s.value("height", stp.height);
                stp.crownRadius = s.value("crownRadius", 0.0);
                stp.clumps = s.value("clumps", 0);
                auto col = [&](const char* key, Vec3& into) {
                    if (s.contains(key) && s[key].is_array() && s[key].size() == 3)
                        into = Vec3(s[key][0].get<double>(), s[key][1].get<double>(), s[key][2].get<double>());
                };
                col("barkColor", stp.barkColor);
                col("leafDark", stp.leafDark);
                col("leafLight", stp.leafLight);
                // Each variant a little different in green (lighter / darker, warmer / cooler), so a
                // stand of one species is not one colour.
                {
                    const uint64_t h = static_cast<uint64_t>(seed) * 0x9E3779B97F4A7C15ull;
                    const double b = 0.85 + 0.3 * static_cast<double>((h >> 20) & 1023u) / 1023.0;
                    const double w = -0.12 + 0.24 * static_cast<double>((h >> 40) & 1023u) / 1023.0;
                    const Vec3 shift(b * (1.0 + w), b, b * (1.0 - w));
                    stp.leafTint = shift;
                }
                const StylizedTree st = stylizedTree(seed, stp);
                RenderMaterial barkMat;
                barkMat.albedo = Vec3(1, 1, 1);
                barkMat.roughness = 0.95f; barkMat.metallic = 0.0f; barkMat.opacity = 1.0f;
                RenderMaterial leafMat = barkMat;
                leafMat.roughness = 1.0f;   // foliage: no highlight (0.8 read as plastic)
                if (spWind) leafMat.flags |= RenderMaterial::FLAG_WIND;
                if (stp.shape == StylizedShape::Palm) leafMat.flags |= RenderMaterial::FLAG_TWO_SIDED;   // fronds are sheets
                addPart(st.bark, barkMat);
                addPart(st.canopy, leafMat);
                // The trunk is the BARK's base (bedding, colliders), not the widest thing in
                // the tree's bottom fifth -- for a pine that was its lowest branch tier.
                float baseR = 0.0f;
                for (const Vertex& vert : st.bark.vertices)
                    if (vert.position.y < 0.6)
                        baseR = std::max(baseR, static_cast<float>(std::sqrt(vert.position.x * vert.position.x + vert.position.z * vert.position.z)));
                if (baseR > 0.0f) var.trunkRadius = baseR;
            } else if (kind == "rock") {
                addPart(rockSdf ? generateRockSdf(rsp, seed)
                                : generateRock(rp, Noise(seed)),
                        material);
            } else {
                RenderMesh mesh =
                    treeSdf ? generateTreeSdf(sys, axiom, iterations, tp,
                                              treeSmooth, treeRes, seed)
                            : generateTree(sys, axiom, iterations, tp, seed);
                MeshBuilder::bakeHeightColor(mesh, trunkColor, leafColor);
                addPart(mesh, material);
            }
            if (!var.parts.empty()) {
                var.isRock = (kind == "rock");
                variantList.push_back(std::move(var));
            }
        }
        speciesIndex++;
    }
    if (variantList.empty()) return;

    ScatterParams scatter;
    scatter.placeDilate      = placeDilate;   // sample the mesh's own surface
    scatter.ground           = drawnGround;   // ...and stand on its triangles
    scatter.regionSize       = veg.value("region", 70.0f);
    scatter.count            = veg.value("count", 80);
    scatter.maxSlopeDeg      = veg.value("maxSlopeDeg", 40.0f);
    scatter.minHeight        = veg.value("minHeight", scatter.minHeight);   // altitude band
    scatter.maxHeight        = veg.value("maxHeight", scatter.maxHeight);   // (treeline etc.)
    scatter.minScale         = veg.value("minScale", 0.7f);
    scatter.maxScale         = veg.value("maxScale", 1.3f);
    scatter.densityScale     = veg.value("densityScale", 0.05);
    scatter.densityThreshold = veg.value("densityThreshold", -0.2f);
    scatter.focus            = parseVec3(veg.value("focus", json()), Vec3(0, 0, 0));
    scatter.focusRadius      = veg.value("focusRadius", 0.0f);
    scatter.focusScale       = veg.value("focusScale", 1.0f);
    scatter.focusClear       = veg.value("focusClear", 0.0f);
    scatter.clusterCount     = veg.value("clusterCount", 0);
    scatter.clusterRadius    = veg.value("clusterRadius", 6.0f);
    scatter.seed             = vegSeed;
    float vegDrawDistance    = veg.value("drawDistance", 0.0f);  // 0 = unlimited

    // Footprint spacing so big meshes don't jumble: default to the largest
    // canopy radius * max scale * a factor (<1 lets canopies overlap a little).
    // A level may override with an explicit `spacing` (world units) or tune the
    // `spacingFactor`.
    float maxXz = 0.0f;
    for (const Variant& var : variantList) maxXz = std::max(maxXz, var.xzRadius);
    float spacingFactor = veg.value("spacingFactor", 0.9f);
    scatter.minSpacing = veg.contains("spacing")
                             ? veg.value("spacing", 0.0f)
                             : maxXz * scatter.maxScale * spacingFactor;

    // Keep vegetation off everything the city graded (road decks, building
    // pads, lots): the flatten footprints ARE that set, so trees fill the map
    // right up to the streets without a hand-authored clear circle. The margin
    // keeps canopies from overhanging the kerb.
    FlattenGrid keepOut;
    const double margin = veg.value("clearMargin", 3.0);
    // THE ROADS THEMSELVES. This pass now runs after the city (loadLevel defers it), so
    // every builder's deck is in the world and the scatter can ask the asphalt directly.
    // `flatten` stays as the second test because it also covers what is NOT road — the
    // building pads and block grades a tree should equally keep off.
    auto decks = std::make_shared<std::vector<const RoadDeckField*>>();
    world.each<engine::RoadDeck>([&](Entity, engine::RoadDeck& d) {
        if (!d.field.spines.empty()) decks->push_back(&d.field);
    });
    // A TIGHT road test, for the passes that place INSIDE a block and only need to know
    // "is this actually on the asphalt". The scatter's own `exclude` keeps the level's
    // clearMargin, which is a canopy allowance; reusing that for park trees excluded every
    // pad within 6.5 m of a carriageway and took the metro from 656 placements to 18.
    // The reach is the SIDEWALK, not the canopy margin: a park abuts a street and should
    // plant right up to its own edge, but the footway between them is road. Carriageway-only
    // (depthInside) left 57 trees on the lattice metro's pavements; the scatter's clearMargin
    // on top of it excluded whole pads and took the city from 656 placements to 18.
    double footway = 0;
    world.each<engine::RoadEntity>([&](Entity, engine::RoadEntity& net) {
        footway = std::max(footway, static_cast<double>(net.look.sidewalk));
    });
    // ...and THE ROAD AS DRAWN (drawn_road.h): every collider triangle on the roads layer.
    // The deck's half-width is lanes plus shoulder, so a junction pad, a flare or a median
    // is off-deck and read as clear — 65 of the lattice metro's trees stood on exactly
    // those. The level gate checks trunks against this same index, so placement and gate
    // cannot disagree about where the road is.
    auto drawnRoad = std::make_shared<engine::DrawnRoad>(engine::gatherDrawnRoad(world));
    auto onRoad = [footway, drawnRoad](const std::vector<const RoadDeckField*>& ds, double x, double z) {
        if (drawnRoad->covers(x, z)) return true;
        for (const RoadDeckField* d : ds)
            if (d->coversAny(x, z, footway)) return true;
        return false;
    };
    if (!terrain.flatten.empty() || !decks->empty() || !drawnRoad->empty() || !drawnRoad->rails.empty()) {
        if (!terrain.flatten.empty()) keepOut = buildFlattenGrid(terrain.flatten);
        const TerrainParams& tp = terrain;
        scatter.exclude = [&tp, &keepOut, margin, decks, drawnRoad](double x, double z) {
            for (const RoadDeckField* d : *decks)
                if (d->coversAny(x, z, margin)) return true;
            if (drawnRoad->near(x, z, margin)) return true;
            if (drawnRoad->inTrainEnvelope(x, z, -1e30, 1e30, margin)) return true;   // (the train's room, at any height)
            return !tp.flatten.empty() && flattenCovers(keepOut, tp.flatten, x, z, margin);
        };
    }

    std::vector<Placement> placements = scatterOnTerrain(scatter, terrain, terrainNoise);

    // PARK PLANTING: city park/green lots get their own trees — the open-world
    // scatter above can't be relied on to land inside a small urban park. Each
    // pad plants by area (parkTreeDensity per m^2), on the pad's own top plane.
    if (lots && veg.value("parkTrees", true)) {
        const double density = veg.value("parkTreeDensity", 0.012);   // ~1 / 85 m^2
        ProcRng prng(vegSeed ^ 0x51ed270bu);
        ProcUniform<double> uni(0.0, 1.0);
        for (const engine::LotBuilding& lb : *lots) {
            if (lb.pad.size() < 3 || (lb.type != "park" && lb.type != "green")) continue;
            // Sculpted parks planted their own treeSpots (terrain-sampled,
            // spaced against paths/furniture) — planting on top of those both
            // double-planted and, worse, used the pad plane's groundY, which
            // parks never set: every one of these trees spawned metres UNDER
            // the terrain (device: "trees are below the terrain").
            if (!lb.treeSpots.empty() || lb.recipe == "playground" || lb.recipe == "community_garden") continue;   // (their beds and swings are no place for a tree)
            const double a = engine::area(lb.pad);
            int want = std::min(6, static_cast<int>(a * density));
            if (want < 1) continue;
            // Pad bounding box for rejection sampling.
            double mnx = 1e30, mnz = 1e30, mxx = -1e30, mxz = -1e30;
            for (const engine::Vec2& v : lb.pad) {
                mnx = std::min(mnx, (double)v.x); mxx = std::max(mxx, (double)v.x);
                mnz = std::min(mnz, (double)v.y); mxz = std::max(mxz, (double)v.y);
            }
            for (int k = 0, placed = 0; k < want * 12 && placed < want; ++k) {
                engine::Vec2 q(mnx + uni(prng) * (mxx - mnx),
                               mnz + uni(prng) * (mxz - mnz));
                if (!engine::pointInPolygon(lb.pad, q)) continue;
                // ...and not ON A ROAD. This path appends straight to `placements` and never
                // asked at all, so a park pad that reaches the kerb planted trees on the
                // pavement: 57 of the lattice metro's 1373 scenery instances, which is what
                // Glenn kept seeing. The test is the TIGHT one — a park legitimately abuts a
                // street, and excluding by the scatter's canopy margin threw the parks away.
                if (onRoad(*decks, q.x, q.y)) continue;
                Placement pl;
                pl.position = Vec3(
                    q.x,
                    groundAt(q.x, q.y) + 0.1,
                    q.y);   // the drawn ground under its OWN feet
                pl.yaw = static_cast<float>(uni(prng) * 6.2831853);
                pl.scale = static_cast<float>(0.55 + 0.35 * uni(prng));
                placements.push_back(pl);
                ++placed;
            }
        }
    }
    LOG_INFO << "[veg] " << tag << ": " << placements.size() << " placements"
             << " (count=" << scatter.count << ", region=" << scatter.regionSize
             << ", maxSlopeDeg=" << scatter.maxSlopeDeg << ", spacing " << scatter.minSpacing << " m)";

    // One InstanceGroup per (variant, part, GRID CELL): a variant's parts share
    // the same per-instance transforms (ROADMAP Phase B instancing), and the
    // cell split gives every group LOCAL bounds — frustum and draw-distance
    // culling then drop whole forest chunks instead of treating the entire
    // map's scatter as one huge always-visible group (device: 2 fps whenever
    // trees were on screen). Plants carry no SourceSpec (ADR-0022).
    const Real vegCell = veg.value("cullCell", 280.0);
    double stretchLo = 1.0, stretchHi = 1.0;
    if (veg.contains("stretch") && veg["stretch"].is_array() && veg["stretch"].size() == 2) {
        stretchLo = veg["stretch"][0].get<double>();
        stretchHi = veg["stretch"][1].get<double>();
    }
    const double maxTilt = veg.value("maxTiltDeg", 0.0) * 3.14159265358979 / 180.0;
    std::vector<std::vector<Mat4>> buckets;
    bool anyBiome = false;
    for (const Variant& v : variantList) anyBiome = anyBiome || v.biomeMask != 0 || v.coverReq >= 0;
    if (terrain.cover && (anyBiome || tag != "foliage")) {
        // BY BIOME (the ground-cover map): each placement picks among the variants that may grow
        // where it stands -- palms on the beach band, pines on the mountain -- and nothing grows
        // in the sea. Deterministic from the position.
        buckets.assign(variantList.size(), {});
        std::vector<std::size_t> fits;
        for (const Placement& pl : placements) {
            const double x = pl.position.x, z = pl.position.z, e = 0.8;
            const double gx = (groundAt(x + e, z) - groundAt(x - e, z)) / (2 * e), gz = (groundAt(x, z + e) - groundAt(x, z - e)) / (2 * e);
            const double gl = std::sqrt(1.0 + gx * gx + gz * gz);
            const Cover cv = terrain.cover->at(x, z, pl.position.y, 1.0 / gl, -gx / gl, -gz / gl);
            if (cv.biome == Biome::Sea) continue;
            if (terrain.hydro && terrain.hydro->isWet(x, z, 1.5)) continue;   // nor in rivers and lakes
            fits.clear();
            for (std::size_t vi = 0; vi < variantList.size(); ++vi)
                if (variantList[vi].biomeMask == 0 || (variantList[vi].biomeMask >> static_cast<uint32_t>(cv.biome) & 1u)) {
                    const int req = variantList[vi].coverReq;
                    const double w = req == 0 ? cv.grass : req == 1 ? cv.dirt : req == 2 ? cv.sand : req == 3 ? cv.rock + cv.snow : 1.0;
                    if (w < 0.3) continue;
                    if (const int gr = variantList[vi].groundReq; gr >= 0) {
                        const GroundCoverParams& gp = terrain.cover->params();
                        if (!gp.maps) continue;
                        const TerrainMapSample ms = gp.maps->at(x, z);
                        const double canopy = gp.forest ? forestCanopy(*gp.forest, gp.seaLevel, gp.maps.get(), x, z, pl.position.y,
                                                                       std::atan(std::sqrt(gx * gx + gz * gz)) * 57.2957795)
                                                        : 0.0;
                        const double keep = static_cast<double>((static_cast<uint32_t>(std::llround(x * 7.0)) * 2654435761u ^
                                                                 static_cast<uint32_t>(std::llround(z * 7.0)) * 40503u) & 1023u) / 1023.0;
                        bool ok = false;
                        if (gr == 0) ok = ms.scree > 0.3;
                        else if (gr == 1) ok = cv.rock > 0.4 && ms.convex > 0.1;
                        else if (gr == 2) ok = ms.soil > 0.5 && canopy < 0.2 && keep < 0.12;   // an erratic in the open
                        else ok = canopy > 0.5 && keep < 0.25;
                        if (!ok) continue;
                    }
                    fits.push_back(vi);
                }
            if (fits.empty()) continue;
            uint64_t h = static_cast<uint64_t>(std::llround(x * 16.0)) * 0x9E3779B97F4A7C15ull ^ static_cast<uint64_t>(std::llround(z * 16.0)) * 0xC2B2AE3D27D4EB4Full ^ vegSeed;
            h ^= h >> 31; h *= 0xBF58476D1CE4E5B9ull; h ^= h >> 29;
            buckets[fits[h % fits.size()]].push_back(
                Mat4::trs(pl.position, Quat::fromAxisAngle(Vec3(0, 1, 0), pl.yaw), Vec3(pl.scale, pl.scale, pl.scale)));
        }
    } else {
        buckets = bucketPlacementsBySpecies(placements, variantList.size(), vegSeed + 7u);
    }
    for (std::size_t si = 0; si < variantList.size(); ++si) {
        if (buckets[si].empty()) continue;

        std::map<std::pair<int, int>, std::vector<Mat4>> cells;
        const bool isRock = variantList[si].isRock;
        for (const Mat4& mIn : buckets[si]) {
            Mat4 m = mIn;
            // PER-INSTANCE VARIANCE + BEDDING (device: fields read uniform;
            // trees/rocks float or sink). Deterministic from the position hash.
            // Rocks: independent XZ/Y scale (squat boulders to tall outcrops)
            // and bed a third of their height into the ground. Trees: mild
            // extra scale jitter and root the trunk slightly below grade.
            const uint32_t hsh = static_cast<uint32_t>(
                (static_cast<int64_t>(m.m[0][3] * 8) * 73856093LL) ^
                (static_cast<int64_t>(m.m[2][3] * 8) * 19349663LL) ^ vegSeed);
            auto unit = [&](uint32_t salt) {
                const uint32_t x = lowbias32(hsh ^ (salt * 2654435761u));   // (hash.h)
                return (x & 0xFFFFFF) / 16777215.0;
            };
            if (isRock) {
                // ROCK FORMATIONS (device: "tall slats, boulders, or smaller
                // groupings ... around the foothills"): each accepted placement
                // becomes a FORMATION — a deterministic cluster whose members
                // share a family look. Rocks live in the FOOTHILLS; inside the
                // city shelf only the occasional park boulder survives.
                const double baseY = m.m[1][3];
                if (baseY < 20.0 && unit(9) > 0.12) continue;   // shelf: rare
                const double kindRoll = unit(11);
                int members; double sxzLo, sxzHi, syLo, syHi, spread;
                if (kindRoll < 0.22) {          // tall slats in a rough row
                    members = 3 + (int)(unit(12) * 3); sxzLo = 0.35; sxzHi = 0.6;
                    syLo = 1.8; syHi = 2.9; spread = 1.0;
                } else if (kindRoll < 0.55) {   // chunky boulder cluster
                    members = 2 + (int)(unit(12) * 3); sxzLo = 1.3; sxzHi = 2.5;
                    syLo = 0.8; syHi = 1.5; spread = 2.2;
                } else if (kindRoll < 0.80) {   // small scatter grouping
                    members = 4 + (int)(unit(12) * 3); sxzLo = 0.4; sxzHi = 0.8;
                    syLo = 0.4; syHi = 0.8; spread = 1.4;
                } else {                        // lone stone
                    members = 1; sxzLo = 0.7; sxzHi = 1.6; syLo = 0.6; syHi = 1.4;
                    spread = 0;
                }
                const double rowAng = unit(13) * 6.2831853;
                const Vec2 rowDir(std::cos(rowAng), std::sin(rowAng));
                for (int mi = 0; mi < members; ++mi) {
                    Mat4 mm = m;
                    const uint32_t ms = 100 + (uint32_t)mi * 17u;
                    const double sxz = sxzLo + (sxzHi - sxzLo) * unit(ms + 1);
                    const double sy = syLo + (syHi - syLo) * unit(ms + 2);
                    for (int r = 0; r < 3; ++r) {
                        mm.m[r][0] *= sxz; mm.m[r][2] *= sxz;
                        mm.m[r][1] *= sy;
                    }
                    // slats march along the row; clusters spread radially
                    Vec2 off(0, 0);
                    if (members > 1) {
                        if (kindRoll < 0.22)
                            off = rowDir * (spread * (mi - members * 0.5) +
                                            (unit(ms + 3) - 0.5) * 0.5);
                        else {
                            const double oa = unit(ms + 4) * 6.2831853;
                            const double orr = spread * (0.4 + 0.6 * unit(ms + 5));
                            off = Vec2(std::cos(oa), std::sin(oa)) * orr;
                        }
                    }
                    mm.m[0][3] += off.x;
                    mm.m[2][3] += off.y;
                    // A FORMATION MEMBER IS A PLACEMENT TOO. The cluster is grown from one
                    // accepted point and its members are thrown up to `spread` metres off it
                    // — 2.2 m for a boulder cluster — and nothing re-asked the keep-out, so a
                    // rock accepted just clear of the kerb put a member on the pavement.
                    // 57 of the lattice metro's 1373 scenery instances, the last of five
                    // separate reasons things stood in its roads.
                    // The TIGHT test, not scatter.exclude: `exclude` also covers every graded
                    // pad and block (it is a canopy allowance), and applying it here pruned 43%
                    // of the city's scenery. A formation member has to be off the ROAD, which is
                    // all that was ever wrong with it.
                    if (onRoad(*decks, mm.m[0][3], mm.m[2][3])) continue;
                    const double gy = groundAt(mm.m[0][3], mm.m[2][3]);
                    mm.m[1][3] = gy - 0.33 * sy * variantList[si].trunkHeight;
                    const int cx2 = (int)std::floor(mm.m[0][3] / vegCell);
                    const int cz2 = (int)std::floor(mm.m[2][3] / vegCell);
                    cells[{cx2, cz2}].push_back(mm);
                }
                continue;   // formation members already binned
            } else {
                const double s = 0.85 + 0.3 * unit(3);
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) m.m[r][c] *= s;
                // VARIETY (the flora plan): a height stretch of its own, so one variant stands
                // tall and narrow or short and wide, and a slight lean in a random direction.
                // Both off unless the block asks ("stretch": [lo, hi], "maxTiltDeg").
                if (stretchHi > stretchLo || stretchLo != 1.0) {
                    const double st = stretchLo + (stretchHi - stretchLo) * unit(21);
                    for (int r = 0; r < 3; ++r) m.m[r][1] *= st;
                }
                if (maxTilt > 0.0) {
                    const double dirA = unit(22) * 6.2831853, ang = maxTilt * unit(23);
                    const Mat4 tilt = Mat4::trs(Vec3(0, 0, 0), Quat::fromAxisAngle(Vec3(std::cos(dirA), 0, std::sin(dirA)), ang),
                                                Vec3(1, 1, 1));
                    const Real tx = m.m[0][3], ty = m.m[1][3], tz = m.m[2][3];
                    m.m[0][3] = m.m[1][3] = m.m[2][3] = 0;
                    m = tilt * m;
                    m.m[0][3] = tx; m.m[1][3] = ty; m.m[2][3] = tz;
                }
                // Bed the root ball below grade -- and by the SLOPE under it: across a trunk of
                // radius r on a slope of gradient g the ground falls r*g, and the lean adds its own.
                {
                    const double px = m.m[0][3], pz = m.m[2][3], e = 0.7;
                    const double sx = (groundAt(px + e, pz) - groundAt(px - e, pz)) / (2 * e);
                    const double sz = (groundAt(px, pz + e) - groundAt(px, pz - e)) / (2 * e);
                    const double grade = std::sqrt(sx * sx + sz * sz);
                    const double r = variantList[si].trunkRadius * std::sqrt(m.m[0][0] * m.m[0][0] + m.m[1][0] * m.m[1][0] + m.m[2][0] * m.m[2][0]);
                    m.m[1][3] -= 0.12 + r * (grade + std::tan(maxTilt)) * 1.2;
                    // stones: settle at an angle, a fraction of their height below grade
                    if (variantList[si].tiltDeg > 0.0) {
                        const double dirA = unit(31) * 6.2831853, ang = variantList[si].tiltDeg * 3.14159265 / 180.0 * unit(32);
                        const Mat4 tilt = Mat4::trs(Vec3(0, 0, 0), Quat::fromAxisAngle(Vec3(std::cos(dirA), 0, std::sin(dirA)), ang), Vec3(1, 1, 1));
                        const Real tx = m.m[0][3], ty = m.m[1][3], tz = m.m[2][3];
                        m.m[0][3] = m.m[1][3] = m.m[2][3] = 0;
                        m = tilt * m;
                        m.m[0][3] = tx; m.m[1][3] = ty; m.m[2][3] = tz;
                    }
                    if (variantList[si].bedFraction > 0.0) {
                        const double sy = std::sqrt(m.m[0][1] * m.m[0][1] + m.m[1][1] * m.m[1][1] + m.m[2][1] * m.m[2][1]);
                        m.m[1][3] -= variantList[si].bedFraction * variantList[si].trunkHeight * sy;
                    }
                }
                // (was -0.35: tuned when placement sampled a DIFFERENT surface
                // than the mesh — with the dilate-matched sample that much
                // bedding buried every trunk on flat ground)
            }
            const int cx = static_cast<int>(std::floor(m.m[0][3] / vegCell));
            const int cz = static_cast<int>(std::floor(m.m[2][3] / vegCell));
            cells[{cx, cz}].push_back(m);
        }
        for (const auto& [key, transforms] : cells) {
            // Coarse group bounds: centroid of instance origins + the spread
            // (the per-part mesh extent is added below).
            Vec3 centroid(0, 0, 0);
            for (const Mat4& m : transforms)
                centroid = centroid + Vec3(m.m[0][3], m.m[1][3], m.m[2][3]);
            centroid = centroid / static_cast<Real>(transforms.size());
            Real spread = 0;
            for (const Mat4& m : transforms)
                spread = std::max(spread,
                                  (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - centroid).length());

            for (const Part& part : variantList[si].parts) {
                InstanceGroup g;
                g.mesh = part.mesh;
                g.material = part.material;
                g.transforms = transforms;
                BoundingSphere mb = assets.meshBounds(g.mesh);
                g.boundsCenter = centroid;
                g.boundsRadius = spread + (mb.center.length() + mb.radius) *
                                              static_cast<Real>(scatter.maxScale);
                g.drawDistance = part.drawM > 0 ? part.drawM : vegDrawDistance;
                g.minDistance = part.minM;
                g.drawClass = engine::DrawClass::Scenery;
                g.renderLayer = engine::LayerFoliage;   // debug layer toggle
                world.add<InstanceGroup>(world.create(), g);
            }
        }
        const std::vector<Mat4>& transforms = buckets[si];

        // Per-trunk static capsule colliders (one body per instance) so you
        // bounce off forest trees. Cheap vs the bark triangle soup; the
        // InstanceGroups above stay render-only. No SourceSpec -> not serialized.
        const Variant& var = variantList[si];
        float colR = var.colliderRadius > 0.0f ? var.colliderRadius : var.trunkRadius;
        float colH = var.colliderHeight > 0.0f ? var.colliderHeight : var.trunkHeight;
        if (var.collide && colR > 1e-3f && colH > 1e-3f) {
            for (const Mat4& m : transforms) {
                Vec3 pos(m.m[0][3], m.m[1][3], m.m[2][3]);
                Real s = Vec3(m.m[0][0], m.m[1][0], m.m[2][0]).length();   // uniform
                float rr = colR * static_cast<float>(s);
                float hh = colH * static_cast<float>(s);

                Entity e = world.create();
                Transform t;
                t.position = Vec3(pos.x, pos.y + hh * 0.5, pos.z);
                world.add<Transform>(e, t);
                world.add<PrevTransform>(e, PrevTransform{t});

                Collider c;
                c.shape = ColliderShape::Capsule;
                c.radius = rr;
                c.halfHeight = std::max(0.0, hh * 0.5 - rr);
                c.friction = var.colliderFriction;
                world.add<Collider>(e, c);

                RigidBody rb;
                rb.motion = BodyMotion::Static;
                world.add<RigidBody>(e, rb);
            }
        }
    }
}

#ifdef RT_ENABLE_SCRIPTING
// Spawn drivable vehicles authored in Lua (ADR-0059). Each "vehicles" entry is
// either `{ "recipe": "sedan", "opts"... }` (-> vehicle.<recipe>(seed, {})) or a
// full `{ "script": "return vehicle.hatchback(seed, {...})" }`, plus a world
// `position` and optional `yaw` (degrees) and `seed`. The vehicles.lua library is
// loaded once into a procgen VM; VehicleSystem (when physics is on) then turns
// each into a Jolt vehicle the player can drive.
static void loadVehicles(const json& vehicles, World& world, AssetManager& assets,
                         const std::string& levelDir) {
    if (!vehicles.is_array() || vehicles.empty()) return;
    std::string lib = loadScriptCode("vehicles.lua", levelDir);
    if (const std::string p = resolveScriptPath("vehicles.lua", levelDir); !p.empty())
        g_loadedScriptFiles.push_back(p);
    if (lib.empty()) {
        LOG_WARN << "vehicles: assets/scripts/vehicles.lua not found";
        return;
    }
    ScriptVM vm;
    openProcgenLibrary(vm);
    openModuleLoader(vm, makeModuleSource(levelDir, &g_loadedScriptFiles));
    std::string err;
    if (!vm.doString(lib, &err)) {
        LOG_WARN << "vehicles.lua: " << err;
        return;
    }
    int index = 0;
    for (const auto& v : vehicles) {
        const int i = index++;
        std::string chunk;
        if (v.contains("script") && v["script"].is_string()) {
            chunk = v["script"].get<std::string>();
        } else {
            std::string recipe = v.value("recipe", std::string("sedan"));
            chunk = "return vehicle." + recipe + "(seed, {})";
        }
        uint32_t seed = static_cast<uint32_t>(v.value("seed", i + 1));
        VehicleSpec spec;
        if (!loadVehicleSpec(vm, chunk, seed, spec, &err)) {
            LOG_WARN << "vehicle[" << i << "]: " << err;
            continue;
        }
        Vec3 pos;
        if (v.contains("position") && v["position"].is_array() &&
            v["position"].size() == 3) {
            pos = Vec3(v["position"][0].get<double>(), v["position"][1].get<double>(),
                       v["position"][2].get<double>());
        }
        spawnVehicle(world, assets, spec, pos, v.value("yaw", 0.0));
    }
}
#endif

// Living-city lot growth (ADR-0066), shared by the TERRAIN PRE-PASS and the
// citysim build: the blocks' buildings must be grown BEFORE the terrain is
// meshed — every building stamps a flat graded pad into the ground (device:
// "the terrain should be flat under the building") — and the citysim section
// then spawns the exact same lots rather than growing them twice.
struct GrownLots {
    std::vector<engine::LotBuilding> lots;
    engine::LotPlanDebug plan;           // blocks + lots, for the debug overlay
    std::vector<RenderMesh> parts;       // grown geometry merged by PartId
    std::vector<RenderMesh> flatParts;   // the LOD1 twin (city-render-perf R2)
    std::vector<engine::TerrainFlatten> gradeFlatten;   // in-pass block grades
    bool grown = false;
    // Lots read from a bundle whose parts are stored per render cell (ADR-0084 B): parts/flatParts stay
    // empty and the spawner instantiates these sections one chunk at a time. `bundle` keeps the mapping alive.
    std::shared_ptr<engine::bundle::Bundle> bundle;
    std::vector<engine::lotcache::LotCellPart> cellParts;
};

// The authored player spawn (world XZ): engine::authoredSpawnXZ in lot_grow_setup.h — read from the RAW
// level json BEFORE any spawn-safety relocation (the lot pass flags the building beside it as enterable).

// `ground` grades the lot pads.
static GrownLots growCityLots(
    const engine::bundle::LevelInputs& inputs,
    const std::vector<engine::RoadEntity>& nets, const json& cs,
    const std::string& levelDir, const HeightField& ground,
    std::function<std::function<engine::Real(engine::Real, engine::Real, engine::Real)>(
        const std::vector<engine::TerrainFlatten>&)> groundWith = nullptr,
    double groundMeshCell = 0.0,
    const engine::Vec2* enterableAt = nullptr) {
    RT_PROFILE_ZONE_NAMED("growCityLots");
    GrownLots g;
    // ONE GROW (engine/city_grow.h): the rules — the parameters (ADR-0084 B), which blocks, the
    // streets a door faces, a built city's margin and paving datum — are engine::growCity, which is
    // what the `lots` producer runs headlessly and what the offline tracer runs. What stays HERE is
    // this host's caching: the level's bundle, read when its section is the one this build wants.
    // A warm load grows nothing, so the books are resolved (for the watch list) but never parsed.
    for (const std::string& p : engine::cityGrowScriptFiles(levelDir)) g_loadedScriptFiles.push_back(p);
    engine::CityGrowInputs gin;
    gin.citysim = engine::LotCitysim::of(cs);   // (the fields the lots key hashes: the bake grows the same city, ADR-0457)
    gin.levelDir = levelDir;
    gin.padGround = ground;
    gin.nets = &nets;
    gin.groundWith = std::move(groundWith);
    gin.groundMeshCell = groundMeshCell;
    gin.enterableAt = enterableAt;
#ifdef RT_ROADS_LANES
    if (!g_lanes.blocks.empty()) {
        // The lanes builder paved the whole city: its pavement's holes are the blocks, the road model's
        // streets are what a door faces, its kerb band is the pavement a door walks out to.
        gin.blocks = &g_lanes.blocks;
        gin.water = &g_lanes.water;
        gin.roads = &g_lanes.lotRoads;
        gin.pavedSidewalk = g_lanes.pavedSidewalk;
        gin.sidewalkTop = g_lanes.sidewalkTop;
        engine::NetLotResult r; bool fromBundle = false;
        const auto tl = std::chrono::steady_clock::now();
        auto since = [](const std::chrono::steady_clock::time_point& t) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); };
        // The lot pass's products come out of the level's bundle when the `lots` producer applies: the bundle
        // the city came from already holds them when both were baked together (one obtain per load, also under
        // RT_NOCACHE); otherwise they are obtained now — read, or baked with the city copied forward.
        if (const engine::bundle::BundleProducer* lotsProducer = engine::bundle::findProducer(engine::roads::lanes::kLotsProducerName);
            lotsProducer && lotsProducer->applies(g_lanes.inputs)) {
            std::string err, status;
            const std::string want = engine::bundle::hex16(lotsProducer->identity(g_lanes.inputs).key);
            // Per-cell parts stay in the bundle (no whole-part materialisation): the spawner reads each cell's
            // section when it makes the Renderable. A whole-part layout is read as before.
            auto readLots = [&](const std::shared_ptr<engine::bundle::Bundle>& b) {
                r = engine::NetLotResult(); g.cellParts.clear(); g.bundle.reset();
                const bool perCell = engine::lotcache::lotCellSize(*b, engine::roads::lanes::kLotsSectionPrefix) > 0.0;
                if (!engine::lotcache::readLotResult(*b, engine::roads::lanes::kLotsSectionPrefix, r, &err, /*withParts=*/!perCell)) return false;
                if (perCell && !engine::lotcache::listLotCellParts(*b, engine::roads::lanes::kLotsSectionPrefix, g.cellParts, &err)) return false;
                g.bundle = b; return true;
            };
            // The level's bundle, obtained ONCE per level (the road builder asks for the same
            // one) — but only READ here when its lots section is the one this build wants:
            // the memo hands back what is on disk, and a stale section has to be rebuilt.
            if (!g_lanes.bundle) g_lanes.bundle = engine::roads::lanes::levelCityBundle(g_lanes.inputs);
            if (g_lanes.bundle && engine::bundle::manifestProducer(g_lanes.bundle->manifest(), engine::roads::lanes::kLotsProducerName).value("key", std::string()) == want) {
                fromBundle = readLots(g_lanes.bundle);
                status = "from the city's bundle";
            }
            if (!fromBundle) {
                engine::bundle::Obtained o = engine::bundle::obtainForLevel(g_lanes.inputs, engine::roads::lanes::kLotsProducerName);
                status = o.status;
                if (o.bundle) fromBundle = readLots(o.bundle);
            }
            if (fromBundle) {
                LOG_INFO << "[lanelab] lots " << status << ": " << r.lots.size() << " buildings, " << r.plan.lots.size() << " lots, " << (g.cellParts.empty() ? std::to_string(r.parts.size()) + " whole parts" : std::to_string(g.cellParts.size()) + " cell parts") << ", read in " << since(tl) << " s";
                // A warm load grows nothing, so the grow's skyline lines never
                // print; the census is computed from the records instead.
                const engine::SkylineCensus sc = engine::skylineCensus(r.lots);
                LOG_INFO << sc.line();
                LOG_INFO << sc.districtsLine();
            }
            else LOG_WARN << "[lanelab] lots bundle unusable (" << (err.empty() ? status : err) << "); growing in place";
        }
        if (!fromBundle) {
            r = engine::NetLotResult(); g.cellParts.clear(); g.bundle.reset();
            // the roads the grow reads: the level's PLANNED road model's streets (the lots grow before the built model
            // is assembled, ADR-0476) and the drawn deck (gin.roads points at it)
            std::vector<std::string> notes;
            g_lanes.lotRoads = engine::roads::lanes::lotRoadInputs(engine::roads::lanes::levelPlannedRoadModels(g_lanes.inputs, &notes), g_lanes.deck);
            for (const std::string& n : notes) LOG_WARN << "[lanelab] the level's road model: " << n;
            r = engine::growCity(gin);
            LOG_INFO << "[lanelab] grown in place in " << since(tl) << " s";
        }
        // THE LOTS' PATHS, STATED ON THE ROAD MODEL OF THE CITY THEY GROW ON (ADR-0476): the model the loader publishes,
        // once a load
        {
            const std::vector<std::shared_ptr<engine::RoadModel>>& cities = lanesLevelRoads().cities;
            const int c = engine::roads::lanes::lotsCity(cities);
            if (c < 0 || !cities[static_cast<std::size_t>(c)] || cities[static_cast<std::size_t>(c)]->walkways.empty()) {
                const std::vector<engine::WalkwayProblem> faults = engine::roads::lanes::stateLotWalkways(cities, r.lots);
                LOG_INFO << "[lanelab] the lots' paths stated as walkways of city " << c << "'s road model: "
                         << (c >= 0 && cities[static_cast<std::size_t>(c)] ? cities[static_cast<std::size_t>(c)]->walkways.size() : 0);
                if (!faults.empty())
                    LOG_WARN << "[lanelab] " << faults.size() << " path faults: " << engine::roads::lanes::describeWalkwayProblems(faults);
            }
        }
        g.lots = std::move(r.lots); g.plan = std::move(r.plan); g.parts = std::move(r.parts); g.flatParts = std::move(r.flatParts); g.gradeFlatten = std::move(r.gradeFlatten); g.grown = true;
        return g;
    }
#endif
    // A city not built by the lanes builder grows its lots here, in place (no bundle).
    engine::NetLotResult r = engine::growCity(gin);
    g.lots = std::move(r.lots);
    g.plan = std::move(r.plan);
    g.parts = std::move(r.parts);
    g.flatParts = std::move(r.flatParts);
    g.gradeFlatten = std::move(r.gradeFlatten);
    g.grown = true;
    return g;
}

// THE CITY MAP (procgen/city/city_svg.h): everything the generators built,
// layered. Assembled here once the streets, lots, furniture plan and scatter
// exist; stored on the world (CityMap) so the viewer can write it any time
// (`citymap <path> [layers]`), and written at load for RT_CITY_SVG (all
// layers, or RT_CITY_SVG_LAYERS=roads,sidewalks,...) and RT_FURNITURE_SVG
// (the furniture-centric preset).
// ---- THE LEVEL'S ROAD MODEL, AS THE LABELLING READERS READ IT (ADR-0420) -------------------------------------------------
// The junctions to sign: every junction of every city's road model, with its named arms (road_model.h namedArmsAt).
static std::vector<engine::SignCorner> signCornersOf(const engine::LevelRoadModel* level) {
    std::vector<engine::SignCorner> out;
#ifdef RT_ROADS_LANES
    if (!level) return out;
    for (std::size_t c = 0; c < level->cities.size(); ++c) {
        if (!level->cities[c]) continue;
        const engine::RoadModel& m = *level->cities[c];
        for (std::size_t j = 0; j < m.junctions.size(); ++j) {
            engine::SignCorner corner;
            corner.city = static_cast<int>(c);
            corner.junction = static_cast<int>(j);
            for (const engine::NamedArm& a : engine::namedArmsAt(m, engine::ModelJunctionId(static_cast<uint32_t>(j))))
                corner.arms.push_back({a.arm, a.point, a.dir, m.streets[a.street.index].section.travelWidth() * 0.5, a.name});
            if (!corner.arms.empty()) out.push_back(std::move(corner));
        }
    }
#else
    (void)level;
#endif
    return out;
}
// Each blade of each sign, attached to the junction arm it names (the attachment kind the data gives the name signs).
static void attachSignBlades(engine::LevelRoadModel* level, const std::vector<engine::StreetSignPost>& posts) {
#ifdef RT_ROADS_LANES
    if (!level) return;
    const std::string kind = engine::attachmentKinds().use("name_sign");
    int refused = 0;
    std::string why;
    for (const engine::StreetSignPost& post : posts) {
        if (post.city < 0 || static_cast<std::size_t>(post.city) >= level->cities.size() || !level->cities[static_cast<std::size_t>(post.city)])
            continue;
        engine::RoadModel& m = *level->cities[static_cast<std::size_t>(post.city)];
        for (const engine::StreetSignBlade& b : post.blades) {
            engine::ModelAttachment a;
            a.kind = kind;
            a.junction = engine::ModelJunctionId(static_cast<uint32_t>(post.junction));
            a.arm = b.arm;
            a.text = b.name;
            a.at = Vec2(post.base.x, post.base.z);
            if (!engine::attach(m, a, &why)) ++refused;
        }
    }
    if (refused) LOG_WARN << "[signs] " << refused << " sign blades not attached to the road model: " << why;
#else
    (void)level;
    (void)posts;
#endif
}
// A model arm's key (street_furniture.h packFurnitureArm) back to its city, junction and arm.
static engine::LevelRoadModel::Place unpackArm(int64_t k) {
    engine::LevelRoadModel::Place a;
    a.city = static_cast<int>(k >> 40);
    a.junction = static_cast<int>((k >> 16) & 0xFFFFFF);
    a.arm = static_cast<int>(k & 0xFFFF);
    return a;
}
// Each signal pole and its head attached to the arm it governs, each lamp to the street it lights (ADR-0421): the street it
// was planted along.
static void attachFurniture(engine::LevelRoadModel* level, const engine::StreetFurniturePlan& plan) {
#ifdef RT_ROADS_LANES
    if (!level) return;
    const engine::AttachmentKinds& kinds = engine::attachmentKinds();
    int poles = 0, lamps = 0, refused = 0, untiedLamps = 0;
    std::string why;
    for (const engine::SignalSpot& s : plan.signals) {
        if (s.arm < 0) continue;
        const engine::LevelRoadModel::Place a = unpackArm(s.arm);
        if (a.city < 0 || static_cast<std::size_t>(a.city) >= level->cities.size() || !level->cities[static_cast<std::size_t>(a.city)]) continue;
        engine::RoadModel& m = *level->cities[static_cast<std::size_t>(a.city)];
        for (const char* role : {"signal_pole", "signal_head"}) {
            engine::ModelAttachment at;
            at.kind = kinds.use(role);
            at.junction = engine::ModelJunctionId(static_cast<uint32_t>(a.junction));
            at.arm = a.arm;
            at.at = Vec2(s.base.x, s.base.z);
            if (!engine::attach(m, at, &why)) ++refused;
        }
        ++poles;
    }
    for (std::size_t i = 0; i < plan.lampBases.size(); ++i) {
        const Vec3& b = plan.lampBases[i];
        const engine::LampStreet L = i < plan.lampStreets.size() ? plan.lampStreets[i] : engine::LampStreet{};
        if (L.street < 0 || L.city < 0 || static_cast<std::size_t>(L.city) >= level->cities.size() ||
            !level->cities[static_cast<std::size_t>(L.city)]) {
            ++untiedLamps;
            continue;
        }
        engine::ModelAttachment at;
        at.kind = kinds.use("street_lamp");
        at.street = engine::ModelStreetId(static_cast<uint32_t>(L.street));
        at.at = Vec2(b.x, b.z);
        if (engine::attach(*level->cities[static_cast<std::size_t>(L.city)], at, &why)) ++lamps;
        else ++refused;
    }
    LOG_INFO << "[furniture] attached to the road model: " << poles << " signal poles and their heads (to their arms), "
             << lamps << " lamps (to their streets; " << untiedLamps << " lamps on no street)";
    if (refused) LOG_WARN << "[furniture] " << refused << " attachments refused: " << why;
#else
    (void)level; (void)plan;
#endif
}
#ifdef RT_ROADS_LANES
// THE SIGNS THAT FOLLOW FROM THE ROAD'S FACTS (ADR-0424): each city's, placed by the `sign` rows of
// assets/data/road_attachments.json over its road model (control_signs.h), clear of the drawn carriageway and of what
// stands already (the signal poles).
struct CityControlSigns {
    int city = -1;
    engine::ControlSignPlan plan;
};
static std::vector<CityControlSigns> planControlSignsOf(const engine::LevelRoadModel* level,
                                                        const std::function<Real(const Vec2&)>& carriagewayDepth,
                                                        const std::vector<Vec2>& standing) {
    std::vector<CityControlSigns> out;
    if (!level) return out;
    std::vector<std::string> problems;
    const std::vector<engine::ControlSignRule> rules = engine::controlSignRules(engine::attachmentKinds(), &problems);
    for (const std::string& p : problems) LOG_WARN << "[signs] " << p;
    if (rules.empty()) return out;
    std::map<std::string, int> placed, refused;
    std::vector<std::string> notes;
    for (std::size_t c = 0; c < level->cities.size(); ++c) {
        if (!level->cities[c]) continue;
        CityControlSigns cs;
        cs.city = static_cast<int>(c);
        cs.plan = engine::placeControlSigns(*level->cities[c], rules, carriagewayDepth, standing);
        for (const std::pair<const std::string, int>& kv : cs.plan.placed) placed[kv.first] += kv.second;
        for (const std::pair<const std::string, int>& kv : cs.plan.refused) refused[kv.first] += kv.second;
        notes.insert(notes.end(), cs.plan.notes.begin(), cs.plan.notes.end());
        out.push_back(std::move(cs));
    }
    std::string said;
    for (const engine::ControlSignRule& r : rules)
        said += (said.empty() ? "" : ", ") + std::to_string(placed[r.kind]) + " " + r.kind + " (" + std::to_string(refused[r.kind]) + " not placed)";
    LOG_INFO << "[signs] the signs that follow from the road's facts (ADR-0424): " << said;
    for (std::size_t i = 0; i < notes.size() && i < 12; ++i) LOG_INFO << "[signs]   not placed: " << notes[i];
    return out;
}
// WHAT GIVES WAY TO THEM (the placement policy's priority: law and safety first): a lamp, street tree or kerb prop whose
// foot is within a sign's keeps_clear is not planted.
static void clearRoomForSigns(engine::StreetFurniturePlan& plan, const std::vector<CityControlSigns>& signs) {
    auto nearSign = [&](const Vec3& p) {
        for (const CityControlSigns& cs : signs)
            for (const engine::PlacedSign& s : cs.plan.signs)
                if ((Vec2(p.x, p.z) - s.at).length() < s.keepsClear) return true;
        return false;
    };
    std::size_t lamps = 0;
    for (std::size_t i = plan.lampBases.size(); i-- > 0;)
        if (nearSign(plan.lampBases[i])) {
            plan.lampBases.erase(plan.lampBases.begin() + static_cast<std::ptrdiff_t>(i));
            if (i < plan.lampHeads.size()) plan.lampHeads.erase(plan.lampHeads.begin() + static_cast<std::ptrdiff_t>(i));
            if (i < plan.lampStreets.size()) plan.lampStreets.erase(plan.lampStreets.begin() + static_cast<std::ptrdiff_t>(i));
            ++lamps;
        }
    const std::size_t trees = plan.trees.size(), props = plan.props.size();
    plan.trees.erase(std::remove_if(plan.trees.begin(), plan.trees.end(), [&](const engine::StreetTree& t) { return nearSign(t.base); }),
                     plan.trees.end());
    plan.props.erase(std::remove_if(plan.props.begin(), plan.props.end(), [&](const engine::KerbProp& k) { return nearSign(k.base); }),
                     plan.props.end());
    if (lamps || trees != plan.trees.size() || props != plan.props.size())
        LOG_INFO << "[signs] gave the signs room: " << lamps << " lamps, " << (trees - plan.trees.size()) << " street trees, "
                 << (props - plan.props.size()) << " kerb props not planted";
}
// Each sign attached to the arm it stands at.
static void attachControlSigns(engine::LevelRoadModel* level, const std::vector<CityControlSigns>& signs) {
    if (!level) return;
    int refused = 0;
    std::string why;
    for (const CityControlSigns& cs : signs) {
        if (cs.city < 0 || static_cast<std::size_t>(cs.city) >= level->cities.size() || !level->cities[static_cast<std::size_t>(cs.city)]) continue;
        engine::RoadModel& m = *level->cities[static_cast<std::size_t>(cs.city)];
        for (const engine::PlacedSign& s : cs.plan.signs) {
            engine::ModelAttachment a;
            a.kind = s.kind;
            a.junction = engine::ModelJunctionId(static_cast<uint32_t>(s.junction));
            a.arm = s.arm;
            a.at = s.at;
            if (!engine::attach(m, a, &why)) ++refused;
        }
    }
    if (refused) LOG_WARN << "[signs] " << refused << " signs not attached to the road model: " << why;
}
// RT_SIGN_DUMP=<file>: every sign placed (its kind, junction, arm, where, which way it faces, its look) and every one not.
static void dumpControlSigns(const engine::LevelRoadModel* level, const std::vector<CityControlSigns>& signs, const char* path) {
    nlohmann::json d;
    d["signs"] = nlohmann::json::array();
    d["not_placed"] = nlohmann::json::array();
    for (const CityControlSigns& cs : signs) {
        for (const engine::PlacedSign& s : cs.plan.signs) {
            const engine::ModelJunction* J = level ? level->junctionAt(cs.city, s.junction) : nullptr;
            d["signs"].push_back({{"city", cs.city}, {"kind", s.kind}, {"junction", J ? J->id : std::string()},
                                  {"control", J ? J->control : std::string()}, {"arm", s.arm},
                                  {"road", J ? J->arms[static_cast<std::size_t>(s.arm)].road : std::string()},
                                  {"at", {s.at.x, s.at.y}}, {"face", {s.face.x, s.face.y}}, {"reader", s.reader}, {"look", s.look}});
        }
        for (const std::string& n : cs.plan.notes) d["not_placed"].push_back(n);
    }
    std::ofstream(path) << d.dump(1) << "\n";
}
#endif
#if defined(RT_ROADS_LANES) && defined(RT_ENABLE_SCRIPTING)
// DRAWN BY THE SIGN KIT (sign_kit.h): one request per distinct look, built once (faces into atlas pages, the models from
// the catalogue), each part instanced at every sign of that look, a group per part per 280 m cell. Each sign's model frame
// (x the reader's right, y up, z toward the reader) is turned so z is its face's way, its post's foot on `ground`.
static void drawControlSigns(World& world, Renderer& renderer, AssetManager& assets, const std::vector<CityControlSigns>& signs,
                             const std::function<Real(Real, Real)>& ground, const std::string& levelDir, double drawDistance,
                             const std::function<void(InstanceGroup&, Real)>& groupBounds) {
    std::vector<std::string> lookKeys;
    std::vector<nlohmann::json> requests;
    std::vector<std::vector<Mat4>> placed;   // per look: each sign's transform
    for (const CityControlSigns& cs : signs)
        for (const engine::PlacedSign& s : cs.plan.signs) {
            const std::string key = s.look.dump();
            std::size_t i = std::find(lookKeys.begin(), lookKeys.end(), key) - lookKeys.begin();
            if (i == lookKeys.size()) {
                lookKeys.push_back(key);
                requests.push_back(s.look);
                placed.emplace_back();
            }
            const Real y = ground ? ground(s.at.x, s.at.y) : Real(0);
            placed[i].push_back(Mat4::translate(s.at.x, y, s.at.y) * Mat4::rotateY(std::atan2(s.face.x, s.face.y)));
        }
    if (requests.empty()) return;
    const engine::Font* font = engine::signFont();
    if (!font) { LOG_WARN << "[signs] no sign font: the control signs are not drawn"; return; }
    engine::SignKit kit;
    std::string err;
    engine::SignKitBuild build;
    if (!kit.load("signs_us.lua", levelDir, &err) || !kit.build(requests, *font, build, &err)) {
        LOG_WARN << "[signs] the sign kit: " << err << " -- the control signs are not drawn";
        return;
    }
    std::vector<TextureHandle> pages;
    for (const engine::TextImage& pg : build.pages) pages.push_back(renderer.uploadTexture(pg.w, pg.h, 4, pg.rgba.data()));
    constexpr Real kCell = 280.0;
    std::size_t groups = 0;
    for (std::size_t i = 0; i < requests.size() && i < build.models.size(); ++i) {
        std::map<std::pair<int, int>, std::vector<Mat4>> cells;
        for (const Mat4& m : placed[i])
            cells[{static_cast<int>(std::floor(m.m[0][3] / kCell)), static_cast<int>(std::floor(m.m[2][3] / kCell))}].push_back(m);
        const engine::SignModel& model = build.models[i];
        for (std::size_t p = 0; p < model.parts.size(); ++p) {
            const engine::SignModelPart& part = model.parts[p];
            if (part.mesh.vertices.empty()) continue;
            const MeshHandle mesh = assets.acquireMesh(part.mesh, "roads:controlsign:" + std::to_string(i) + ":" + std::to_string(p));
            for (const std::pair<const std::pair<int, int>, std::vector<Mat4>>& cell : cells) {
                InstanceGroup g;
                g.mesh = mesh;
                g.material.albedo = Vec3(1, 1, 1);   // the colour rides the verts (the kit paints them), the face the page
                g.material.metallic = part.material.metallic;
                g.material.roughness = part.material.roughness;
                if (part.page >= 0 && static_cast<std::size_t>(part.page) < pages.size())
                    g.material.albedoMap = pages[static_cast<std::size_t>(part.page)];
                g.transforms = cell.second;
                groupBounds(g, 4.0);
                g.drawDistance = drawDistance;
                g.drawClass = engine::DrawClass::Furniture;
                world.add<InstanceGroup>(world.create(), g);
                ++groups;
            }
        }
    }
    LOG_INFO << "[signs] drawn by the sign kit: " << requests.size() << " looks, " << build.pages.size() << " atlas page(s), "
             << groups << " instance groups";
}
#endif
// How many named streets the level has: distinct names, city by city (a name is a run of the model's streets).
static std::size_t namedStreetCount(const engine::LevelRoadModel* level) {
    std::size_t n = 0;
#ifdef RT_ROADS_LANES
    if (level)
        for (const std::shared_ptr<engine::RoadModel>& m : level->cities) {
            if (!m) continue;
            std::set<std::string> names;
            for (std::size_t s = 0; s < m->streets.size(); ++s) {
                const std::string name = engine::streetName(*m, engine::ModelStreetId(static_cast<uint32_t>(s)));
                if (!name.empty()) names.insert(name);
            }
            n += names.size();
        }
#else
    (void)level;
#endif
    return n;
}
// Every named street as JSON: {"streets": [{"city", "id", "name", "line": [[x, z], ...]}]}.
static nlohmann::json namedStreetsJson(const engine::LevelRoadModel* level) {
    nlohmann::json d;
    d["streets"] = nlohmann::json::array();
#ifdef RT_ROADS_LANES
    if (level)
        for (std::size_t c = 0; c < level->cities.size(); ++c) {
            if (!level->cities[c]) continue;
            const engine::RoadModel& m = *level->cities[c];
            for (std::size_t s = 0; s < m.streets.size(); ++s) {
                const std::string name = engine::streetName(m, engine::ModelStreetId(static_cast<uint32_t>(s)));
                if (name.empty()) continue;
                nlohmann::json line = nlohmann::json::array();
                for (const Vec2& q : m.centreLine(m.streets[s].line)) line.push_back({q.x, q.y});
                d["streets"].push_back({{"city", c}, {"id", m.streets[s].id}, {"name", name}, {"line", line}});
            }
        }
#else
    (void)level;
#endif
    return d;
}
// The map's streets and junctions: copied from the level's road model (numbers only).
static void mapStreetsOf(const engine::LevelRoadModel* level, engine::CityMapData& map) {
#ifdef RT_ROADS_LANES
    if (!level) return;
    for (const std::shared_ptr<engine::RoadModel>& mp : level->cities) {
        if (!mp) continue;
        const engine::RoadModel& m = *mp;
        for (std::size_t s = 0; s < m.streets.size(); ++s) {
            const engine::ModelStreet& S = m.streets[s];
            engine::CityMapData::Street ms;
            ms.line = m.centreLine(S.line);
            ms.width = S.section.travelWidth();
            ms.klass = S.section.klass;
            ms.track = S.section.track;
            ms.footway = S.section.footway;
            ms.name = engine::streetName(m, engine::ModelStreetId(static_cast<uint32_t>(s)));
            map.streets.push_back(std::move(ms));
        }
        for (const engine::ModelJunction& J : m.junctions) map.junctions.push_back(J.at);
    }
#else
    (void)level;
    (void)map;
#endif
}

static std::shared_ptr<engine::CityMapData> assembleCityMap(
        World& world, const engine::StreetFurniturePlan& plan, double hubRadius) {
    auto m = std::make_shared<engine::CityMapData>();
    {
        const engine::LevelRoadModel* roadModel = nullptr;
        world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& rm) { if (!roadModel) roadModel = &rm; });
        mapStreetsOf(roadModel, *m);
        // Each model junction LIT by its stated control (junctionLit, ADR-0421: what the city does, drawn), in
        // mapStreetsOf's order (city by city)
        m->junctionLit.assign(m->junctions.size(), 0);
#ifdef RT_ROADS_LANES
        if (roadModel) {
            std::size_t i = 0;
            for (const std::shared_ptr<engine::RoadModel>& mp : roadModel->cities) {
                if (!mp) continue;
                for (const engine::ModelJunction& J : mp->junctions) {
                    if (i < m->junctionLit.size()) m->junctionLit[i] = engine::junctionLit(J) ? 1 : 0;
                    ++i;
                }
            }
        }
#endif
#ifdef RT_ROADS_LANES
        // EACH JUNCTION'S CONTROL (ADR-0422), as the road file states it -- or, for a comparison picture only,
        // RT_MAP_JUNCTION_CONTROLS=<json>: a list of {id, policy} (`city_plan controls ... --compare-json`), drawn in its
        // place. Colours: road_attachments.json controls.map. The map alone reads them.
        if (roadModel && roadModel->controlsStated()) {
            std::map<std::string, std::string> shown;
            if (const char* over = std::getenv("RT_MAP_JUNCTION_CONTROLS")) {
                std::ifstream in(over);
                nlohmann::json list;
                try { in >> list; } catch (const std::exception&) { list = nlohmann::json::array(); }
                for (const nlohmann::json& e : list)
                    if (e.contains("id") && e.contains("policy")) shown[e["id"].get<std::string>()] = e["policy"].get<std::string>();
                m->controlsFrom = "under the placement policy, " + std::filesystem::path(over).filename().string();
            } else {
                m->controlsFrom = "as the road file states them";
            }
            for (const std::shared_ptr<engine::RoadModel>& mp : roadModel->cities) {
                if (!mp) continue;
                for (const engine::ModelJunction& J : mp->junctions) {
                    const std::map<std::string, std::string>::const_iterator it = shown.find(J.id);
                    m->junctionControl.push_back(std::getenv("RT_MAP_JUNCTION_CONTROLS") ? (it == shown.end() ? std::string("(no policy match)") : it->second)
                                                                                        : J.control);
                }
            }
            nlohmann::json kinds;
            std::ifstream kf(engine::assetPath("assets/data/road_attachments.json"));
            try { kf >> kinds; } catch (const std::exception&) { kinds = nlohmann::json(); }
            if (kinds.contains("controls") && kinds["controls"].contains("map")) {
                const nlohmann::json& colours = kinds["controls"]["map"];
                for (nlohmann::json::const_iterator kc = colours.begin(); kc != colours.end(); ++kc)
                    if (kc.value().is_string() && kc.key().rfind('_', 0) != 0) m->controlColours.emplace_back(kc.key(), kc.value().get<std::string>());
            }
        }
#endif
    }
    m->furniture = plan;
    m->hubRadius = hubRadius;
    world.each<engine::RoadBandDebug>([&](Entity, engine::RoadBandDebug& b) {
        m->curbLoops.insert(m->curbLoops.end(), b.loops.begin(), b.loops.end());
        m->mouthGaps.insert(m->mouthGaps.end(), b.mouthGaps.begin(), b.mouthGaps.end());
        m->sidewalkWidth = std::max(m->sidewalkWidth, static_cast<double>(b.sidewalkWidth));
    });
    world.each<engine::CityPlanDebug>([&](Entity, engine::CityPlanDebug& d) {
        m->blocks.insert(m->blocks.end(), d.blocks.begin(), d.blocks.end());
        m->lots.insert(m->lots.end(), d.lots.begin(), d.lots.end());
        for (const engine::CityPlanDebug::Prism& pr : d.prisms)
            m->buildings.push_back({pr.plan, pr.district, pr.type});
    });
    world.each<engine::AuthoredPlace>([&](Entity, engine::AuthoredPlace& p) {
        m->places.push_back({engine::Vec2(p.x, p.z), p.type, p.name});
    });
    world.each<engine::CityBuildings>([&](Entity, engine::CityBuildings& cb) {
        for (const engine::BuildingRecord& r : cb.records)
            for (const engine::DoorSpec& d : r.doors)
                m->doors.push_back({d.foot, d.normal, r.enterable});
    });
    world.each<engine::InstanceGroup>([&](Entity, engine::InstanceGroup& g) {
        engine::CityMapData::ObjectKind kind;
        if (g.drawClass == engine::DrawClass::Scenery) kind = engine::CityMapData::ObjectKind::Scenery;
        else if (g.drawClass == engine::DrawClass::Furniture) kind = engine::CityMapData::ObjectKind::Furniture;
        else return;
        for (const Mat4& t : g.transforms)
            m->objects.push_back({engine::Vec2(t.m[0][3], t.m[2][3]), kind});
    });
    return m;
}

const std::vector<std::string>& LevelLoader::lastLoadedScriptFiles() {
    return g_loadedScriptFiles;
}

static LevelLoader::GroundProbeReport g_groundProbeReport;
const LevelLoader::GroundProbeReport& LevelLoader::lastGroundProbeReport() {
    return g_groundProbeReport;
}
static LevelLoader::PokeReport g_pokeReport;
const LevelLoader::PokeReport& LevelLoader::lastPokeReport() {
    return g_pokeReport;
}

// ELEVATION MAPS (RT_ELEVATION_MAP=<prefix>): top-down heightmaps from an
// INDEPENDENT probe grid — not the flatten set, not the road samples, not the
// CDLOD vertices — so "how the terrain changed" can be SEEN, not inferred.
// Four surfaces per probe: natural (the base relief the roads were solved
// against), the final analytic ground (every stamp applied), the finest tile's
// own bilinear interpolation (what is drawn), and — once the earthwork field
// exists — the displacement alone. Written as PNGs sharing the citymap's
// world extent (x right, z down, same as the SVG viewBox) so they overlay
// pixel-exact, plus a JSON sidecar with the extent, cell and scales. Device:
// "something akin to an elevation map so we can see the base terrain and how
// the terrain changed ... a top down way to debug the landscape."
namespace {
struct ElevationSurface {
    const char* name;
    std::function<double(double, double)> at;
};
void writeElevationMaps(const std::string& prefix, double half, double cell,
                        const std::vector<ElevationSurface>& surfaces,
                        const std::vector<std::vector<Vec2>>& polylines,
                        bool hasMark, double markX, double markZ) {
    const int n = std::max(2, static_cast<int>(std::ceil(2.0 * half / cell)) + 1);
    const double minX = -half, minZ = -half;
    const std::size_t N = static_cast<std::size_t>(n) * n;
    std::vector<std::vector<double>> H(surfaces.size(), std::vector<double>(N));
    for (std::size_t s = 0; s < surfaces.size(); ++s)
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                H[s][static_cast<std::size_t>(j) * n + i] =
                    surfaces[s].at(minX + i * cell, minZ + j * cell);
    auto idx = [&](int i, int j) {
        i = std::max(0, std::min(n - 1, i));
        j = std::max(0, std::min(n - 1, j));
        return static_cast<std::size_t>(j) * n + i;
    };
    // Shared height range across the absolute surfaces so they compare.
    double lo = 1e300, hi = -1e300;
    for (std::size_t s = 0; s < surfaces.size(); ++s)
        for (double v : H[s]) { lo = std::min(lo, v); hi = std::max(hi, v); }
    const double span = std::max(1e-6, hi - lo);
    auto overlay = [&](std::vector<unsigned char>& rgb) {
        auto plot = [&](int i, int j, unsigned char r, unsigned char g, unsigned char b) {
            if (i < 0 || j < 0 || i >= n || j >= n) return;
            unsigned char* p = &rgb[(static_cast<std::size_t>(j) * n + i) * 3];
            p[0] = r; p[1] = g; p[2] = b;
        };
        for (const auto& pl : polylines)
            for (std::size_t k = 0; k + 1 < pl.size(); ++k) {
                const double x0 = (pl[k].x - minX) / cell, z0 = (pl[k].y - minZ) / cell;
                const double x1 = (pl[k + 1].x - minX) / cell, z1 = (pl[k + 1].y - minZ) / cell;
                const int steps = std::max(1, static_cast<int>(std::ceil(
                    std::max(std::fabs(x1 - x0), std::fabs(z1 - z0)))));
                for (int t = 0; t <= steps; ++t) {
                    const double f = static_cast<double>(t) / steps;
                    plot(static_cast<int>(std::lround(x0 + (x1 - x0) * f)),
                         static_cast<int>(std::lround(z0 + (z1 - z0) * f)), 20, 20, 20);
                }
            }
        if (hasMark) {
            const int mi = static_cast<int>(std::lround((markX - minX) / cell));
            const int mj = static_cast<int>(std::lround((markZ - minZ) / cell));
            for (int d = -6; d <= 6; ++d) {
                plot(mi + d, mj, 255, 0, 255);
                plot(mi, mj + d, 255, 0, 255);
            }
        }
    };
    // Absolute surfaces: greyscale height with a NW hillshade so relief reads.
    for (std::size_t s = 0; s < surfaces.size(); ++s) {
        std::vector<unsigned char> rgb(N * 3);
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double h = H[s][idx(i, j)];
                const double dx = (H[s][idx(i + 1, j)] - H[s][idx(i - 1, j)]) / (2 * cell);
                const double dz = (H[s][idx(i, j + 1)] - H[s][idx(i, j - 1)]) / (2 * cell);
                // normal (-dx, 1, -dz), light from the NW and above
                const double nl = (dx * 0.5 + 1.0 * 0.7 + dz * 0.5) /
                                  std::sqrt(dx * dx + 1.0 + dz * dz);
                const double shade = 0.55 + 0.45 * std::max(0.0, nl);
                const double g = (40.0 + 200.0 * (h - lo) / span) * shade;
                const unsigned char v = static_cast<unsigned char>(
                    std::max(0.0, std::min(255.0, g)));
                unsigned char* p = &rgb[idx(i, j) * 3];
                p[0] = v; p[1] = v; p[2] = v;
            }
        overlay(rgb);
        const std::string path = prefix + "_" + surfaces[s].name + ".png";
        stbi_write_png(path.c_str(), n, n, 3, rgb.data(), n * 3);
    }
    // Differences against the FIRST surface (natural): signed, diverging —
    // blue = lowered (cut), red = raised (fill) — scaled to the max |d|.
    std::vector<double> diffScale(surfaces.size(), 0.0);
    std::vector<std::pair<double, double>> diffWorstAt(surfaces.size(), {0, 0});
    for (std::size_t s = 1; s < surfaces.size(); ++s) {
        double mx = 0; int mi = 0, mj = 0;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double d = H[s][idx(i, j)] - H[0][idx(i, j)];
                if (std::fabs(d) > mx) { mx = std::fabs(d); mi = i; mj = j; }
            }
        diffScale[s] = mx;
        diffWorstAt[s] = {minX + mi * cell, minZ + mj * cell};
        const double sc = std::max(1e-6, mx);
        std::vector<unsigned char> rgb(N * 3);
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const double d = (H[s][idx(i, j)] - H[0][idx(i, j)]) / sc;   // -1..1
                const double a = std::min(1.0, std::fabs(d));
                unsigned char* p = &rgb[idx(i, j) * 3];
                if (d >= 0) {   // raised: white -> red
                    p[0] = 255; p[1] = static_cast<unsigned char>(255 * (1 - a));
                    p[2] = static_cast<unsigned char>(255 * (1 - a));
                } else {        // lowered: white -> blue
                    p[0] = static_cast<unsigned char>(255 * (1 - a));
                    p[1] = static_cast<unsigned char>(255 * (1 - a)); p[2] = 255;
                }
            }
        overlay(rgb);
        const std::string path = prefix + "_" + surfaces[s].name + "_minus_" +
                                 surfaces[0].name + ".png";
        stbi_write_png(path.c_str(), n, n, 3, rgb.data(), n * 3);
    }
    std::ofstream js(prefix + ".json");
    js << "{ \"minX\": " << minX << ", \"minZ\": " << minZ << ", \"cell\": " << cell
       << ", \"size\": " << n << ", \"heightLo\": " << lo << ", \"heightHi\": " << hi
       << ", \"surfaces\": [";
    for (std::size_t s = 0; s < surfaces.size(); ++s)
        js << (s ? ", " : "") << "{ \"name\": \"" << surfaces[s].name
           << "\", \"diffScale\": " << diffScale[s] << ", \"diffWorstX\": "
           << diffWorstAt[s].first << ", \"diffWorstZ\": " << diffWorstAt[s].second << " }";
    js << "] }\n";
    // THE BANK CENSUS: how steep is the ground beside the roads? Cells within
    // 20 m of any road centreline whose slope exceeds 40% — the "cliff" gate
    // for the earthwork field (a fixed 8 m feather absorbing a metres-high
    // disagreement is exactly a >40% bank). Per surface, so natural / final /
    // drawn / earthworked can be compared on the same probes.
    {
        const int reachCells = std::max(1, static_cast<int>(std::ceil(20.0 / cell)));
        std::vector<unsigned char> nearRoad(N, 0);
        for (const auto& pl : polylines)
            for (std::size_t k = 0; k + 1 < pl.size(); ++k) {
                const double x0 = (pl[k].x - minX) / cell, z0 = (pl[k].y - minZ) / cell;
                const double x1 = (pl[k + 1].x - minX) / cell, z1 = (pl[k + 1].y - minZ) / cell;
                const int steps = std::max(1, static_cast<int>(std::ceil(
                    std::max(std::fabs(x1 - x0), std::fabs(z1 - z0)))));
                for (int t = 0; t <= steps; ++t) {
                    const double f = static_cast<double>(t) / steps;
                    const int ci = static_cast<int>(std::lround(x0 + (x1 - x0) * f));
                    const int cj = static_cast<int>(std::lround(z0 + (z1 - z0) * f));
                    for (int dj = -reachCells; dj <= reachCells; ++dj)
                        for (int di = -reachCells; di <= reachCells; ++di) {
                            if (di * di + dj * dj > reachCells * reachCells) continue;
                            const int i = ci + di, j = cj + dj;
                            if (i >= 0 && j >= 0 && i < n && j < n) nearRoad[idx(i, j)] = 1;
                        }
                }
            }
        std::ostringstream bank;
        bank << "[bank-census] within 20 m of a road, cells over 40% slope:";
        for (std::size_t s = 0; s < surfaces.size(); ++s) {
            long over = 0, total = 0;
            double worst = 0, wx = 0, wz = 0;
            for (int j = 1; j + 1 < n; ++j)
                for (int i = 1; i + 1 < n; ++i) {
                    if (!nearRoad[idx(i, j)]) continue;
                    ++total;
                    const double dx = (H[s][idx(i + 1, j)] - H[s][idx(i - 1, j)]) / (2 * cell);
                    const double dz = (H[s][idx(i, j + 1)] - H[s][idx(i, j - 1)]) / (2 * cell);
                    const double slope = std::sqrt(dx * dx + dz * dz);
                    if (slope > 0.40) ++over;
                    if (slope > worst) { worst = slope; wx = minX + i * cell; wz = minZ + j * cell; }
                }
            bank << " " << surfaces[s].name << " " << over << "/" << total
                 << " (worst " << static_cast<int>(worst * 100) << "% at " << wx << "," << wz << ")";
        }
        LOG_INFO << bank.str();
    }
    std::ostringstream summary;
    summary << "[elevation-map] cell=" << cell << " size=" << n << "x" << n
            << " heights [" << lo << ", " << hi << "]";
    for (std::size_t s = 1; s < surfaces.size(); ++s)
        summary << " | " << surfaces[s].name << "-" << surfaces[0].name
                << " max |d| " << diffScale[s] << " m at (" << diffWorstAt[s].first
                << "," << diffWorstAt[s].second << ")";
    summary << " -> " << prefix << "_*.png";
    LOG_INFO << summary.str();
}
}  // namespace

// THE SHOP SIGN BOARDS of a set, lettered into atlas pages and merged per 200 m cell (storefronts stage 2): the shops'
// fascias, and the adverts on the bus shelters (ADR-0575). `glow`: how bright they light at night; `cellNo` counts the
// cells made, across sets.
static engine::ShopSignAtlas placeShopSignSet(World& world, Renderer& renderer, AssetManager& assets,
                                              const std::vector<engine::ShopSign>& set, const engine::Font& face,
                                              const engine::Font* tube, double glow, int& cellNo) {
    if (set.empty()) return engine::ShopSignAtlas{};
    engine::ShopSignAtlas atlas = engine::buildShopSignAtlas(face, set, 2048, tube);
    const engine::ShopSignMeshes sm = engine::buildShopSignMeshes(set, atlas);
    std::vector<TextureHandle> pages, glows;
    for (const engine::TextImage& pg : atlas.pages) pages.push_back(renderer.uploadTexture(pg.w, pg.h, 4, pg.rgba.data()));
    for (const engine::TextImage& pg : atlas.glow) glows.push_back(renderer.uploadTexture(pg.w, pg.h, 4, pg.rgba.data()));
    for (const engine::ShopSignMeshes::Cell& c : sm.cells) {
        if (c.mesh.vertices.empty()) continue;
        InstanceGroup g;
        g.mesh = assets.acquireMesh(c.mesh, "city:shopsigns:" + std::to_string(cellNo++));
        g.material.albedo = Vec3(1, 1, 1);
        g.material.roughness = 0.6f;
        g.material.albedoMap = pages[static_cast<std::size_t>(c.page)];
        // LIT AT NIGHT (stage 3): the lettering glows in its trade's colour and the dark board hardly at all; NightGlow
        // ramps it in through dusk
        g.material.emissiveMap = glows.empty() ? pages[static_cast<std::size_t>(c.page)] : glows[static_cast<std::size_t>(c.page)];
        g.material.flags |= RenderMaterial::FLAG_TWO_SIDED;
        g.transforms.push_back(Mat4());
        g.boundsCenter = c.centre;
        g.boundsRadius = c.radius + 1.0;
        g.drawDistance = glows.empty() ? 220.0 : 320.0;   // (neon carries down a street at night)
        g.drawClass = engine::DrawClass::Furniture;
        const Entity signs = world.create();
        world.add<InstanceGroup>(signs, g);
        engine::NightGlow ng{Vec3(1.0, 1.0, 1.0) * glow};
        ng.nits = engine::lightGlowNits("sign");
        world.add<engine::NightGlow>(signs, ng);
    }
    return atlas;
}

bool LevelLoader::load(const std::string& path,
                       World& world, Renderer& renderer, RenderView& view,
                       AssetManager& assets, bool editorMode) {
    // The scatter (trees, rocks, ground cover), HELD until the city exists so it can
    // ask the roads where they are instead of a stand-in for them. Filled by the
    // terrain block below, invoked after loadEntities.
    std::function<void()> plantScatter;
    RT_PROFILE_ZONE_NAMED("levelLoad");
    renderer.resetTemporalHistory();   // (another world: the anti-aliasing's history is of the last one, ADR-0661)
    g_loadedScriptFiles.clear();
    g_treeTextures.clear();
    const auto tLoad0 = std::chrono::steady_clock::now();
    // Per-stage load timing (metropolis-scale-plan P4.3). One line at the end, so the cost of a
    // cold city is attributable without a profiler — which is what sizing a bundle producer needs.
    auto tStagePrev = tLoad0; std::string loadStages;
    auto loadStage = [&](const char* name) {
        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - tStagePrev).count();
        tStagePrev = now;
        if (dt < 0.05) return;                     // only stages worth seeing
        char buf[96]; std::snprintf(buf, sizeof buf, "%s%s %.2f s", loadStages.empty() ? "" : ", ", name, dt);
        loadStages += buf;
    };
    g_groundProbeReport = {};
    g_pokeReport = {};
#ifdef RT_ROADS_LANES
    g_lanes = LanesPublished();
    engine::roads::lanes::forgetLevelCityBundles();   // the previous level's city is not this one's
#endif
    std::ifstream file(path);
    if (!file.is_open()) {
        LOG_ERROR << "Failed to open level file: " << path;
        return false;
    }

    json root;
    try {
        root = json::parse(file);
#ifdef RT_ROADS_LANES
        g_lanes.inputs.levelPath = path; g_lanes.inputs.level = root;
        { const size_t slash = path.find_last_of('/'); g_lanes.inputs.levelDir = slash == std::string::npos ? "." : path.substr(0, slash); }
#endif
        // Which level a road belongs to, for every builder (the lanes one is
        // produced per LEVEL through the bundle, not per entity).
        g_levelPath = path; g_levelRoot = root;
        engine::bundle::setCacheLevel(path);   // the terrain and population files this load uses record it
    } catch (const json::parse_error& e) {
        LOG_ERROR << "JSON parse error in " << path << ": " << e.what();
        return false;
    }

    int version = root.value("version", 0);
    if (version != LEVEL_FORMAT_VERSION) {
        LOG_ERROR << "Unsupported level format version " << version
                  << " (expected " << LEVEL_FORMAT_VERSION << ")";
        return false;
    }

    std::string levelDir;
    auto lastSlash = path.find_last_of('/');
    if (lastSlash != std::string::npos)
        levelDir = path.substr(0, lastSlash);
    else
        levelDir = ".";

    // Sea level is ONE source of truth: the level's water.seaLevel gates city
    // buildability too, so a coast city's roads/blocks avoid the water instead of
    // marching into it. Inject it (and the beach reserve) as the DEFAULT sea_level
    // for every road recipe that doesn't set its own — done once, up front, so the
    // road pre-pass and the real build regenerate the SAME land-gated graph. Author
    // can still override sea_level per recipe.
    propagateWaterSeaLevel(root);

    // Baked EROSION (ADR-0043 "use the whole toolset"): if the terrain opts in with
    // "erode": true, bake the hydraulically + thermally eroded height field ONCE
    // here and share the sampler across every terrainHeight query below — the level
    // ground the roads/lots conform to, the meshed CDLOD terrain, and the carved
    // drape. Sharing is load-bearing: bake it per-sampler and the roads would
    // conform to analytic relief that the eroded mesh no longer matches, so they'd
    // sink or poke. terrainHeight reads params.erodedBase, so injecting the same
    // shared_ptr into every params copy is all it takes.
    auto sharedEroded = readErodedBase(root);
#ifdef RT_ROADS_LANES
    // THE LANE LAB'S GROUND, RENDERED BY CDLOD (2026-09-08). The lab bakes the source level's terrain to a
    // 5 m grid and conforms it to the roads, then meshed that grid itself: no LOD, no morphing, no material
    // blending, and 400k triangles of it. CDLOD builds its nodes from TerrainParams, so it cannot take a
    // height callback — but `terrainHeight` reads `params.erodedBase` INSTEAD of the analytic relief, and
    // that is a std::function. Point it at the conformed grid and CDLOD renders the lab's surface with
    // everything the real terrain path has. The grid only covers the roads plus a margin, so outside it the
    // sampler falls back to the level's own terrain and blends across a band, or the edge value would smear
    // over the whole world.
    if (root.contains("terrain") && !engine::roads::lanes::cityEntities(root).empty()) {
        // ONE obtain per level: the road builder asks for the same city when the entities load,
        // and under RT_NOCACHE a second obtain would BUILD it a second time.
        std::string ostatus;
        std::shared_ptr<engine::bundle::Bundle> ob = engine::roads::lanes::levelCityBundle(g_lanes.inputs, &ostatus);
        engine::roads::lanes::CityProducts cp; std::string cperr;
        if (ob && engine::roads::lanes::readCityProducts(*ob, 0, cp, &cperr) && cp.hasTerrain) {
            g_lanes.bundle = ob; g_lanes.bundleStatus = ostatus;   // the lot pass reads its section too
            auto grid = std::make_shared<engine::roads::lanes::HeightGrid>();
            grid->x0 = cp.ground.x0; grid->y0 = cp.ground.y0; grid->res = cp.ground.res;
            grid->nx = cp.ground.nx; grid->ny = cp.ground.ny; grid->z = cp.ground.z;
            // Publish the lab's BLOCKS and GROUND now, before the terrain pre-pass grows the lots. The
            // pre-pass is where building pads and block grades are stamped into the terrain; a lab level
            // whose lots grew only at entity time (after the terrain) had every pad miss the CDLOD ground —
            // 706 of 1284 lots buried, the reason this block stayed parked on 2026-09-08. loadLanesEntity
            // re-derives the same blocks from the same products (deterministic), so nothing disagrees.
            g_lanes.ground = [grid](double x, double z) { return grid->sample(x, z); };
            g_lanes.sidewalk = root.contains("citysim") && root["citysim"].is_object() ? root["citysim"].value("sidewalk", 4.0) : 4.0;
            // The holes stop at the back of the DRAWN sidewalk (pavementHoles), so the block begins
            // right behind it — not `citysim.sidewalk` further in, which left a grass strip.
            g_lanes.water = engine::levelWaterKeepOut(root);
            g_lanes.blocks = engine::roads::lanes::blocksFromHoles(cp.holes, 1.5, engine::roads::lanes::kBlockMarginBehindSidewalk,
                                                                   engine::roads::lanes::kMinBlockWidth, &g_lanes.water);
            g_lanes.deck = cp.deck;
            g_lanes.sidewalkTop = engine::roads::lanes::lanesSidewalkTop(cp.cells);
            g_lanes.deck.buildIndex();      // queried by the scatter, below, and by the poke report
            g_lanes.pavedSidewalk = cp.bands.sidewalkWidth;   // the band a door walks to
            LOG_INFO << "[lanelab] " << g_lanes.blocks.size() << " city blocks published for the terrain pre-pass";
            sharedEroded = engine::roads::lanes::laneErodedBase(root, grid, sharedEroded, &g_lanes.deck);
            const double bx1 = grid->x0 + grid->res * (grid->nx - 1), by1 = grid->y0 + grid->res * (grid->ny - 1);
            LOG_INFO << "[lanelab] CDLOD terrain from the lab's conformed grid: " << grid->nx << " x " << grid->ny
                     << " @ " << grid->res << " m, " << (bx1 - grid->x0) << " x " << (by1 - grid->y0) << " m";
        } else if (!cperr.empty()) LOG_WARN << "[lanelab] no conformed ground for CDLOD: " << cperr;
    }
#endif

    // A city draped on the terrain is generated BEFORE the terrain: it grades its
    // roads/blocks off the natural ground, then returns cut/fill footprints the
    // terrain is built around (so the ground meets the carriageways). The same
    // model is reused when the entity is spawned below.

    // Level ground sampler (ADR-0044): the NATURAL terrain height handed to an
    // on-terrain script recipe (the `ground` global) so a Lua city drapes on and
    // conforms the CDLOD terrain — the script sibling of the C++ city's groundAt.
    HeightField levelGround;
    // Finest rendered CDLOD cell (leaf node / gridRes) — the walkway sculptors
    // sample ground through the tile's own interpolation on this grid so
    // ribbons sit on the MESH, not on the analytic function between samples.
    double lotMeshCell = 0.0;
    if (root.contains("terrain")) {
        auto tp = std::make_shared<TerrainParams>(readTerrainParams(root["terrain"]));
        tp->erodedBase = sharedEroded;   // roads/lots conform to the ERODED surface
        auto noise = std::make_shared<Noise>(root["terrain"].value("seed", 0u));
        levelGround = [tp, noise](double x, double z) {
            return terrainHeight(*tp, *noise, x, z);
        };
        lotMeshCell = levelDrawnGroundCell(root);   // the one derivation (level_params.h)
    }

    // Pre-pass: run on-terrain recipes BEFORE the terrain so their cut/fill
    // footprints grade it; cache the model (by pointer) so the entity loop spawns
    // it instead of re-running the recipe.
    std::vector<std::pair<const json*, ProcModel>> scriptCache;
    std::vector<TerrainFlatten> scriptFlatten;
#ifdef RT_ENABLE_SCRIPTING
    if (levelGround && root.contains("entities")) {
        for (const auto& ent : root["entities"]) {
            if (ent.value("shape", std::string()) == "script" &&
                ent.value("onTerrain", false)) {
                ProcModel m;
                if (runScriptModel(ent, levelDir, &levelGround, m)) {
                    scriptFlatten.insert(scriptFlatten.end(), m.flatten.begin(),
                                         m.flatten.end());
                    scriptCache.emplace_back(&ent, std::move(m));
                }
            }
        }
    }
#endif

    loadStage("terrain parse");
    HeightField entityGround = levelGround;   // entities drape on the carved terrain (below)

    loadStage("road graph + ROW");
    // Terrain is parsed once into params + noise so vegetation can scatter on
    // the same surface it generates.
    GrownLots preLots;   // lots grown by the terrain pre-pass (reused below)
    // THE CITY'S SEALED LOTS for the grass (#48): every building's footprint, its paved lot, and plazas --
    // captured here because preLots is MOVED into the city's entity pass before the scatter runs
    auto sealedLotPolys = std::make_shared<std::vector<engine::Poly2>>();
    // the city's PARKS (lawns: a "lawn" grass layer mows them, and the meadow keeps off them)
    auto lawnLotPolys = std::make_shared<std::vector<engine::Poly2>>();
    // the city's BLOCKS: managed ground -- the grass on them is mown, the wild layers (tall grass, flowers) keep off
    auto managedPolys = std::make_shared<std::vector<engine::Poly2>>();
    // THE STREETS' CHARACTER (the street-tree planting): the lots summed into 80 m cells -- their districts and how
    // tall they stand -- for planStreetFurniture's StreetCharacter, long after preLots has moved on
    struct CharCell { int votes[5] = {0, 0, 0, 0, 0}; double storeys = 0; int n = 0; };   // financial, commercial, residential, oldtown, industrial
    auto charCells = std::make_shared<std::unordered_map<long long, CharCell>>();
    if (root.contains("terrain")) {
        TerrainParams terrainParams = readTerrainParams(root["terrain"]);
        terrainParams.erodedBase = sharedEroded;   // eroded base for mesh + carve + drape
        // APPEND the script pre-pass records — assign() here silently wiped any
        // level-AUTHORED terrain.flatten records (walkway-lab round; the lab's
        // probe field caught it: perfect function/mesh agreement on a slope
        // with no stages in it).
        terrainParams.flatten.insert(terrainParams.flatten.end(),
                                     scriptFlatten.begin(), scriptFlatten.end());
        std::vector<TerrainFlatten> baseFlatten = terrainParams.flatten;   // non-road grading
        unsigned terrainSeed = root["terrain"].value("seed", 0u);
        Noise terrainNoise(terrainSeed);
        // THE EARTHWORK FIELD (procgen/earthwork.h): the ground reshaped to
        // carry the road network, fitted to the road carve regions against the
        // NATURAL ground and installed into THESE params — the ones the lots,
        // pads, CDLOD, colliders and walls are built on — and NOT into the
        // shared `tp` behind levelGround, so the road solve and the load-time
        // road mesh keep reading natural ground (deck/carve parity). Sea-floor
        // cells are pinned so the shore never moves.
        {
            EarthworkStats es;
            const double sea = root.contains("water")
                                   ? root["water"].value("seaLevel", terrainParams.seaLevel)
                                   : terrainParams.seaLevel;
#ifdef RT_ROADS_LANES
            // A LANE CITY has no road carve regions: its streets are the decks it drew. Pin the same field to
            // them (lanesEarthworkField -- the lot pass fitted its pads to this very field at bake time), so
            // the ground meets every street instead of leaving it on its slab's skirt.
            static const bool lanesEarthworkOff = [] { const char* e = std::getenv("RT_LANES_EARTHWORK"); return e && e[0] == '0'; }();   // A/B
            if (!terrainParams.earthwork && !g_lanes.deck.spines.empty() && !lanesEarthworkOff)
            {
                terrainParams.earthwork = engine::roads::lanes::lanesEarthworkField(
                    g_lanes.deck, g_lanes.pavedSidewalk, levelGround, terrainParams.earthworkParams, sea, &es);
                static const bool finishOff = [] { const char* e = std::getenv("RT_LANES_FINISH"); return e && e[0] == '0'; }();   // A/B
                if (terrainParams.earthwork && !finishOff) {   // ...and the finish: each street's strip, feathered into the field
                    const std::vector<TerrainFlatten> finish = engine::roads::lanes::lanesStreetFinish(g_lanes.deck, engine::roads::lanes::lanesMinSidewalk(root, g_lanes.pavedSidewalk));
                    terrainParams.flatten.insert(terrainParams.flatten.end(), finish.begin(), finish.end());
                }
            }
#endif
            if (terrainParams.earthwork)
                LOG_INFO << "[earthwork] " << es.cells << " cells at " << es.cell
                         << " m (" << es.fixed << " fixed), reach "
                         << terrainParams.earthworkParams.reach << " m, max |D| "
                         << es.maxAbsD << " m at (" << es.maxAbsDX << "," << es.maxAbsDZ
                         << "), last sweep residual " << es.residual << " m, extent x["
                         << es.minX << "," << es.maxX << "] z[" << es.minZ << "," << es.maxZ << "]";
            else
                LOG_INFO << "[earthwork] off ("
                         << (terrainParams.earthworkParams.enabled ? "no road regions"
                                                                   : "disabled")
                         << ")";
        }
        // LOT PRE-PASS (device: "some of the buildings are sunk into the
        // terrain"): grow the living city's lots on the road-carved ground
        // BEFORE the terrain is meshed, so every building stamps a FLAT graded
        // pad (at its own plane) into the flatten set. The citysim build below
        // reuses these exact lots.
        loadStage("terrain field");
        // A lane-lab level has no road entities but publishes its BLOCKS before this point (from the
        // city bundle, above), and its lots must grow here too, or their pads never reach the terrain.
        const bool labBlocks =
#ifdef RT_ROADS_LANES
            !g_lanes.blocks.empty();
#else
            false;
#endif
        if (root.contains("citysim") &&
            (root["citysim"].value("buildLots", false) ||
             root["citysim"].value("planOnly", false)) &&
            labBlocks) {
            // The lots' ground and its priority-correct rebind for the in-pass block grades -- the
            // SAME construction the lots producer uses (lot_grow_setup.h), so a baked city matches.
            const engine::LotGround lg = engine::lotGroundFor(std::make_shared<TerrainParams>(terrainParams), terrainSeed);
            HeightField lotGround = lg.ground;
            auto lotGroundWith = lg.groundWith;
            engine::Vec2 spawnXZ;
            const bool haveSpawn = authoredSpawnXZ(root, spawnXZ);
            engine::bundle::LevelInputs lotInputs;
            lotInputs.levelPath = path; lotInputs.level = root; lotInputs.levelDir = levelDir;
            preLots = growCityLots(lotInputs, {}, root["citysim"], levelDir, lotGround,
                                   lotGroundWith,
                                   lotMeshCell, haveSpawn ? &spawnXZ : nullptr);
            for (const engine::Poly2& bk : preLots.plan.blocks) if (bk.size() >= 3) managedPolys->push_back(bk);
            for (const engine::LotBuilding& lb : preLots.lots) {
                const int dk = lb.district == "financial" ? 0 : lb.district == "commercial" ? 1 : lb.district == "oldtown" ? 3
                             : lb.district == "industrial" ? 4 : 2;
                CharCell& cc = (*charCells)[(static_cast<long long>(std::floor(lb.site.x / 80.0)) << 32) ^
                                            (static_cast<long long>(std::floor(lb.site.y / 80.0)) & 0xffffffffLL)];
                ++cc.votes[dk];
                cc.storeys += engine::buildingStoreys(lb);
                ++cc.n;
            }
            for (const engine::LotBuilding& lb : preLots.lots) {
                if (std::getenv("RT_CAMPUS_DEBUG") && (lb.recipe == "sports_field" || lb.recipe == "campus_quad"))
                    std::fprintf(stderr, "[campus draw] %s at (%.0f, %.0f) type %s padMesh %zu verts, %zu outdoor pieces\n", lb.recipe.c_str(),
                                 lb.site.x, lb.site.y, lb.type.c_str(), lb.padMesh.vertices.size(), lb.furniture.size());
                if (lb.type == "depot") {   // a bus depot's yard is paved: no meadow through it
                    for (const engine::Poly2& sp : lb.sealed) if (sp.size() >= 3) sealedLotPolys->push_back(sp);
                    continue;
                }
                if (lb.type == "park" || lb.type == "green") {
                    if (lb.recipe == "plaza" && lb.pad.size() >= 3) sealedLotPolys->push_back(lb.pad);
                    // a PASEO is paved wall to wall: sealed out to the shopfronts (its pad stops 0.3 m short of them,
                    // and a strip of grass grew along every front)
                    if (lb.recipe == "paseo" && lb.pad.size() >= 3) {
                        engine::Poly2 ccw = lb.pad;
                        engine::ensureCCW(ccw);
                        const engine::Poly2 wide = engine::offsetPlanPublic(ccw, -1.0);
                        sealedLotPolys->push_back(wide.size() == lb.pad.size() ? wide : lb.pad);
                    }
                    // a mown pitch and its track: no wild grass or weeds on them (the island's meadow grew through)
                    if (lb.recipe == "sports_field" && lb.pad.size() >= 3) sealedLotPolys->push_back(lb.pad);
                    // a park's walks and plazas, and its lawn
                    for (const engine::Poly2& sp : lb.sealed) if (sp.size() >= 3) sealedLotPolys->push_back(sp);
                    if (lb.type == "park" && lb.recipe != "sports_field" && lb.recipe != "plaza" && lb.pad.size() >= 3)
                        lawnLotPolys->push_back(lb.pad);
                    continue;
                }
                if (lb.pavedLot.size() >= 3) sealedLotPolys->push_back(lb.pavedLot);
                if (lb.pavedLot.size() >= 3 && lb.lot.size() >= 3) sealedLotPolys->push_back(lb.lot);   // (and its strip to the sidewalk)
                if (lb.plan.size() >= 3) sealedLotPolys->push_back(lb.plan);
                // a building lot's paving: a house's driveway and front walk (ADR-0731)
                for (const engine::Poly2& sp : lb.sealed) if (sp.size() >= 3) sealedLotPolys->push_back(sp);
            }
            // BLOCK GRADING CASCADE (ADR-0075 P2, re-enabled roads-v2.1 R4):
            // the old attempt extracted faces from the GRAPH (none on a
            // tree-like terrain-gated metro); the LOT PLAN's own block
            // polygons are the real thing. Each block, DILATED to overlap
            // the road conform band (the road's higher priority wins inside
            // its own footprint; everywhere else the block plane owns the
            // ground, so no raw-terrain notch survives between the two — the
            // notch was the 'fell in the hole, can't get out' pit), blends
            // to the plane of its road-carved boundary. Kills three drive
            // findings at once: corralled pits, the sidewalk-outer-face
            // wall, and buildings floating off sloped interiors.
            // The grades were computed INSIDE the lot grower, between
            // parcelling and building growth, so every pad plane sampled the
            // terraced ground (the buried-buildings fix) — consume that one
            // derivation instead of re-fitting here.
            if (!preLots.gradeFlatten.empty()) {
                const std::vector<TerrainFlatten>& blockGrades =
                    preLots.gradeFlatten;
                LOG_INFO << "[grade] " << blockGrades.size()
                         << " block planes/terraces from "
                         << preLots.plan.blocks.size() << " blocks";
                std::vector<TerrainFlatten> grades = blockGrades;
#ifdef RT_ROADS_LANES
                if (!g_lanes.blocks.empty()) grades = engine::roads::lanes::lanesTerraces(blockGrades, g_lanes.blocks, g_lanes.sidewalk);   // shrunk by the feather and clipped to the block: a terrace ends at the block line, not in the road
#endif
                terrainParams.flatten.insert(terrainParams.flatten.end(),
                                             grades.begin(),
                                             grades.end());
                // ...and into the NON-ROAD base too: the editor's Conform
                // Terrain action rebuilds flatten = baseFlatten + fresh roads,
                // and block grades missing from the base meant one press of G
                // silently reverted every block plane/terrace to raw noise
                // under the buildings.
                baseFlatten.insert(baseFlatten.end(), grades.begin(), grades.end());
            }
            // Pads OUTRANK roads (kPadFlattenPriority, terrain.h): the road conform half-width overlaps the
            // first metres of building depth, and priority is a hard override — below roads, every frontage
            // facade stood on the ROAD's plane. Road-graph levels keep pads off the carriageway by roadClear;
            // a lanelab level has no road graph here, so its pads are CLIPPED to their block and feathered
            // no further than the sidewalk (Glenn found a pad plane standing a metre proud inside a junction).
            {
                std::vector<TerrainFlatten> pads;
#ifdef RT_ROADS_LANES
                if (!g_lanes.blocks.empty()) pads = engine::roads::lanes::clipPadsToBlocks(preLots.lots, g_lanes.blocks, g_lanes.sidewalk);
                else
#endif
                for (const engine::LotBuilding& lb : preLots.lots) {
                    if (lb.type == "park" || lb.type == "green" || (lb.plan.size() < 3 && lb.type != "depot")) continue;
                    pads.push_back(engine::lotPadFlatten(lb));
                }
#ifdef RT_ROADS_LANES
                // RT_LOT_AT="x z r": the lots, blocks and pads near a point, as bounds -- which of them a buried or
                // padless building belongs to (the census names the building; this names its ground's owners).
                if (const char* at = std::getenv("RT_LOT_AT")) {
                    double ax = 0, az = 0, ar = 40;
                    if (std::sscanf(at, "%lf %lf %lf", &ax, &az, &ar) >= 2) {
                        auto bb = [](const auto& poly, auto getx, auto getz) {
                            double x0 = 1e300, x1 = -1e300, z0 = 1e300, z1 = -1e300;
                            for (const auto& q : poly) { x0 = std::min(x0, getx(q)); x1 = std::max(x1, getx(q)); z0 = std::min(z0, getz(q)); z1 = std::max(z1, getz(q)); }
                            char buf[96]; std::snprintf(buf, sizeof buf, "[%.1f %.1f]-[%.1f %.1f]", x0, z0, x1, z1); return std::string(buf);
                        };
                        auto near2 = [&](double x, double z) { return std::hypot(x - ax, z - az) <= ar; };
                        auto v2x = [](const engine::Vec2& q) { return static_cast<double>(q.x); };
                        auto v2z = [](const engine::Vec2& q) { return static_cast<double>(q.y); };
                        auto v3x = [](const Vec3& q) { return static_cast<double>(q.x); };
                        auto v3z = [](const Vec3& q) { return static_cast<double>(q.z); };
                        for (const engine::LotBuilding& lb : preLots.lots)
                            if (near2(lb.site.x, lb.site.y)) {
                                int outside = 0; std::string which;
                                for (const engine::Vec2& q : lb.lot) {
                                    int in = -1;
                                    for (std::size_t bi = 0; bi < g_lanes.blocks.size() && in < 0; ++bi) if (engine::pointInPolygon(g_lanes.blocks[bi], q)) in = static_cast<int>(bi);
                                    if (in < 0) {
                                        ++outside;
                                        double dmin = 1e300;
                                        for (const engine::Poly2& bl : g_lanes.blocks) for (std::size_t k = 0; k < bl.size(); ++k) {
                                            const engine::Vec2 A = bl[k], B = bl[(k + 1) % bl.size()], AB = B - A; const double l2 = AB.x * AB.x + AB.y * AB.y;
                                            double t = l2 > 1e-12 ? ((q.x - A.x) * AB.x + (q.y - A.y) * AB.y) / l2 : 0; t = std::max(0.0, std::min(1.0, t));
                                            dmin = std::min(dmin, std::hypot(q.x - (A.x + AB.x * t), q.y - (A.y + AB.y * t)));
                                        }
                                        double wmin = 1e300; int wAt = -1;
                                        for (std::size_t wi = 0; wi < g_lanes.water.size(); ++wi) { const auto& wr = g_lanes.water[wi]; for (std::size_t k = 0; k < wr.size(); ++k) {
                                            const engine::Vec2 A = wr[k], B = wr[(k + 1) % wr.size()], AB = B - A; const double l2 = AB.x * AB.x + AB.y * AB.y;
                                            double t = l2 > 1e-12 ? ((q.x - A.x) * AB.x + (q.y - A.y) * AB.y) / l2 : 0; t = std::max(0.0, std::min(1.0, t));
                                            const double d = std::hypot(q.x - (A.x + AB.x * t), q.y - (A.y + AB.y * t)); if (d < wmin) { wmin = d; wAt = static_cast<int>(wi); } } }
                                        char cb[160]; std::snprintf(cb, sizeof cb, "(%.1f,%.1f) %.1f m out, water ring %d edge %.1f m ", q.x, q.y, dmin, wAt, wmin); which += cb;
                                        for (std::size_t wi = 0; wi < g_lanes.water.size(); ++wi)
                                            if (engine::pointInPolygon(g_lanes.water[wi], q)) { which += "(corner in water " + std::to_string(wi) + ") "; break; }
                                    } else if (which.find(std::to_string(in)) == std::string::npos) which += std::to_string(in) + " ";
                                }
                                LOG_INFO << "[lot-at]   lot corners outside every block: " << outside << " of " << lb.lot.size() << "; in block(s) " << which;
                            }
                        for (const engine::LotBuilding& lb : preLots.lots)
                            if (near2(lb.site.x, lb.site.y))
                                LOG_INFO << "[lot-at] lot " << lb.type << " site (" << lb.site.x << ", " << lb.site.y << ") plan " << bb(lb.plan, v2x, v2z)
                                         << " lot " << (lb.lot.empty() ? std::string("-") : bb(lb.lot, v2x, v2z)) << " groundY " << lb.groundY;
                        for (std::size_t i = 0; i < g_lanes.blocks.size(); ++i) {
                            const engine::Poly2& bl = g_lanes.blocks[i];
                            bool hit = false; for (const engine::Vec2& q : bl) hit = hit || near2(q.x, q.y);
                            const engine::Vec2 c = engine::centroid(bl); hit = hit || near2(c.x, c.y);
                            if (hit) LOG_INFO << "[lot-at] block " << i << " " << bb(bl, v2x, v2z) << " verts " << bl.size();
                        }
                        for (std::size_t i = 0; i < g_lanes.water.size(); ++i) {
                            bool hit = false; for (const engine::Vec2& q : g_lanes.water[i]) hit = hit || near2(q.x, q.y);
                            if (hit) LOG_INFO << "[lot-at] water " << i << " " << bb(g_lanes.water[i], v2x, v2z) << " verts " << g_lanes.water[i].size();
                        }
                        LOG_INFO << "[lot-at] " << g_lanes.water.size() << " water rings in the block derivation";
                        for (const TerrainFlatten& f : pads) {
                            bool hit = false; for (const Vec3& q : f.polygon) hit = hit || near2(q.x, q.z);
                            if (hit) LOG_INFO << "[lot-at] pad " << bb(f.polygon, v3x, v3z) << " plane " << f.c;
                        }
                    }
                }
#endif
                for (TerrainFlatten& f : pads) {
                    f.priority = kPadFlattenPriority;
                    terrainParams.flatten.push_back(f);
                    baseFlatten.push_back(std::move(f));   // non-road grading
                }
            }
        }
        // Index the assembled cut/fill set (ADR-0075 Phase 0): the CDLOD mesher,
        // collider, and road drape all sample terrainHeight per vertex, so the
        // O(footprints) scan there dominates the build. Shared, so the carved
        // copies below reuse it.
        rebuildFlattenIndex(terrainParams);
        loadTerrain(terrainParams, terrainNoise, root["terrain"], world, assets, bakedGroundKey(root, terrainParams), &renderer);

        // ELEVATION MAPS (RT_ELEVATION_MAP=<prefix>, see writeElevationMaps):
        // natural vs final vs drawn, from an independent probe grid over the
        // CDLOD extent. RT_ELEVATION_MAP_CELL (default 4 m) sets the spacing;
        // RT_ELEVATION_MARK="x,z" draws a crosshair (a reported site).
        if (const char* prefix = std::getenv("RT_ELEVATION_MAP")) {
            const double half = root["terrain"].contains("cdlod")
                                    ? root["terrain"]["cdlod"].value("worldHalf", 1024.0)
                                    : 200.0;
            double cell = 4.0;
            if (const char* c = std::getenv("RT_ELEVATION_MAP_CELL")) cell = std::max(0.5, std::atof(c));
            const double pcell = lotMeshCell > 0.5 ? lotMeshCell : 2.0;
            auto drawn = [&](double x, double z) {
                auto corner = [&](double cx, double cz) {
                    return terrainHeight(terrainParams, terrainNoise, cx, cz, pcell * 1.45);
                };
                const double gx = std::floor(x / pcell) * pcell;
                const double gz = std::floor(z / pcell) * pcell;
                const double fx = (x - gx) / pcell, fz = (z - gz) / pcell;
                return corner(gx, gz) * (1 - fx) * (1 - fz) +
                       corner(gx + pcell, gz) * fx * (1 - fz) +
                       corner(gx, gz + pcell) * (1 - fx) * fz +
                       corner(gx + pcell, gz + pcell) * fx * fz;
            };
            std::vector<ElevationSurface> surfaces = {
                {"natural", [&](double x, double z) { return levelGround(x, z); }},
                {"final", [&](double x, double z) {
                     return terrainHeight(terrainParams, terrainNoise, x, z); }},
                {"drawn", drawn},
            };
            // The earthwork field alone (natural + D), so its diff against
            // natural IS the field — the heat map Glenn asked to see.
            if (terrainParams.earthwork)
                surfaces.push_back({"earthworked", [&](double x, double z) {
                    return levelGround(x, z) + (*terrainParams.earthwork)(x, z); }});
            std::vector<std::vector<Vec2>> lines;   // (no road centrelines here: a lane city's deck is in its bundle)
            double mx = 0, mz = 0; bool hasMark = false;
            if (const char* m = std::getenv("RT_ELEVATION_MARK"))
                hasMark = std::sscanf(m, "%lf,%lf", &mx, &mz) == 2;
            writeElevationMaps(prefix, half, cell, surfaces, lines, hasMark, mx, mz);
        }

        // GROUND PROBES (RT_GROUND_PROBES=1, walkway-lab instrument): a grid of
        // thin posts whose BASE sits exactly at terrainHeight — the analytic
        // claim, planted in the world. Mesh above the claim = post half-buried;
        // mesh below = post floats. Disagreement is visible at a glance and its
        // direction names the culprit. Emitted from the FINAL params (every
        // flatten in), the same field the CDLOD mesher samples.
        if (std::getenv("RT_GROUND_PROBES")) {
            const double half = root["terrain"].contains("cdlod")
                                    ? root["terrain"]["cdlod"].value("worldHalf", 1024.0)
                                    : 200.0;
            const double step = std::max(4.0, half * 2.0 / 96.0);
            // Self-measuring probes: each post also computes its delta against
            // the FINEST tile's interpolation (the surface the player stands
            // on) and wears the verdict — green flush, orange within a metre,
            // red beyond. The loader logs the histogram + worst offender, so
            // any level launch with probes prints a numeric adherence verdict.
            const double pcell = lotMeshCell > 0.5 ? lotMeshCell : 2.0;
            auto probeTile = [&](double x, double z) {
                auto corner = [&](double cx, double cz) {
                    return terrainHeight(terrainParams, terrainNoise, cx, cz,
                                         pcell * 1.45);
                };
                const double gx = std::floor(x / pcell) * pcell;
                const double gz = std::floor(z / pcell) * pcell;
                const double fx = (x - gx) / pcell, fz = (z - gz) / pcell;
                return corner(gx, gz) * (1 - fx) * (1 - fz) +
                       corner(gx + pcell, gz) * fx * (1 - fz) +
                       corner(gx, gz + pcell) * (1 - fx) * fz +
                       corner(gx + pcell, gz + pcell) * fx * fz;
            };
            int nOk = 0, nNear = 0, nOff = 0;
            double worstD = 0, worstX = 0, worstZ = 0;
            RenderMesh probes;
            for (double px = -half; px <= half; px += step)
                for (double pz = -half; pz <= half; pz += step) {
                    const double h = terrainHeight(terrainParams, terrainNoise, px, pz);
                    const double d = h - probeTile(px, pz);
                    if (std::fabs(d) > std::fabs(worstD)) {
                        worstD = d; worstX = px; worstZ = pz;
                    }
                    Vec3 verdictC;
                    if (std::fabs(d) <= 0.3) { verdictC = Vec3(0.15, 0.7, 0.2); ++nOk; }
                    else if (std::fabs(d) <= 1.0) { verdictC = Vec3(0.95, 0.6, 0.1); ++nNear; }
                    else { verdictC = Vec3(0.85, 0.12, 0.10); ++nOff; }
                    const Real s2 = 0.12, tall = 1.1;
                    const Vec3 red = verdictC, white(0.92, 0.92, 0.9);
                    // base half red (the judgment zone), top half white — four
                    // side quads per band (tops skipped; you read the BASE).
                    auto band = [&](Real y0, Real y1, const Vec3& c) {
                        const Vec3 p00(px - s2, y0, pz - s2), p10(px + s2, y0, pz - s2);
                        const Vec3 p11(px + s2, y0, pz + s2), p01(px - s2, y0, pz + s2);
                        const Vec3 q00(px - s2, y1, pz - s2), q10(px + s2, y1, pz - s2);
                        const Vec3 q11(px + s2, y1, pz + s2), q01(px - s2, y1, pz + s2);
                        MeshBuilder::emitQuad(probes, p00, p10, q10, q00, Vec3(0, 0, -1), c);
                        MeshBuilder::emitQuad(probes, p10, p11, q11, q10, Vec3(1, 0, 0), c);
                        MeshBuilder::emitQuad(probes, p11, p01, q01, q11, Vec3(0, 0, 1), c);
                        MeshBuilder::emitQuad(probes, p01, p00, q00, q01, Vec3(-1, 0, 0), c);
                    };
                    band(h, h + tall * 0.5, red);
                    band(h + tall * 0.5, h + tall, white);
                }
            if (!probes.vertices.empty()) {
                Entity pe = world.create();
                world.add<Transform>(pe, Transform{});
                world.add<PrevTransform>(pe, PrevTransform{Transform{}});
                Renderable pr;
                pr.material.albedo = Vec3(1, 1, 1);
                pr.material.roughness = 0.9f;
                pr.mesh = assets.acquireMesh(probes, "ground_probes");
                world.add<Renderable>(pe, pr);
                g_groundProbeReport = {nOk + nNear + nOff, nOk, nNear, nOff,
                                       worstD, worstX, worstZ};
                LOG_INFO << "[probes] " << probes.vertices.size() / 32
                         << " ground probes planted: " << nOk << " flush (<=0.3m), "
                         << nNear << " near (<=1m), " << nOff
                         << " off (>1m); worst " << worstD << " m at (" << worstX
                         << ", " << worstZ << ")";
            }
        }

        // AUTHORED WALKWAYS (walkway-lab): {"shape":"walkway","walkway":
        // {"a":[x,z],"b":[x,z],"width":W}} — a paved band that is a PURE
        // READER of the final ground, emitted here (after every flatten) and
        // sampled through the tile's own interpolation (finest cell, the
        // mesher's step*1.45 dilation) so it sits on the RENDERED mesh
        // wherever the mesh is continuous. The lab's S5 stages ride this.
        if (root.contains("entities")) {
            RenderMesh walks;
            const double cell = lotMeshCell > 0.5 ? lotMeshCell : 2.0;
            auto tileGy = [&](double x, double z) {
                auto corner = [&](double cx, double cz) {
                    return terrainHeight(terrainParams, terrainNoise, cx, cz,
                                         cell * 1.45);
                };
                const double gx = std::floor(x / cell) * cell;
                const double gz = std::floor(z / cell) * cell;
                const double fx = (x - gx) / cell, fz = (z - gz) / cell;
                return corner(gx, gz) * (1 - fx) * (1 - fz) +
                       corner(gx + cell, gz) * fx * (1 - fz) +
                       corner(gx, gz + cell) * (1 - fx) * fz +
                       corner(gx + cell, gz + cell) * fx * fz;
            };
            for (const auto& ent : root["entities"]) {
                if (ent.value("shape", std::string()) != "walkway") continue;
                const json wb = ent.contains("walkway") ? ent["walkway"] : json::object();
                // Either a single span {a, b} or a polyline {points: [[x,z]..]}.
                std::vector<Vec2> pts;
                if (wb.contains("points"))
                    for (const auto& q : wb["points"])
                        if (q.is_array() && q.size() >= 2)
                            pts.emplace_back(q[0].get<double>(), q[1].get<double>());
                if (pts.size() < 2 && wb.contains("a") && wb.contains("b")) {
                    pts = {Vec2(wb["a"][0].get<double>(), wb["a"][1].get<double>()),
                           Vec2(wb["b"][0].get<double>(), wb["b"][1].get<double>())};
                }
                if (pts.size() < 2) continue;
                const double hw = wb.value("width", 2.0) * 0.5;
                const Vec3 pave(0.62, 0.61, 0.58);
                for (std::size_t pi = 0; pi + 1 < pts.size(); ++pi) {
                const Vec2 A = pts[pi], B = pts[pi + 1];
                const Vec2 d = B - A;
                const double L = d.length();
                if (L < 1.0) continue;
                const Vec2 dir = d * (1.0 / L);
                const Vec2 perp(-dir.y, dir.x);
                const int segs = std::max(1, static_cast<int>(L / std::min(3.0, cell)));
                for (int si = 0; si < segs; ++si) {
                    const Vec2 q0 = A + dir * (L * si / segs);
                    const Vec2 q1 = A + dir * (L * (si + 1) / segs);
                    const Vec2 l0 = q0 - perp * hw, r0 = q0 + perp * hw;
                    const Vec2 l1 = q1 - perp * hw, r1 = q1 + perp * hw;
                    MeshBuilder::emitQuad(
                        walks,
                        Vec3(l0.x, tileGy(l0.x, l0.y) + 0.05, l0.y),
                        Vec3(r0.x, tileGy(r0.x, r0.y) + 0.05, r0.y),
                        Vec3(r1.x, tileGy(r1.x, r1.y) + 0.05, r1.y),
                        Vec3(l1.x, tileGy(l1.x, l1.y) + 0.05, l1.y),
                        Vec3(0, 1, 0), pave);
                }
                }
            }
            if (!walks.vertices.empty()) {
                Entity we2 = world.create();
                world.add<Transform>(we2, Transform{});
                world.add<PrevTransform>(we2, PrevTransform{Transform{}});
                Renderable wr2;
                wr2.material.albedo = Vec3(1, 1, 1);
                wr2.material.roughness = 0.92f;
                wr2.mesh = assets.acquireMesh(walks, "lab_walkways");
                world.add<Renderable>(we2, wr2);
                LOG_INFO << "[walkway-lab] authored walkway bands emitted";
            }
        }
        // Hand the CDLOD config its non-road base so the editor's re-conform action can
        // rebuild flatten = base + fresh roads without double-applying or leaving ghosts.
        world.each<TerrainLodConfig>(
            [&](Entity, TerrainLodConfig& c) { c.baseFlatten = baseFlatten; });
        // THE SEA (ADR-0620): one bake of the water over the region (the sea map: depth, shore distance and which cells
        // are wet, where the NATURAL terrain floor dips below the sea), drawn as rings that follow the camera out to the
        // horizon -- fine near, coarse far -- which read the map per pixel. The map's cells are also the swimmer's Sea
        // and where the rivers stop. Shaded by the Water surface (waves + depth-graded colour + shoreline foam,
        // animated on windTime; low roughness + <1 opacity for SSR reflection and fresnel).
        std::vector<std::vector<Vec2>> seaCells;   // the ocean's cells: the rivers stop at them
        if (root["terrain"].contains("water") || root.contains("water")) {
            const json& w = root.contains("water") ? root["water"]
                                                   : root["terrain"]["water"];
            engine::WaterMeshParams wp = readWaterParams(w);
            // The water's floor is the EARTHWORKED ground: the field can lift a
            // shore cell or (pinned at the sea floor, never below it) — the
            // mesh must read the ground the player sees, not the pre-earthwork
            // natural. Sea-floor cells are fixed at D = 0, so basins that were
            // wet stay wet.
            HeightField waterFloor = levelGround;
            if (terrainParams.earthwork) {
                auto ew = terrainParams.earthwork;
                auto nat = levelGround;
                waterFloor = [ew, nat](double x, double z) { return nat(x, z) + (*ew)(x, z); };
            }
            if (terrainParams.hydro) {   // the sea is where the NATURAL ground is below it; carved channels are the rivers'
                auto dry = std::make_shared<TerrainParams>(terrainParams);
                dry->hydro = nullptr;
                auto dn = std::make_shared<Noise>(root["terrain"].value("seed", 0u));
                // ...except on a sea mouth's shelf channel (hydrology.h onShelf): carried past the coast, it
                // is the SEA's -- without the ocean over it its carved floor showed as dark squares
                auto hyp = terrainParams.hydro;
                auto wet = std::make_shared<TerrainParams>(terrainParams);
                const double sea = wp.seaLevel;
                wp.extent = [dry, dn, hyp, wet, sea](double x, double z) {
                    const double h = hyp->seaExtent(x, z, terrainHeight(*dry, *dn, x, z), sea);
                    return hyp->onShelf(x, z) ? std::min(h, terrainHeight(*wet, *dn, x, z)) : h;
                };
            }
            engine::SeaMap fineMap = engine::buildSeaMap(waterFloor, wp);
            // THE OPEN OCEAN BEYOND (ADR-0631): with a real seabed, the same floor (terrainBaseHeight, the one seabed)
            // on a coarse square past the region, so the sea's depth runs on out there rather than its edge's
            if ((terrainParams.island.on && terrainParams.island.seabed.on) || w.contains("outer")) {
                const json outerJ = w.value("outer", json::object());
                engine::WaterMeshParams wo = wp;
                const double half = outerJ.value("halfWidth", 60000.0);
                const Vec2 mid((wp.lo.x + wp.hi.x) * 0.5, (wp.lo.y + wp.hi.y) * 0.5);
                wo.lo = Vec2(mid.x - half, mid.y - half);
                wo.hi = Vec2(mid.x + half, mid.y + half);
                wo.cell = outerJ.value("cell", 200.0);
                wo.extent = nullptr;
                const auto baseTp = std::make_shared<TerrainParams>(terrainParams);
                const auto baseN = std::make_shared<Noise>(root["terrain"].value("seed", 0u));
                const HeightField baseFloor = [baseTp, baseN](double x, double z) { return terrainBaseHeight(*baseTp, *baseN, x, z); };
                fineMap.outer = std::make_shared<const engine::SeaMap>(engine::buildSeaMap(baseFloor, wo));
                std::fprintf(stderr, "[water] the open ocean beyond: %d x %d at %.0f m\n", fineMap.outer->nx, fineMap.outer->nz, wo.cell);
            }
            const std::shared_ptr<const engine::SeaMap> seaMapPtr = std::make_shared<const engine::SeaMap>(std::move(fineMap));
            const engine::SeaMap& seaMap = *seaMapPtr;
            seaCells = engine::seaMapCells(seaMap);
            if (!seaCells.empty()) {   // where the sea is, for whatever needs to know (the surf you hear, #65)
                std::vector<std::array<double, 4>> boxes;
                for (const auto& cell : seaCells) {
                    double x0 = 1e300, z0 = 1e300, x1 = -1e300, z1 = -1e300;
                    for (const Vec2& v : cell) { x0 = std::min(x0, v.x); z0 = std::min(z0, v.y); x1 = std::max(x1, v.x); z1 = std::max(z1, v.y); }
                    if (x1 >= x0) boxes.push_back({x0, z0, x1, z1});
                }
                // EVERY drawn cell is water to swim in (ADR-0286); the open ones are the sea with waves (the surf)
                const std::vector<uint8_t> open = openSeaMask(boxes, wp.lo.x, wp.lo.y, wp.hi.x, wp.hi.y);
                Sea sea;
                sea.level = terrainParams.seaLevel > -1e29 ? terrainParams.seaLevel : 0.0;
                std::size_t openCount = 0;
                for (std::size_t i = 0; i < boxes.size(); ++i) {
                    sea.add(boxes[i][0], boxes[i][1], boxes[i][2], boxes[i][3], open[i] != 0);
                    openCount += open[i];
                }
                if (!boxes.empty()) world.add<Sea>(world.create(), std::move(sea));
                std::fprintf(stderr, "[water] %zu sea cells, %zu of them open sea\n", boxes.size(), openCount);
            }
            if (!seaCells.empty()) {
                const engine::SeaRingParams rp = readSeaRingParams(w);
                RenderMesh wmesh = engine::seaRings(rp, wp.seaLevel, &seaMap);
                std::fprintf(stderr, "[water] sea rings: %d rings, %zu triangles, reaching %.0f m; sea map %d x %d at %.0f m\n",
                             rp.levels(), wmesh.indices.size() / 3, rp.halfWidth(rp.levels() - 1), seaMap.nx, seaMap.nz, seaMap.cell);
                Entity we = world.create();
                world.add<Transform>(we, Transform{});
                world.add<PrevTransform>(we, PrevTransform{Transform{}});
                Renderable wr;
                wr.material.albedo = Vec3(0.05, 0.14, 0.22);   // deep-water tint
                if (w.contains("color") && w["color"].is_array() &&
                    w["color"].size() == 3)
                    wr.material.albedo = Vec3(w["color"][0], w["color"][1],
                                             w["color"][2]);
                wr.material.roughness = static_cast<float>(w.value("roughness", 0.06));
                wr.material.opacity = static_cast<float>(w.value("opacity", 0.72));
                wr.material.setSurface(RenderMaterial::Surface::Water);
                // the rings move with the camera (mesh.vert), and read the sea map per pixel (mesh.frag)
                wr.material.flags |= RenderMaterial::FLAG_CAMERA_GRID;
                wr.material.gridCell = static_cast<float>(rp.cell);
                wr.material.gridCells = static_cast<float>(rp.ringCells());
                wr.material.gridLevels = static_cast<float>(rp.levels());
                const std::vector<float> texels = engine::seaMapTexels(seaMap);
                wr.material.aoMap = renderer.uploadTextureHDR(seaMap.nx + 1, seaMap.nz + 1, 4, texels.data());
                wr.material.worldMapOrigin[0] = static_cast<float>(seaMap.lo.x - 0.5 * seaMap.cell);
                wr.material.worldMapOrigin[1] = static_cast<float>(seaMap.lo.y - 0.5 * seaMap.cell);
                wr.material.worldMapCell = static_cast<float>(seaMap.cell);
                if (seaMap.outer) {   // ...and the coarse map beyond it, centred on it (ADR-0631)
                    const std::vector<float> ot = engine::seaMapTexels(*seaMap.outer);
                    wr.material.metallicRoughnessMap = renderer.uploadTextureHDR(seaMap.outer->nx + 1, seaMap.outer->nz + 1, 4, ot.data());
                    wr.material.waterOuterCell = static_cast<float>(seaMap.outer->cell);
                }
                wr.mesh = assets.acquireMesh(wmesh, "water");
                world.add<Renderable>(we, wr);
                // ...and its state, place by place, from the weather's wind (SeaStateSystem, ADR-0621)
                engine::SeaSurface surface{seaMapPtr, readSeaStateParams(w)};
                surface.clearColor[0] = static_cast<float>(wr.material.albedo.x);
                surface.clearColor[1] = static_cast<float>(wr.material.albedo.y);
                surface.clearColor[2] = static_cast<float>(wr.material.albedo.z);
                readSeaWeatherColors(w, surface);
                world.add<engine::SeaSurface>(we, surface);
            }
        }
        // RIVERS AND LAKES (procgen/hydrology.h, ADR-0099): the network the terrain drains into,
        // its channels already cut into the ground (terrainHeight); here its water surfaces.
        if (terrainParams.hydro) {
            const Hydrology& hy = *terrainParams.hydro;
            RenderMaterial wm;
            const json* wj = root.contains("water") ? &root["water"] : nullptr;
            wm.albedo = Vec3(0.02, 0.07, 0.085);
            if (wj && wj->contains("color") && (*wj)["color"].is_array() && (*wj)["color"].size() == 3)
                wm.albedo = Vec3((*wj)["color"][0], (*wj)["color"][1], (*wj)["color"][2]);
            wm.roughness = 0.05f;
            wm.metallic = 0.0f;
            wm.opacity = 0.84f;
            wm.setSurface(RenderMaterial::Surface::River);
            // one surface for all of it: river corridors unioned with the lakes (ADR-0099)
            RenderMesh m = hy.waterMesh(seaCells, levelGround);
            if (!m.vertices.empty()) {
                std::fprintf(stderr, "[hydrology] water mesh: %zu verts, %zu tris\n", m.vertices.size(), m.indices.size() / 3);
                if (const char* dump = std::getenv("RT_WATER_OBJ")) {   // debug: the water polygon as OBJ (v x y z speed fade u)
                    if (FILE* f = std::fopen(dump, "w")) {
                        for (const Vertex& v : m.vertices)
                            std::fprintf(f, "v %.2f %.3f %.2f %.3f %.3f %.3f\n", v.position.x, v.position.y, v.position.z, v.color.x, v.color.y, v.u);
                        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3)
                            std::fprintf(f, "f %u %u %u\n", m.indices[i] + 1, m.indices[i + 1] + 1, m.indices[i + 2] + 1);
                        std::fclose(f);
                    }
                }
                const Entity e = world.create();
                world.add<Transform>(e, Transform{});
                world.add<PrevTransform>(e, PrevTransform{Transform{}});
                Renderable r;
                r.material = wm;
                r.mesh = assets.acquireMesh(m, "hydro:water");
                world.add<Renderable>(e, r);
            }
#ifdef RT_ROADS_LANES
            // QUAYS (ADR-0104): where a river runs through the city -- within 35 m of its blocks --
            // its banks are dressed stone walls, not grassy slopes.
            if (!g_lanes.blocks.empty()) {
                std::vector<engine::roads::lanes::Ring> rings;
                for (const engine::Poly2& bl : g_lanes.blocks) rings.push_back(bl);
                const engine::roads::lanes::PreparedSet city(
                    engine::roads::lanes::offsetSet(engine::roads::lanes::unionRings(rings), 35.0));
                RenderMesh coping;
                // a 0.9 m parapet: at 0.6 the character's 0.55 m step-up walked straight over it into the water
                RenderMesh qm = hy.quayMesh([&city](double x, double z) { return city.contains(Vec2(x, z)); }, levelGround,
                                            0.9, &coping);
                if (!qm.vertices.empty()) {
                    RenderMaterial qmat;
                    qmat.albedo = Vec3(1, 1, 1);
                    qmat.roughness = 0.85f; qmat.metallic = 0.0f; qmat.opacity = 1.0f;
                    qmat.flags |= RenderMaterial::FLAG_TWO_SIDED;
                    const StoneTextures stt = stoneTextures(StoneKind::Masonry, 3u);
                    qmat.albedoMap = renderer.uploadTexture(stt.albedo.width, stt.albedo.height, stt.albedo.channels, stt.albedo.pixels.data());
                    qmat.normalMap = renderer.uploadTexture(stt.normal.width, stt.normal.height, stt.normal.channels, stt.normal.pixels.data());
                    qmat.triplanarScale = 2.4f;   // blocks about 0.8 x 0.4 m
                    qmat.normalStrength = 0.7f;
                    qmat.variation = 0.3f;
                    const Entity qe = world.create();
                    world.add<Transform>(qe, Transform{});
                    world.add<PrevTransform>(qe, PrevTransform{Transform{}});
                    Renderable qr;
                    qr.material = qmat;
                    qr.mesh = assets.acquireMesh(qm, "hydro:quays");
                    world.add<Renderable>(qe, qr);
                    // THE COPING (Glenn: "some kind of lining of bricks on the top to make it look finished"): the same
                    // masonry at a third of the scale -- bricks on edge, about 0.27 x 0.13 m -- a shade lighter.
                    if (!coping.vertices.empty()) {
                        RenderMaterial cmat = qmat;
                        cmat.triplanarScale = 0.8f;
                        cmat.albedo = Vec3(1.12, 1.08, 1.02);
                        cmat.roughness = 0.8f;
                        cmat.variation = 0.2f;
                        const Entity ce = world.create();
                        world.add<Transform>(ce, Transform{});
                        world.add<PrevTransform>(ce, PrevTransform{Transform{}});
                        Renderable cr;
                        cr.material = cmat;
                        cr.mesh = assets.acquireMesh(coping, "hydro:quay_coping");
                        world.add<Renderable>(ce, cr);
                    }
                    // COLLISION (Glenn: "there's no collision and I slid right through into the lake"): the wall and its
                    // coping as one static mesh, as the road retaining walls have
                    {
                        MeshCollider mc;
                        mc.append(qm);
                        mc.append(coping);
                        mc.friction = 0.9;
                        mc.surface = ColliderSurface::Concrete;   // dressed stone underfoot: the pavement step
                        world.add<MeshCollider>(qe, mc);
                    }
                    // and where to go and look: the quay point nearest the player's start
                    Vec3 from(0, 0, 0);
                    if (g_levelRoot.contains("player") && g_levelRoot["player"].contains("position")) {
                        const auto& pp = g_levelRoot["player"]["position"];
                        if (pp.is_array() && pp.size() >= 3) from = Vec3(pp[0].get<double>(), pp[1].get<double>(), pp[2].get<double>());
                    }
                    // (the coping's vertices: the wall's top, so the point named is one you can see)
                    const RenderMesh& look = coping.vertices.empty() ? qm : coping;
                    Vec3 near = look.vertices.front().position;
                    for (const Vertex& v : look.vertices)
                        if ((v.position - from).lengthSquared() < (near - from).lengthSquared()) near = v.position;
                    std::fprintf(stderr, "[hydrology] quays: %zu verts; nearest the player's start at (%.0f, %.1f, %.0f)\n",
                                 qm.vertices.size(), near.x, near.y, near.z);
                }
            }
#endif
        }
        // Entities (roads especially) drape on the CARVED terrain, so a road sits exactly
        // on its graded profile instead of the raw ground it no longer matches.
        //
        // PLACEMENT SAMPLES THE MESH'S SURFACE, not the raw field: the CDLOD
        // mesher grows every flatten footprint by its per-node step*1.45
        // (terrain_lod.cpp) — sampling with dilate 0 planted trees and poles on
        // a surface up to metres away from the one actually drawn near any
        // road/pad/grade edge (Glenn: "trees and stop lights float off the
        // ground, especially on hilly areas"). Match the LEAF step's dilate —
        // the finest mesh and the collider both use it, so what stands on this
        // sample stands on what the player sees and drives on. (Coarse-LOD
        // tiles dilate wider still; that residual is a far-field-only drift.)
        double placeDilate = 0.0;
        world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) {
            const double leafSize =
                (2.0 * c.worldHalf) / static_cast<double>(1 << (c.numLods - 1));
            placeDilate = (leafSize / std::max(1, c.gridRes)) * 1.45;
        });
        auto carvedTp = std::make_shared<TerrainParams>(terrainParams);
        auto carvedNoise = std::make_shared<Noise>(terrainSeed);
        entityGround = [carvedTp, carvedNoise, placeDilate](double x, double z) {
            return terrainHeight(*carvedTp, *carvedNoise, x, z, placeDilate);
        };
        // PLANTED LAST, NOT HERE (Glenn, 2026-09-21: "If you're making them after you
        // make the terrain but before the city that doesn't seem to make any sense now
        // that you're receiving different data for how to conform the terrain. The trees
        // like signs, bus stops, etc. would be done last and done in a way to avoid
        // planting them in streets.")
        //
        // He is right, and it is the same lesson as the furniture: a scatter that runs
        // before the roads exist can only avoid them through a PROXY — the flatten set,
        // which a builder that replaces the ground does not fill — and every proxy in
        // this pipeline has eventually disagreed with the asphalt. Deferred to after
        // loadEntities, where the RoadDeck components exist and the scatter can ask the
        // road itself. Signals, lamps and street signs already ran last; trees and rocks
        // were the one pass that did not.
        // CAPTURED BY VALUE, the three that do not outlive this block: `terrainParams`
        // and `terrainNoise` are scoped to the terrain section and `placeDilate` to this
        // block, so holding references to them and calling later reads freed stack (it
        // segfaulted on the first run of exactly that). Copies are correct as well as
        // safe: the scatter wants the ground AS IT IS NOW, fully carved.
        plantScatter = [&, tpAtTerrain = terrainParams, nz = terrainNoise, placeDilate] {
            // THE FINISHED GROUND, not the one this lambda was built beside. The copy above
            // was taken in the terrain section — BEFORE the lot pass stamped its pads and
            // block grades in — so a tree placed on it stood where the ground USED to be: in
            // the air over a cut (Glenn, 2026-09-21: "I noticed floating shrubs"; measured:
            // 35 of metro_lanes' scenery floating, worst 2.7 m, and 153 of the lattice
            // metro's, worst 6.2 m). This runs after the city now, so it can plant on exactly
            // the surface CDLOD draws.
            TerrainParams tp = tpAtTerrain;
            world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) { tp = c.params; });
            // THE SURFACE CDLOD DRAWS (cdlodDrawnGround). Measured against it, 17 of metro_lanes' 1034 scenery
            // instances and 62 of the lattice metro's 1373 stood > 0.3 m above the drawn ground while sitting
            // exactly on the smooth field at their own point.
            std::function<double(double, double)> drawn = cdlodDrawnGround(world);
            // No CDLOD: the drawn surface is the static grid terrain's (one tile, or chunks),
            // which on a rounded hill sits below the smooth field (floating trees).
            if (!drawn && root.contains("terrain") && root["terrain"].is_object()) {
                const json& tj = root["terrain"];
                double origin, step;
                if (tj.contains("chunks")) {
                    const int cps = std::max(1, tj.value("chunks", 1));
                    const double cs = tj.value("chunkSize", static_cast<double>(tp.size));
                    origin = -cps * cs * 0.5;
                    step = cs / std::max(1, tj.value("chunkResolution", tp.resolution));
                } else {
                    origin = -tp.size * 0.5;
                    step = tp.size / std::max(1, tp.resolution);
                }
                drawn = [tp, nz, origin, step](double x, double z) {
                    return terrainGridSurfaceHeight(tp, nz, x, z, origin, step);
                };
            }
            if (root.contains("vegetation"))
                loadVegetation(root["vegetation"], tp, nz, world,
                               renderer, assets, levelDir, "veg",
                               preLots.grown ? &preLots.lots : nullptr, placeDilate, drawn);
            // A second, denser pass for ground cover (grass/flowers). Same scatter
            // generator with its own params — typically a low maxSlopeDeg so it lands
            // on the gentle, green ground (terrainColor reads steep slopes as rock).
            if (root.contains("foliage"))
                loadVegetation(root["foliage"], tp, nz, world,
                               renderer, assets, levelDir, "foliage", nullptr,
                               placeDilate, drawn);
            // ROCKS (the rock library): a scatter of their own, so stones are tuned apart from
            // trees -- placed by biome and by what the ground is (outcrops on rock, pebbles on dirt).
            if (root.contains("rocks"))
                loadVegetation(root["rocks"], tp, nz, world,
                               renderer, assets, levelDir, "rocks", nullptr,
                               placeDilate, drawn);
            // FORESTS (ADR-0129): real trees near, impostors far, placed by the ground's maps
            // (it lives in the terrain block: the ground cover lays litter under it)
            if (root.contains("terrain") && root["terrain"].contains("forest") && root["terrain"]["forest"].is_object())
            {
                const std::shared_ptr<const TownBeachMask> beaches = townBeachMask(root);
                loadForest(root["terrain"]["forest"], tp, nz, world, renderer, assets, placeDilate, drawn, sealedLotPolys.get(), beaches.get());
            }
            // THE GRASS FIELD (flora plan): not scattered here -- GrassSystem plants it around
            // the camera, from clump meshes and the ground and density rules set up here.
            // GRASS LAYERS (ADR-0130): "grass" is the meadow; "grassLayers" adds more fields, each with a
            // "where": "meadow" (the cover's grass), "tall" (open ground in patches, thickest at forest
            // edges and clearings), "reeds" (a band along the rivers and lake shores, and wet hollows)
            // THE CITY IS SEALED GROUND (Glenn: "There's flowers everywhere!! In the city, it should be
            // confined into the green spaces"): no grass or flowers on the drawn roads (streets, sidewalks,
            // freeways, ramps) or on a building's pad; parks and green lots keep theirs. Both indexes are
            // self-contained (the density runs on worker threads during play)
            auto sealedRoads = std::make_shared<const engine::DrawnRoad>(engine::gatherDrawnRoad(world));
            struct PadIndex {
                std::vector<std::vector<engine::Vec2>> polys;
                std::unordered_map<long long, std::vector<int>> bins;
                double kBin = 32.0;
                static long long key(int i, int j) { return (static_cast<long long>(i) << 32) ^ static_cast<unsigned>(j); }
                bool covers(double x, double z) const {
                    auto it = bins.find(key(static_cast<int>(std::floor(x / kBin)), static_cast<int>(std::floor(z / kBin))));
                    if (it == bins.end()) return false;
                    for (int k : it->second) if (engine::pointInPolygon(polys[static_cast<std::size_t>(k)], engine::Vec2(x, z))) return true;
                    return false;
                }
            };
            auto sealedPads = std::make_shared<PadIndex>();
            for (const engine::Poly2& poly : *sealedLotPolys) {
                    const int k = static_cast<int>(sealedPads->polys.size());
                    sealedPads->polys.push_back(poly);
                    double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
                    for (const engine::Vec2& v : poly) { x0 = std::min(x0, (double)v.x); x1 = std::max(x1, (double)v.x); z0 = std::min(z0, (double)v.y); z1 = std::max(z1, (double)v.y); }
                    const double kb = sealedPads->kBin;
                    for (int j = static_cast<int>(std::floor(z0 / kb)); j <= static_cast<int>(std::floor(z1 / kb)); ++j)
                        for (int i = static_cast<int>(std::floor(x0 / kb)); i <= static_cast<int>(std::floor(x1 / kb)); ++i)
                            sealedPads->bins[PadIndex::key(i, j)].push_back(k);
                }
            LOG_INFO << "[grass] sealed ground: " << sealedRoads->tris.size() << " road triangles, " << sealedPads->polys.size() << " lot polygons (buildings, paved lots, plazas)";
            const std::shared_ptr<const PadIndex> padsRO = sealedPads;
            auto lawnPads = std::make_shared<PadIndex>();
            for (const engine::Poly2& poly : *lawnLotPolys) {
                const int k = static_cast<int>(lawnPads->polys.size());
                lawnPads->polys.push_back(poly);
                double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
                for (const engine::Vec2& v : poly) { x0 = std::min(x0, (double)v.x); x1 = std::max(x1, (double)v.x); z0 = std::min(z0, (double)v.y); z1 = std::max(z1, (double)v.y); }
                const double kb = lawnPads->kBin;
                for (int j = static_cast<int>(std::floor(z0 / kb)); j <= static_cast<int>(std::floor(z1 / kb)); ++j)
                    for (int i = static_cast<int>(std::floor(x0 / kb)); i <= static_cast<int>(std::floor(x1 / kb)); ++i)
                        lawnPads->bins[PadIndex::key(i, j)].push_back(k);
            }
            const std::shared_ptr<const PadIndex> lawnsRO = lawnPads;
            auto managedPads = std::make_shared<PadIndex>();
            for (const engine::Poly2& poly : *managedPolys) {
                const int k = static_cast<int>(managedPads->polys.size());
                managedPads->polys.push_back(poly);
                double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
                for (const engine::Vec2& v : poly) { x0 = std::min(x0, (double)v.x); x1 = std::max(x1, (double)v.x); z0 = std::min(z0, (double)v.y); z1 = std::max(z1, (double)v.y); }
                const double kb = managedPads->kBin;
                for (int j = static_cast<int>(std::floor(z0 / kb)); j <= static_cast<int>(std::floor(z1 / kb)); ++j)
                    for (int i = static_cast<int>(std::floor(x0 / kb)); i <= static_cast<int>(std::floor(x1 / kb)); ++i)
                        managedPads->bins[PadIndex::key(i, j)].push_back(k);
            }
            const std::shared_ptr<const PadIndex> managedRO = managedPads;
            const std::shared_ptr<const TownBeachMask> beachRO = townBeachMask(root);   // (no stones on a town's beach)
            if (!managedPolys->empty()) LOG_INFO << "[grass] managed ground: " << managedPolys->size() << " city blocks mown";
            // A LAWN layer (where: "lawn") mows the city's parks and the campus quad short; with one, the other
            // layers keep off the parks (the meadow stood knee-deep on the quad)
            bool haveLawn = false;
            if (root.contains("grassLayers") && root["grassLayers"].is_array())
                for (const json& gl : root["grassLayers"])
                    haveLawn = haveLawn || (gl.is_object() && gl.value("where", std::string()) == "lawn");
            if (!lawnLotPolys->empty()) LOG_INFO << "[grass] " << lawnLotPolys->size() << " park lawns" << (haveLawn ? ", mown" : "");
            auto plantGrass = [&](const json& gj, const std::string& tag) {
                GrassField gf;
                const double dilate = placeDilate;
                gf.ground = drawn ? drawn
                                  : std::function<double(double, double)>([tp, nz, dilate](double x, double z) {
                                        return terrainHeight(tp, nz, x, z, dilate);
                                    });
                // Where it grows, until the ground-cover map: not on slopes steeper than
                // maxSlopeDeg (thinning over the last 8 degrees), not under the sea, and in
                // soft patches (patchiness 0 = uniform).
                const double maxSlope = gj.value("maxSlopeDeg", 32.0) * 3.14159265358979 / 180.0;
                const double thin = 8.0 * 3.14159265358979 / 180.0;
                const double sea = root.contains("water") ? root["water"].value("seaLevel", -1e30) : -1e30;
                const double patchiness = gj.value("patchiness", tp.cover ? 0.0 : 0.35), patchScale = gj.value("patchScale", 0.045);
                const Noise patches(gj.value("seed", 1u) + 911u);
                const std::shared_ptr<const GroundCover> cover = tp.cover;
                const std::shared_ptr<const Hydrology> hydro = tp.hydro;
                const std::string where = gj.value("where", std::string("meadow"));
                // 0 meadow, 1 tall, 2 reeds, 3 flowers (open meadow patches), 4 clearing (a flower field
                // in a forest clearing), 5 shore (flowers in clumps along the water)
                // GROUND CLUTTER (ADR-0212, ground_clutter.h): "clutter": "stones" (bare earth, scree, rock) or "twigs"
                // (under the trees) -- a layer of small solid meshes, planted as the grass is
                ClutterKind clutterKind = ClutterKind::Stones;
                const bool clutter = gj.contains("clutter") && clutterKindFromName(gj.value("clutter", std::string()), clutterKind);
                const int kind = clutter ? (clutterKind == ClutterKind::Stones ? 7 : 8)
                               : where == "tall" ? 1 : where == "reeds" ? 2 : where == "flowers" ? 3 : where == "clearing" ? 4 : where == "shore" ? 5
                               : where == "lawn" ? 6 : 0;
                const double clumpScale = gj.value("clumpScale", 0.06), clumpCut = gj.value("clumpCut", 0.25);
                // HEATH (ADR-0331): a layer that names it ("cover": "heath") grows on the cover's heath share of the grass;
                // the others give way there by `underHeath` (0.75: a little grass still threads the heather)
                const bool fromHeath = gj.value("cover", std::string("grass")) == "heath";
                const double underHeath = gj.value("underHeath", 0.75);
                const double shore = gj.value("shoreBand", 6.0);
                // MOWN in the city's blocks (managed ground): the meadow at a lawn's height; a lawn layer as it is
                const double mown = gj.value("mownHeight", 0.3);
                if (kind != 6 && !managedRO->polys.empty())
                    gf.height = [managedRO, mown](double x, double z) { return managedRO->covers(x, z) ? mown : 1.0; };
                gf.density = [maxSlope, thin, sea, patchiness, patchScale, patches, cover, hydro, kind, shore, clumpScale, clumpCut, fromHeath, underHeath,
                              sealedRoads, padsRO, lawnsRO, haveLawn, managedRO, beachRO](double x, double z, double y, double slopeCos) {
                    if (y < sea + 0.15) return 0.0;
                    if (kind == 7 && beachRO && beachRO->covers(x, z)) return 0.0;   // a beach town's sand: no stones
                    // the wild layers -- tall grass, meadow flowers, clearings -- keep off the city's managed blocks
                    if ((kind == 1 || kind == 3 || kind == 4 || kind == 7 || kind == 8) && managedRO->covers(x, z)) return 0.0;
                    if (!sealedRoads->empty() && sealedRoads->near(x, z, 0.4)) return 0.0;   // the city's sealed ground
                    if (padsRO->covers(x, z)) return 0.0;
                    // LAWNS: the lawn layer only on the parks, every other layer off them
                    if (kind == 6) return lawnsRO->covers(x, z) && slopeCos > 0.8 ? 1.0 : 0.0;
                    if (haveLawn && lawnsRO->covers(x, z)) return 0.0;
                    if (hydro && hydro->isWet(x, z, 0.3)) return 0.0;   // not in the rivers and lakes
                    const double slope = std::acos(std::clamp(slopeCos, -1.0, 1.0));
                    const TerrainMaps* maps = cover ? cover->params().maps.get() : nullptr;
                    // CLUMPS (Glenn: "not like all along the river but scattered in clumps"): a noise over
                    // the band, cut hard, so the plants stand in stands with open bank between
                    auto clumps = [&](double salt) {
                        const double n = patches.fbm2(x * clumpScale + salt, z * clumpScale - salt, 3);
                        return std::clamp((n - clumpCut) * 5.0, 0.0, 1.0);
                    };
                    if (kind == 7) {   // STONES: where the ground is bare -- earth, scree, rock, the pebbly shore -- in clumps
                        // (and only where a loose stone can lie: none past ~38 deg -- Glenn, 2026-10-20: on the rocky
                        // trial's faces "they float instead of adhering to the surface of the mountain")
                        if (!cover || slopeCos < 0.79) return 0.0;
                        const Cover c = cover->at(x, z, y, slopeCos);
                        double d = 0.08 * c.grass + 0.8 * c.dirt + c.rock + 0.5 * c.sand;
                        if (maps) d += 0.8 * maps->at(x, z).scree;
                        if (hydro) d = std::max(d, hydro->shore(x, z, y));
                        d *= 1.0 - c.snow;
                        return std::clamp(d, 0.0, 1.0) * (0.25 + 0.75 * clumps(23.0));
                    }
                    if (kind == 8) {   // TWIGS: under the canopy, thickest where it is closed
                        if (!cover || !cover->params().forest) return 0.0;
                        const double here = forestCanopy(*cover->params().forest, sea, maps, x, z, y, slope * 57.2957795);
                        return std::clamp((here - 0.3) / 0.4, 0.0, 1.0) * (0.3 + 0.7 * clumps(29.0));
                    }
                    if (kind == 2 || kind == 5) {   // REEDS / SHORE FLOWERS: the fresh water's band, in clumps
                        if (y < sea + 0.6 || slope > 0.25) return 0.0;
                        double d = hydro && hydro->isWet(x, z, shore) ? 1.0 : 0.0;
                        if (kind == 5 && hydro && hydro->isWet(x, z, 0.8)) d = 0.0;   // flowers keep a step back
                        if (maps && kind == 2) d = std::max(d, std::clamp((maps->at(x, z).wet - 0.75) * 5.0, 0.0, 1.0) * (slope < 0.1 ? 1.0 : 0.0));
                        if (d <= 0.0) return 0.0;
                        return d * clumps(kind == 2 ? 0.0 : 41.0);
                    }
                    // With a ground-cover map the cover decides (grass stops at sand, rock and
                    // bare earth, raggedly); without one, the slope rule.
                    double d = std::clamp((maxSlope - slope) / thin, 0.0, 1.0);
                    if (cover) {
                        const Cover cv = cover->at(x, z, y, slopeCos);
                        d = cv.grass * (fromHeath ? cv.heath : 1.0 - underHeath * cv.heath);
                    } else if (fromHeath) {
                        return 0.0;
                    }
                    if (hydro && d > 0.0) d *= 1.0 - 0.85 * hydro->shore(x, z, y);   // the pebbly shore (ADR-0131)
                    if (kind == 3 || kind == 4) {   // FLOWERS: patches of open meadow / a field in a forest clearing
                        if (!cover || !cover->params().forest) return kind == 3 ? d * clumps(7.0) : 0.0;
                        const ForestParams& fp = *cover->params().forest;
                        const double here = forestCanopy(fp, sea, maps, x, z, y, slope * 57.2957795);
                        if (kind == 3) return d * (1.0 - here) * clumps(7.0);
                        // a clearing: open here, forest all round (the canopy 70 m off, in four directions)
                        double round = 0.0;
                        for (int k = 0; k < 4; ++k) {
                            const double a = k * 1.5707963 + 0.4;
                            round += forestCanopy(fp, sea, maps, x + 70.0 * std::cos(a), z + 70.0 * std::sin(a), y, slope * 57.2957795);
                        }
                        round *= 0.25;
                        return d * (1.0 - here) * std::clamp((round - 0.3) * 3.0, 0.0, 1.0) * clumps(13.0);
                    }
                    if (kind == 1) {   // TALL GRASS: in drifts on open ground, thickest along forest edges
                        const double drift = std::clamp((patches.fbm2(x * 0.011 + 3.0, z * 0.011 - 5.0, 3) + 0.05) * 3.0, 0.0, 1.0);
                        double edge = 0.0;
                        if (cover && cover->params().forest) {
                            const double c = forestCanopy(*cover->params().forest, sea, maps, x, z, y, slope * 57.2957795);
                            edge = c * (1.0 - c) * 4.0;   // 1 at a half-covered edge, 0 in the open and deep inside
                        }
                        d *= std::max(drift, 0.9 * edge);
                    }
                    if (patchiness > 0.0) {
                        const double n = patches.fbm2(x * patchScale, z * patchScale, 3);   // about -1..1
                        d *= std::clamp(1.0 - patchiness + n * 1.4, 0.0, 1.0);
                    }
                    return d;
                };
                auto colour = [&](const char* key, Vec3 fallback) {
                    if (gj.contains(key) && gj[key].is_array() && gj[key].size() == 3)
                        return Vec3(gj[key][0].get<double>(), gj[key][1].get<double>(), gj[key][2].get<double>());
                    return fallback;
                };
                GrassClumpParams cp;
                cp.blades = gj.value("blades", cp.blades);
                cp.height = gj.value("height", cp.height);
                gf.bladeHeight = cp.height;
                cp.width = gj.value("width", cp.width);
                cp.radius = gj.value("clumpRadius", cp.radius);
                cp.lean = gj.value("lean", cp.lean);
                cp.rootColor = colour("rootColor", cp.rootColor);
                cp.tipColor = colour("tipColor", cp.tipColor);
                cp.flowers = gj.value("flowers", cp.flowers);
                cp.petals = gj.value("petals", cp.petals);
                cp.flowerSize = gj.value("flowerSize", cp.flowerSize);
                std::vector<Vec3> flowerColors;   // "flowerColors": a colour a variant
                if (gj.contains("flowerColors") && gj["flowerColors"].is_array())
                    for (const auto& c : gj["flowerColors"])
                        if (c.is_array() && c.size() == 3) flowerColors.emplace_back(c[0].get<double>(), c[1].get<double>(), c[2].get<double>());
                const int variants = std::max(1, gj.value("variants", 4));
                gf.seed = gj.value("seed", 1u);
                // Each variant is tinted a little differently (warmer / cooler, lighter / darker), so
                // the field mottles instead of reading as one flat green.
                const double tint = gj.value("variantTint", 0.14);
                for (int v = 0; v < variants && clutter; ++v)
                    gf.clumps.push_back(assets.acquireMesh(groundClutter(clutterKind, gf.seed * 131u + static_cast<uint32_t>(v), gj.value("size", 0.5)),
                                                           tag + ":clutter:" + std::to_string(v)));
                for (int v = 0; v < variants && !clutter; ++v) {
                    GrassClumpParams vp = cp;
                    const double t = variants > 1 ? (static_cast<double>(v) / (variants - 1)) * 2.0 - 1.0 : 0.0;   // -1..1
                    vp.tipColor = Vec3(cp.tipColor.x * (1.0 + tint * t), cp.tipColor.y * (1.0 + tint * 0.4 * t),
                                       cp.tipColor.z * (1.0 - tint * t));
                    vp.rootColor = cp.rootColor * (1.0 - 0.5 * tint * t);
                    if (!flowerColors.empty()) {
                        vp.flowerColor = flowerColors[static_cast<std::size_t>(v) % flowerColors.size()];
                        vp.petals = cp.petals + (v % 3 == 2 ? 1 : 0);
                    }
                    gf.clumps.push_back(assets.acquireMesh(grassClump(gf.seed * 131u + static_cast<uint32_t>(v), vp),
                                                           tag + ":clump:" + std::to_string(v)));
                }
                gf.spacing = gj.value("spacing", gf.spacing);
                gf.nearRadius = gj.value("nearRadius", gf.nearRadius);
                gf.radius = gj.value("radius", gf.radius);
                gf.fadeStart = gj.value("fadeStart", gf.fadeStart);
                gf.fadeEnd = gj.value("fadeEnd", gf.fadeEnd);
                gf.material.albedo = Vec3(1, 1, 1);   // the vertex colours are the grass
                // fully rough by default (#51: against a low sun the 0.85 sheen washed the meadow out pale)
                gf.material.roughness = static_cast<float>(gj.value("roughness", 1.0));
                gf.material.metallic = 0.0f;
                gf.material.opacity = 1.0f;
                gf.material.flags = RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_WIND | RenderMaterial::FLAG_TWO_SIDED;
                gf.material.fadeStart = static_cast<float>(gf.fadeStart);
                gf.material.fadeEnd = static_cast<float>(gf.fadeEnd);
                if (clutter) {   // solid, still, nothing a leg wades through; stones in the ground's own rock
                    gf.material.flags = RenderMaterial::FLAG_GRASS | RenderMaterial::FLAG_CLUTTER;
                    gf.material.roughness = 0.9f;
                    gf.bladeHeight = 0.0;
                    gf.alignToGround = true;
                    if (clutterKind == ClutterKind::Stones)
                        gf.material.albedo = colour("color", tp.cover ? tp.cover->params().rock * 1.1 : Vec3(0.13, 0.12, 0.105));
                }
                // THE FAR FIELD: cards of baked blades beyond the clumps, growing in as they fade
                if (gj.value("cards", !clutter)) {
                    const TextureData ct = grassCardTexture(gf.seed * 7919u + 3u, cp, flowerColors);
                    gf.card = assets.acquireMesh(grassCardMesh(cp), tag + ":card");
                    gf.cardSpacing = gj.value("cardSpacing", gf.cardSpacing);
                    gf.cardRadius = gj.value("cardRadius", gf.cardRadius);
                    gf.cardFadeIn = gj.value("cardFadeIn", gf.fadeStart - 6.0);
                    gf.cardFadeOut = gj.value("cardFadeOut", gf.cardFadeOut);
                    RenderMaterial cm = gf.material;
                    cm.albedoMap = renderer.uploadTexture(ct.width, ct.height, ct.channels, ct.pixels.data());
                    cm.flags |= RenderMaterial::FLAG_ALPHA_TEST;
                    cm.fadeInStart = static_cast<float>(gf.cardFadeIn);
                    cm.fadeInEnd = static_cast<float>(gf.fadeEnd - 4.0);
                    cm.fadeStart = static_cast<float>(gf.cardRadius - gf.cardFadeOut);
                    cm.fadeEnd = static_cast<float>(gf.cardRadius);
                    gf.cardMaterial = cm;
                }
                const Entity ge = world.create();
                world.add<GrassField>(ge, std::move(gf));
            };
            if (root.contains("grass") && root["grass"].is_object()) plantGrass(root["grass"], "grass");
            if (root.contains("grassLayers") && root["grassLayers"].is_array())
                for (std::size_t li = 0; li < root["grassLayers"].size(); ++li)
                    if (root["grassLayers"][li].is_object()) plantGrass(root["grassLayers"][li], "grass" + std::to_string(li + 1));
        };
    }

    // RT_POKE_REPORT=1: measure the REAL renderer's ground against the decks.
    // The headless probe approximated the CDLOD sample as "terrainHeight at the
    // test point with a dilated footprint" — but the device interpolates BETWEEN
    // GRID CORNERS, and a corner just past the dilation sits on natural ground,
    // tilting its triangle up through the deck. This report uses the loader's
    // FINAL flatten set and the exact per-LOD grid formula (size/step/dilate as
    // generateLodNodeMesh), so its numbers are the game's numbers.
    if (std::getenv("RT_POKE_REPORT") && root.contains("terrain")) {
        TerrainParams tpFull;   // the FINAL carved params (with index)
        int pNumLods = 6, pGridRes = 32;
        world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) {
            tpFull = c.params;
            pNumLods = c.numLods;
            pGridRes = c.gridRes;
        });
        Noise pnNoise(root["terrain"].value("seed", 0u));
        TerrainParams pokeBare = tpFull;   // (RT_POKE_DUMP: the ground without any flatten, to tell a stamp from the grid)
        pokeBare.flatten.clear(); pokeBare.flattenIndex.reset();
        float pWorldHalf = root["terrain"]["cdlod"].value("worldHalf", 1024.0);
        for (int lvl = 0; lvl < 3; ++lvl) {
            const double nodeSize = pWorldHalf * 2.0 / std::pow(2.0, pNumLods - 1 - lvl);
            const double step = nodeSize / pGridRes;
            const double dil = step * 1.45;   // mirror generateLodNodeMesh
            auto gridH = [&](int gi, int gj) {
                double y = terrainHeight(tpFull, pnNoise, gi * step, gj * step, dil);
                if (tpFull.flattenIndex) {   // mirror generateLodNodeMesh's Fix A clamp
                    const double rp = roadPlaneNear(*tpFull.flattenIndex, tpFull.flatten,
                                                    gi * step, gj * step, step * 1.6);
                    if (rp < 1e29 &&
                        !padPlaneAbove(*tpFull.flattenIndex, tpFull.flatten,
                                       gi * step, gj * step, rp))
                        y = std::min(y, rp);
                }
                return y;
            };
            // DENSE poke map (device feedback: point samples between verts miss
            // pokes — cover the whole deck area; heightfield-vs-heightfield on a
            // dense grid IS the ray-cast-down). Deck height comes from the SAME
            // reconciled chain profiles the mesher rides, not the carve proxy.
            long n = 0, poke = 0, pokeCovered = 0, pokeHole = 0;
            double worst = 0, wx = 0, wz = 0;
            // WHAT THERE IS TO MEASURE. A lattice level re-derives its chains from the recipe
            // nets the pre-pass ran; a city built by another builder has no recipe to re-derive
            // and publishes its deck instead (RoadDeck), which IS the surface the question is
            // about. Without this the report walked an empty preNets list on a lane-built city
            // and answered "0 of 0 samples" — a gate that cannot fail is not a gate.
            struct PokeSet {
                std::vector<UnionSpine> spines;
                std::vector<std::vector<double>> profs;
                double sidewalk = 3.5, lift = 0.08;
                // A PUBLISHED deck (a lane-built city): its carriageways stand side by side at different heights
                // (a freeway's terraces, a ramp in the cut below it), so the deck at a point is the one whose
                // CARRIAGEWAY is nearest (distance past its half-width), not the nearest centreline -- which took
                // a ramp 2 m off its edge for the freeway the point stood on and called the cut slope between
                // them a 5 m poke. And only a street has a sidewalk beside it: past a freeway's, a ramp's, a
                // track's or a footway's edge is its slope, not a deck.
                bool published = false;
            };
            std::vector<PokeSet> pokeSets;
#ifdef RT_ROADS_LANES
            // ...from the BUNDLE, not from the world. This report runs in the terrain section,
            // hundreds of lines before loadEntities, so the RoadDeck components a lane-built
            // city publishes do not exist yet — reading the world here finds nothing and the
            // report silently answers "0 of 0" all over again. The city's deck is already on
            // disk in the bundle the terrain pre-pass obtained a moment ago.
            if (pokeSets.empty() && g_lanes.bundle) {
                engine::roads::lanes::CityProducts cp;
                std::string pokeErr;
                if (engine::roads::lanes::readCityProducts(*g_lanes.bundle, 0, cp, &pokeErr) &&
                    !cp.deck.spines.empty()) {
                    PokeSet ps;
                    ps.sidewalk = g_lanes.pavedSidewalk > 0.0 ? g_lanes.pavedSidewalk : g_lanes.sidewalk;   // (the drawn band)
                    ps.lift = 0.0;               // a published deck's yAbs IS the surface
                    ps.published = true;
                    ps.spines = cp.deck.spines;
                    ps.profs.reserve(ps.spines.size());
                    for (const UnionSpine& sp : ps.spines) ps.profs.push_back(sp.yAbs);
                    pokeSets.push_back(std::move(ps));
                } else if (!pokeErr.empty()) {
                    LOG_WARN << "[poke] no deck to measure: " << pokeErr;
                }
            }
#endif
            for (const PokeSet& pokeSet : pokeSets) {
                const std::vector<UnionSpine>& spines = pokeSet.spines;
                const std::vector<std::vector<double>>& profs = pokeSet.profs;
                // Segment spatial hash: the DECK at a point is the NEAREST
                // spine's profile (weldSolid::heightOf) — comparing a sample
                // against its OWN chain's profile miscounted junction overlaps
                // where a closer, higher chain owns the surface (the immortal
                // 0.9432 m "poke" was this instrument error, not terrain).
                struct SegRef { int si, i; };
                std::map<std::pair<int, int>, std::vector<SegRef>> segGrid;
                const double segCell = 25.0;
                auto cellOf = [&](double x, double z) {
                    return std::make_pair((int)std::floor(x / segCell),
                                          (int)std::floor(z / segCell));
                };
                for (int si2 = 0; si2 < (int)spines.size(); ++si2) {
                    if (profs[si2].size() < 2) continue;
                    const auto& pp = spines[si2].points;
                    for (int i2 = 0; i2 + 1 < (int)pp.size(); ++i2) {
                        const auto c0 = cellOf(std::min(pp[i2].x, pp[i2 + 1].x),
                                               std::min(pp[i2].y, pp[i2 + 1].y));
                        const auto c1 = cellOf(std::max(pp[i2].x, pp[i2 + 1].x),
                                               std::max(pp[i2].y, pp[i2 + 1].y));
                        for (int gx = c0.first; gx <= c1.first; ++gx)
                            for (int gz = c0.second; gz <= c1.second; ++gz)
                                segGrid[{gx, gz}].push_back({si2, i2});
                    }
                }
                auto deckNearest = [&](const Vec2& q, double fallback) {
                    double bestD2 = 1e30, h = fallback;
                    const auto cq = cellOf(q.x, q.y);
                    for (int gx = cq.first - 1; gx <= cq.first + 1; ++gx)
                        for (int gz = cq.second - 1; gz <= cq.second + 1; ++gz) {
                            auto it = segGrid.find({gx, gz});
                            if (it == segGrid.end()) continue;
                            for (const SegRef& sr : it->second) {
                                const auto& pp = spines[sr.si].points;
                                Vec2 ab = pp[sr.i + 1] - pp[sr.i];
                                double L2 = ab.lengthSquared();
                                double tt = L2 < 1e-12 ? 0.0
                                    : std::max(0.0, std::min(1.0, dot(q - pp[sr.i], ab) / L2));
                                double d2 = (q - (pp[sr.i] + ab * tt)).lengthSquared();
                                if (pokeSet.published) {   // (signed: distance past the carriageway's edge)
                                    const double de = std::sqrt(d2) - spines[sr.si].halfWidth;
                                    d2 = de < 0.0 ? -de * de : de * de;
                                }
                                if (d2 < bestD2) {
                                    bestD2 = d2;
                                    h = profs[sr.si][sr.i] +
                                        (profs[sr.si][sr.i + 1] - profs[sr.si][sr.i]) * tt;
                                    // a published DRAWN SECTION (ADR-0223): the deck is not level across, and the
                                    // ground finish follows it -- measured against the centreline, the high edge of
                                    // every tilted street read as a poke (metro 12.5k -> 32k)
                                    const UnionSpine& sp = spines[sr.si];
                                    if (pokeSet.published && sp.yLeft.size() == pp.size() && sp.yAbs.size() == pp.size() && L2 > 1e-12) {
                                        const double lateral = dot(q - pp[sr.i], Vec2(-ab.y, ab.x)) / std::sqrt(L2);
                                        h += sp.sectionY(sr.i, tt, lateral) - (sp.yAbs[sr.i] + (sp.yAbs[sr.i + 1] - sp.yAbs[sr.i]) * tt);
                                    }
                                }
                            }
                        }
                    return h;
                };
                // JUNCTION DUMP (RT_JUNCTION_DUMP="x,z,radius,path"): every
                // surface that could carry a step at one junction, at the
                // SAME stations, so the step is attributed to ONE of them
                // instead of argued about. Per chain with an endpoint within
                // `radius` of (x,z), 1 m stations from the node outward to
                // radius+40: natural ground, the solved deck P, the nearest-
                // spine deck the pad rides, the carve target (road regions
                // only), the final analytic terrain, and the LOD0 tile's own
                // bilinear interpolation. Plus `nodeSpread`: the max arm-to-arm
                // difference of the solved endpoints sharing that node key —
                // the deck profile is grade-clamped per pair (lower-only ease,
                // weldChainProfiles), so a cliff at a junction can only be arms
                // DISAGREEING at the node and the pad chording across it.
                // Written once, at LOD 0. Device: "that road T-junction is
                // really bad ... it creates this bad dip in the road".
                if (lvl == 0 && std::getenv("RT_JUNCTION_DUMP")) {
                    double jx = 0, jz = 0, jr = 30;
                    char jpath[512] = {0};
                    if (std::sscanf(std::getenv("RT_JUNCTION_DUMP"), "%lf,%lf,%lf,%511s",
                                    &jx, &jz, &jr, jpath) == 4) {
                        auto nodeKey = [](const Vec2& v) {
                            return std::make_pair(
                                static_cast<long long>(std::llround(v.x * 8)),
                                static_cast<long long>(std::llround(v.y * 8)));
                        };
                        // Arm endpoint heights per node key, for nodeSpread.
                        std::map<std::pair<long long, long long>,
                                 std::vector<std::pair<int, double>>> arms;
                        for (int s2 = 0; s2 < (int)spines.size(); ++s2) {
                            if (profs[s2].size() < 2 || spines[s2].closed) continue;
                            const auto& pp = spines[s2].points;
                            arms[nodeKey(pp.front())].push_back({s2, profs[s2].front()});
                            arms[nodeKey(pp.back())].push_back({s2, profs[s2].back()});
                        }
                        std::ofstream jf(jpath, std::ios::app);
                        jf << "# junction dump at (" << jx << "," << jz << ") r=" << jr
                           << " net.sidewalk=" << pokeSet.sidewalk << "\n";
                        const Vec2 J(jx, jz);
                        for (const auto& kv : arms) {
                            const Vec2 nv(kv.first.first / 8.0, kv.first.second / 8.0);
                            if ((nv - J).length() > jr) continue;
                            double lo = 1e30, hi = -1e30;
                            for (const auto& a : kv.second) {
                                lo = std::min(lo, a.second);
                                hi = std::max(hi, a.second);
                            }
                            // Per arm: the flags that EXEMPT a chain from the
                            // node fold and from the carve (authored deck /
                            // layer) — an at-grade road wearing them floats.
                            std::ostringstream armsTxt;
                            for (const auto& a : kv.second) {
                                const UnionSpine& sp2 = spines[a.first];
                                armsTxt << " chain" << a.first << "=" << a.second
                                        << "{klass=" << static_cast<int>(sp2.klass)
                                        << " yAbs=" << sp2.yAbs.size()
                                        << " authoredDeck=" << sp2.authoredDeck
                                        << " layer=" << sp2.layer
                                        << " closed=" << sp2.closed
                                        << " pts=" << sp2.points.size() << "}";
                            }
                            jf << "# node (" << nv.x << "," << nv.y << ") arms=" << kv.second.size()
                               << " nodeSpread=" << (hi - lo) << " [" << armsTxt.str() << " ]\n";
                            LOG_INFO << "[junction-dump] node (" << nv.x << "," << nv.y
                                     << ") arms=" << kv.second.size()
                                     << " nodeSpread=" << (hi - lo) << " m ["
                                     << armsTxt.str() << " ]";
                        }
                        jf << "chain,fromFront,s,x,z,natural,deckP,deckNearest,"
                              "carveTarget,finalAnalytic,lod0Tile,klass\n";
                        // The LOD0 tile's bilinear interpolation of gridH.
                        auto tile0 = [&](double x, double z) {
                            const double gx = std::floor(x / step), gz = std::floor(z / step);
                            const double fx = x / step - gx, fz = z / step - gz;
                            const int gi = (int)gx, gj = (int)gz;
                            return gridH(gi, gj) * (1 - fx) * (1 - fz) +
                                   gridH(gi + 1, gj) * fx * (1 - fz) +
                                   gridH(gi, gj + 1) * (1 - fx) * fz +
                                   gridH(gi + 1, gj + 1) * fx * fz;
                        };
                        for (int s2 = 0; s2 < (int)spines.size(); ++s2) {
                            if (profs[s2].size() < 2) continue;
                            const auto& pp = spines[s2].points;
                            const int n2 = (int)pp.size();
                            for (int fromFront = 1; fromFront >= 0; --fromFront) {
                                const Vec2& end = fromFront ? pp.front() : pp.back();
                                if ((end - J).length() > jr) continue;
                                // Walk 1 m stations from this end along the chain.
                                double sAcc = 0.0;
                                int seg = fromFront ? 0 : n2 - 2;
                                double segT = 0.0;
                                for (double s = 0.0; s <= jr + 40.0; s += 1.0) {
                                    // advance to station s
                                    while (true) {
                                        const Vec2 a = fromFront ? pp[seg] : pp[seg + 1];
                                        const Vec2 b = fromFront ? pp[seg + 1] : pp[seg];
                                        const double L = (b - a).length();
                                        if (sAcc + L * (1.0 - segT) >= s || L < 1e-9) {
                                            const double need = s - sAcc;
                                            const double t2 = L < 1e-9 ? 0.0
                                                : std::min(1.0, segT + need / L);
                                            const Vec2 q = a + (b - a) * t2;
                                            const double pa = fromFront ? profs[s2][seg]
                                                                        : profs[s2][seg + 1];
                                            const double pb = fromFront ? profs[s2][seg + 1]
                                                                        : profs[s2][seg];
                                            const double P = pa + (pb - pa) * t2;
                                            const double nat = levelGround(q.x, q.y);
                                            const double carve =
                                                nat;   // (no road carve regions: a lane city's ground is its earthwork)
                                            const double fin =
                                                terrainHeight(tpFull, pnNoise, q.x, q.y);
                                            jf << s2 << "," << fromFront << "," << s << ","
                                               << q.x << "," << q.y << "," << nat << ","
                                               << P << "," << deckNearest(q, P) << ","
                                               << carve << "," << fin << ","
                                               << tile0(q.x, q.y) << ","
                                               << static_cast<int>(spines[s2].klass) << "\n";
                                            break;
                                        }
                                        sAcc += L * (1.0 - segT);
                                        segT = 0.0;
                                        if (fromFront ? (++seg >= n2 - 1) : (--seg < 0)) {
                                            seg = -1; break;
                                        }
                                    }
                                    if (seg < 0) break;
                                }
                            }
                        }
                        LOG_INFO << "[junction-dump] wrote " << jpath;
                    }
                }
                for (std::size_t si = 0; si < spines.size(); ++si) {
                    const auto& pts = spines[si].points;
                    if (profs[si].size() < 2) continue;
                    const bool kerbside = !pokeSet.published ||
                        (!spines[si].authoredDeck && spines[si].use == UnionSpine::Use::Road);
                    const double hw = spines[si].halfWidth + (kerbside ? pokeSet.sidewalk : 0.0) - 0.3;
                    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                        Vec2 d2v = pts[i + 1] - pts[i];
                        const double L = d2v.length();
                        if (L < 1e-9) continue;
                        d2v = d2v * (1.0 / L);
                        const Vec2 nrm(-d2v.y, d2v.x);
                        const int segs = std::max(1, (int)(L / 2.0));
                        const int lats = std::max(2, (int)(hw / 1.5));
                        for (int s = 0; s <= segs; ++s) {
                            const double t = (double)s / segs;
                            const Vec2 qc = pts[i] + (pts[i + 1] - pts[i]) * t;
                            const double ownDeck =
                                profs[si][i] + (profs[si][i + 1] - profs[si][i]) * t +
                                0.0;
                            for (int li = -lats; li <= lats; ++li) {
                                const Vec2 q = qc + nrm * (hw * li / (double)lats);
                                const double deck = deckNearest(q, ownDeck) + pokeSet.lift;
                                const double fx = q.x / step, fz = q.y / step;
                                const int gi = (int)std::floor(fx), gj = (int)std::floor(fz);
                                const double u = fx - gi, v = fz - gj;
                                const double gh = gridH(gi, gj) * (1 - u) * (1 - v) +
                                                  gridH(gi + 1, gj) * u * (1 - v) +
                                                  gridH(gi, gj + 1) * (1 - u) * v +
                                                  gridH(gi + 1, gj + 1) * u * v;
                                ++n;
                                const double dd = gh - deck;
                                // RT_POKE_SITE="x,z": full autopsy of samples
                                // within 3 m of the given point — deck source,
                                // corner heights, and what the corner clamp saw.
                                // Several sites: "x,z;x,z;...".
                                if (const char* site = std::getenv("RT_POKE_SITE")) {
                                    bool near = false;
                                    for (const char* c = site; c && *c; c = std::strchr(c, ';') ? std::strchr(c, ';') + 1 : nullptr) {
                                        double sx = 0, sz = 0;
                                        if (sscanf(c, "%lf,%lf", &sx, &sz) == 2 && std::hypot(q.x - sx, q.y - sz) < 3.0) { near = true; break; }
                                    }
                                    if (near && lvl == 0) {
                                        LOG_INFO << "[poke-site] q=(" << q.x << "," << q.y
                                                 << ") gh=" << gh << " deck=" << deck
                                                 << " ownDeck=" << ownDeck
                                                 << " dd=" << dd << " chain=" << si
                                                 << " hw=" << spines[si].halfWidth;
                                        // every region reaching q, inside or by its feather (a road's, a pad's, a
                                        // terrace's: the lanes sidewalk is no region, so a pad's feather lifts it):
                                        for (std::size_t ri = 0; ri < tpFull.flatten.size(); ++ri) {
                                            const TerrainFlatten& r = tpFull.flatten[ri];
                                            if (r.polygon.size() < 3) continue;
                                            const double reach = r.falloff + dil;
                                            if (q.x < r.minX - reach || q.x > r.maxX + reach ||
                                                q.y < r.minZ - reach || q.y > r.maxZ + reach) continue;
                                            auto inPoly = [&](double px, double pz) {
                                                bool in = false;
                                                size_t np = r.polygon.size();
                                                for (size_t a = 0, b = np - 1; a < np; b = a++) {
                                                    double xi = r.polygon[a].x, zi = r.polygon[a].z;
                                                    double xj = r.polygon[b].x, zj = r.polygon[b].z;
                                                    if (((zi > pz) != (zj > pz)) &&
                                                        (px < (xj - xi) * (pz - zi) / (zj - zi) + xi))
                                                        in = !in;
                                                }
                                                return in;
                                            };
                                            auto distPoly = [&](double px, double pz) {
                                                double bd = 1e30;
                                                size_t np = r.polygon.size();
                                                for (size_t a = 0, b = np - 1; a < np; b = a++) {
                                                    double ax = r.polygon[b].x, az = r.polygon[b].z;
                                                    double ex = r.polygon[a].x - ax,
                                                           ez = r.polygon[a].z - az;
                                                    double l2 = ex * ex + ez * ez;
                                                    double tt = l2 > 1e-12
                                                        ? std::max(0.0, std::min(1.0,
                                                              ((px - ax) * ex + (pz - az) * ez) / l2))
                                                        : 0.0;
                                                    double ddx = px - (ax + ex * tt),
                                                           ddz = pz - (az + ez * tt);
                                                    bd = std::min(bd, std::sqrt(ddx * ddx + ddz * ddz));
                                                }
                                                return bd;
                                            };
                                            const bool insideR = inPoly(q.x, q.y);
                                            const double dR = insideR ? 0.0 : distPoly(q.x, q.y);
                                            if (!insideR && dR > reach) continue;
                                            LOG_INFO << "[poke-site]   region#" << ri
                                                     << " priority=" << r.priority << " owner=" << r.owner
                                                     << " plane=" << r.planeY(q.x, q.y) << " falloff=" << r.falloff
                                                     << (insideR ? " INSIDE" : dR <= dil ? " (dilated)" : " feather d=") << (insideR || dR <= dil ? std::string() : std::to_string(dR))
                                                     << " bbox x[" << r.minX << "," << r.maxX << "] z[" << r.minZ << "," << r.maxZ << "] verts " << r.polygon.size();
                                        }
                                        int mine = 0;
                                        for (std::size_t ri = 0; ri < tpFull.flatten.size(); ++ri) {
                                            const TerrainFlatten& r = tpFull.flatten[ri];
                                            if (r.owner != (int)si) continue;
                                            ++mine;
                                            if (std::abs((r.minX + r.maxX) * 0.5 - q.x) < 40 &&
                                                std::abs((r.minZ + r.maxZ) * 0.5 - q.y) < 40)
                                                LOG_INFO << "[poke-site]   my-chain region#"
                                                         << ri << " bbox x["
                                                         << r.minX << "," << r.maxX << "] z["
                                                         << r.minZ << "," << r.maxZ
                                                         << "] plane@q=" << r.planeY(q.x, q.y);
                                        }
                                        LOG_INFO << "[poke-site]   chain " << si
                                                 << " owns " << mine << " regions total";
                                        for (int cj = 0; cj <= 1; ++cj)
                                            for (int ci = 0; ci <= 1; ++ci) {
                                                const double cxw = (gi + ci) * step;
                                                const double czw = (gj + cj) * step;
                                                const double raw = terrainHeight(
                                                    tpFull, pnNoise, cxw, czw, dil);
                                                double rp = 1e30;
                                                if (tpFull.flattenIndex)
                                                    rp = roadPlaneNear(*tpFull.flattenIndex,
                                                                       tpFull.flatten, cxw,
                                                                       czw, step * 1.6);
                                                const bool cov = tpFull.flattenIndex &&
                                                    flattenCovers(*tpFull.flattenIndex,
                                                                  tpFull.flatten, cxw, czw,
                                                                  dil);
                                                LOG_INFO << "[poke-site]   corner("
                                                         << cxw << "," << czw
                                                         << ") raw=" << raw
                                                         << " roadPlane="
                                                         << (rp < 1e29 ? rp : -999)
                                                         << " covered=" << cov;
                                            }
                                    }
                                }
                                if (dd > 0.05) {
                                    ++poke;
                                    // RT_POKE_DUMP=<path>: every poke site with
                                    // the owning chain's sample count, so a
                                    // count change can be attributed by place
                                    // and by chain shape (e.g. two-point
                                    // chains that were never graded before).
                                    if (const char* pd = std::getenv("RT_POKE_DUMP")) {
                                        static std::ofstream pf(pd);
                                        // endl: the viewer is usually killed,
                                        // not exited, so the tail must be on
                                        // disk already (a buffered run lost the
                                        // last ~125 LOD2 sites).
                                        pf << lvl << "," << q.x << "," << q.y << ","
                                           << dd << "," << si << ","
                                           << spines[si].points.size() << "," << hw * li / (double)lats << ","
                                           << spines[si].halfWidth << "," << static_cast<int>(spines[si].klass) << ","
                                           << deck << "," << terrainHeight(pokeBare, pnNoise, q.x, q.y, dil) << ","
                                           << tpFull.flatten.size() << std::endl;
                                    }
                                    if (dd > worst) { worst = dd; wx = q.x; wz = q.y; }
                                    if (dd > 0.3) {
                                        const bool covered = tpFull.flattenIndex &&
                                            flattenCovers(*tpFull.flattenIndex,
                                                          tpFull.flatten, q.x, q.y, dil);
                                        if (covered) ++pokeCovered; else ++pokeHole;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            g_pokeReport.lods = lvl + 1;
            g_pokeReport.samples[lvl] = n;
            g_pokeReport.pokes[lvl] = poke;
            g_pokeReport.worst[lvl] = worst;
            g_pokeReport.worstX[lvl] = wx;
            g_pokeReport.worstZ[lvl] = wz;
            LOG_INFO << "[poke-report] LOD " << lvl << " (step " << step << "m): "
                     << poke << "/" << n << " samples poke ("
                     << (n ? 100.0 * poke / n : 0.0) << "%), worst " << worst
                     << "m @ (" << wx << "," << wz << ")  [>0.3m: "
                     << pokeCovered << " inside a footprint, " << pokeHole
                     << " coverage holes]";
        }
    }
    {
#ifdef RT_ROADS_LANES
        g_lanes.sidewalk = root.contains("citysim") && root["citysim"].is_object() ? root["citysim"].value("sidewalk", 4.0) : 4.0;
#endif
        loadStage("terrain + lot pre-pass");
        loadEntities(root["entities"], root, world, renderer, assets, levelDir,
                     editorMode, &scriptCache,
                     entityGround ? &entityGround : nullptr);
        // THE CITY EXISTS NOW, so the scatter can ask the roads themselves where they
        // are instead of asking a set that was only ever a stand-in for them.
        if (plantScatter) { loadStage("scatter"); plantScatter(); }
#ifdef RT_ROADS_LANES
        // A lab level has no terrain entity: the lanelab grid is the ground the lots grade
        // on and the building pads sample (published by loadLanesEntity).
        if (!entityGround && g_lanes.ground) entityGround = g_lanes.ground;
#endif
    // (2e: the corridor document entity carries no mesh — the freeway IS the
    // road entity's mesh, built from the baked graph by the one mesher.)

    }

    // POOLS (the movement lab's): still water in a box, in a level with no terrain -- the surface drawn as the
    // sea's is (depth and edge baked into the mesh for the Water shader), and a WaterPool for the swimmer.
    // THE PLAYGROUND (engine/playground.h): the swings and monkey bars the player can use. The frames are the
    // level's own blocks; a swing's chains and seat are drawn here, hanging from its pivot, turned as it swings.
    if (root.contains("playground") && root["playground"].is_array()) {
        auto v3 = [](const json& a, Vec3 d) {
            return a.is_array() && a.size() == 3 ? Vec3(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()) : d;
        };
        for (const json& pj : root["playground"]) {
            const std::string kind = pj.value("kind", std::string());
            if (kind == "swing") {
                PlaySwing sw;
                sw.pivot = v3(pj.value("pivot", json()), Vec3(0, 2.5, 0));
                sw.length = pj.value("length", 2.0);
                Vec3 fwd = v3(pj.value("forward", json()), Vec3(0, 0, 1));
                fwd.y = 0;
                sw.forward = fwd.lengthSquared() > 1e-8 ? normalize(fwd) : Vec3(0, 0, 1);
                // the chains and the seat, along -y from the origin (the pivot), across the swing's side axis
                RenderMesh seat;
                const Vec3 side = normalize(cross(Vec3(0, 1, 0), sw.forward));
                for (Real s : {-0.22, 0.22})
                    MeshBuilder::emitBox(seat, MeshFrame::centred(side * s + Vec3(0, -sw.length * 0.5, 0),
                                                                  Vec3(0.025, sw.length, 0.025), side, Vec3(0, 1, 0),
                                                                  sw.forward),
                                         Vec3(0.6, 0.62, 0.65));
                MeshBuilder::emitBox(seat, MeshFrame::centred(Vec3(0, -sw.length, 0), Vec3(0.5, 0.05, 0.22), side,
                                                              Vec3(0, 1, 0), sw.forward),
                                     Vec3(0.08, 0.08, 0.09));
                const Entity se = world.create();
                Transform st;
                st.position = sw.pivot;
                world.add<Transform>(se, st);
                world.add<PrevTransform>(se, PrevTransform{st});
                Renderable r;
                r.mesh = assets.acquireMesh(seat, "playground:swing_seat:" + std::to_string(sw.length));
                r.material.albedo = Vec3(1, 1, 1);
                r.material.roughness = 0.6f;
                world.add<Renderable>(se, r);
                sw.seat = se;
                world.add<PlaySwing>(world.create(), sw);
            } else if (kind == "bars") {
                MonkeyBars mb;
                mb.a = v3(pj.value("a", json()), Vec3(0, 2.2, 0));
                mb.b = v3(pj.value("b", json()), Vec3(4, 2.2, 0));
                world.add<MonkeyBars>(world.create(), mb);
            }
        }
    }
    // PARTICLE EMITTERS placed in the level (engine/particles.h): a steam vent, a chimney, a waterfall's spray.
    //   {"effect": "steam", "at": [x, y, z], "rate": 6, "box": [hx, hy, hz], "velocity": [x, y, z]}
    if (root.contains("emitters") && root["emitters"].is_array()) {
        auto v3 = [](const json& a, Vec3 d) {
            return a.is_array() && a.size() == 3 ? Vec3(a[0].get<double>(), a[1].get<double>(), a[2].get<double>()) : d;
        };
        for (const json& ej : root["emitters"]) {
            if (!ej.contains("effect") || !ej.contains("at")) continue;
            const Entity ee = world.create();
            Transform et;
            et.position = v3(ej["at"], Vec3());
            world.add<Transform>(ee, et);
            ParticleEmitter pe;
            pe.effect = ej["effect"].get<std::string>();
            pe.rate = ej.value("rate", 4.0);
            pe.halfExtent = v3(ej.value("box", json()), Vec3());
            pe.velocity = v3(ej.value("velocity", json()), Vec3());
            world.add<ParticleEmitter>(ee, pe);
        }
    }
    if (root.contains("pools") && root["pools"].is_array()) {
        for (const json& pj : root["pools"]) {
            if (!pj.contains("min") || !pj.contains("max")) continue;
            const double x0 = pj["min"][0], z0 = pj["min"][1], x1 = pj["max"][0], z1 = pj["max"][1];
            const double level = pj.value("level", 0.0), depth = pj.value("depth", 2.0);
            engine::WaterMeshParams wp;
            wp.seaLevel = level;
            wp.lo = Vec2(x0, z0);
            wp.hi = Vec2(x1, z1);
            wp.cell = 0.5;
            wp.foamBand = 0.6;
            wp.surfBand = 0.0;   // (a pool has no surf)
            const HeightField floorAt = [=](double x, double z) {
                return x >= x0 - 1e-6 && x <= x1 + 1e-6 && z >= z0 - 1e-6 && z <= z1 + 1e-6 ? level - depth
                                                                                             : level + 1.0;
            };
            const RenderMesh m = engine::buildWaterMesh(floorAt, wp);
            if (!m.vertices.empty()) {
                const Entity we = world.create();
                world.add<Transform>(we, Transform{});
                world.add<PrevTransform>(we, PrevTransform{Transform{}});
                Renderable wr;
                wr.material.albedo = Vec3(0.05, 0.3, 0.38);   // a tiled pool's blue
                wr.material.roughness = 0.04f;
                wr.material.opacity = 0.6f;
                wr.material.setSurface(RenderMaterial::Surface::Water);
                wr.mesh = assets.acquireMesh(m, "pool:" + std::to_string(x0) + "," + std::to_string(z0));
                world.add<Renderable>(we, wr);
            }
            world.add<WaterPool>(world.create(), WaterPool{x0, z0, x1, z1, level});
        }
    }

    // Drivable vehicles (ADR-0059) — play mode only (runtime actors, like the
    // player; not editor document entities).
#ifdef RT_ENABLE_SCRIPTING
    if (!editorMode && root.contains("vehicles"))
        loadVehicles(root["vehicles"], world, assets, levelDir);
#endif

    // Level-authored city-sim settings (ADR-0063): the top-level "citysim" block
    // becomes one CitySimConfig entity the citysim render bridge reads at build —
    // so a level can choose its own population, seed, clock rate, and whether the
    // agent-state debug HUD starts on (the agent lab: 1 car, 1 walker, HUD on).
    if (root.contains("citysim") && root["citysim"].is_object()) {
        const auto& cs = root["citysim"];
        CitySimConfig cfg;
        cfg.cars = cs.value("cars", cfg.cars);
        cfg.pedestrians = cs.value("pedestrians", cfg.pedestrians);
        // How far parked scenery cars still draw (0 = never cull).
        cfg.sceneryRadius = cs.value("sceneryRadius", cfg.sceneryRadius);
        cfg.maxWalkerBodies = cs.value("maxWalkerBodies", cfg.maxWalkerBodies);
        cfg.pedPromoteRadius = cs.value("pedPromoteRadius", cfg.pedPromoteRadius);
        cfg.drivingRules = cs.value("drivingRules", cfg.drivingRules);
        cfg.levelPath = g_levelPath;
        // (The old buses' and cabs' keys -- busRoutes, busStops, buses, busMaxWalk, busService, busCommuteShare,
        // taxiFraction, hailChance, hailMinMetres -- are no longer read: ADR-0460; nor the old driving's -- driving,
        // driverRole, driverRoleShare, realLanes, physicalCars: ADR-0461. A level that still sets them loads as before;
        // nothing reads them.)
        cfg.pedDemoteRadius = cs.value("pedDemoteRadius", cfg.pedDemoteRadius);
        cfg.localHz = cs.value("localHz", cfg.localHz);
        cfg.adaptiveRate = cs.value("adaptiveRate", cfg.adaptiveRate);
        // (carsPerLaneKm: ADR-0730, the density of cars with nobody in them, is gone; a level that still sets it loads as
        //  before and nothing reads it)
        cfg.pedsPerKm = cs.value("pedsPerKm", cfg.pedsPerKm);
        cfg.maxAmbient = cs.value("maxAmbient", cfg.maxAmbient);
        cfg.nearTarget = cs.value("nearTarget", cfg.nearTarget);
        cfg.farTarget = cs.value("farTarget", cfg.farTarget);
        cfg.seed = cs.value("seed", cfg.seed);
        cfg.hoursPerSecond = cs.value("hoursPerSecond", cfg.hoursPerSecond);
        // ONE CLOCK, ONE AUTHOR (Glenn, 2026-09-16: "use the same tick for
        // day/night and city simulation so it all syncs up"). At RUNTIME they
        // already share the sky's tick: DayNightSystem stages the hour and the
        // rate, and CityRenderSystem::setWorldClock pushes both into the sim.
        // But the LEVEL could author the rate twice -- "dayMinutes" for the sky
        // and "hoursPerSecond" for the city -- and only the sky's was honoured.
        // Worse, a headless context that runs no DayNightSystem (level_tests,
        // the commute census) fell back to the citysim default and reported a
        // day length the game never runs.
        //
        // So the authored day is now the ONE number: derive the sim's rate from
        // it, and say so when a level still carries the old knob.
        {
            const bool cycleRuns = !root.contains("dayNight") ||
                                   !root["dayNight"].is_object() ||
                                   root["dayNight"].value("enabled", true);
            double dayMinutes = -1.0;
            if (root.contains("dayNight") && root["dayNight"].is_object())
                dayMinutes = root["dayNight"].value("dayMinutes", -1.0);
            if (cycleRuns && dayMinutes > 0.0) {
                const float derived = static_cast<float>(24.0 / (dayMinutes * 60.0));
                if (cs.contains("hoursPerSecond") &&
                    std::fabs(derived - cfg.hoursPerSecond) > 1e-6f)
                    LOG_WARN << "[citysim] \"hoursPerSecond\" " << cfg.hoursPerSecond
                             << " is OVERRIDDEN by the authored day: dayMinutes "
                             << dayMinutes << " -> " << derived
                             << " h/s. One clock, one author -- drop the citysim key.";
                cfg.hoursPerSecond = derived;
            } else if (cycleRuns && cs.contains("hoursPerSecond")) {
                LOG_WARN << "[citysim] \"hoursPerSecond\" " << cfg.hoursPerSecond
                         << " (a " << (cfg.hoursPerSecond > 0 ? 24.0 / (cfg.hoursPerSecond * 60.0) : 0.0)
                         << " minute day) is IGNORED while a day/night cycle runs: the sky's "
                            "clock drives the city's schedules. Author \"dayNight\": "
                            "{\"dayMinutes\": N} instead.";
            }
        }
        cfg.lightSpriteIn = cs.value("lightSpriteIn", cfg.lightSpriteIn);
        cfg.lightSphereOut = cs.value("lightSphereOut", cfg.lightSphereOut);
        cfg.lightRadius = cs.value("lightRadius", cfg.lightRadius);
        cfg.lightRange = cs.value("lightRange", cfg.lightRange);
        cfg.lightCount = cs.value("lightCount", cfg.lightCount);
        cfg.lampLightRadius = cs.value("lampLightRadius", cfg.lampLightRadius);
        cfg.lampLightCount = cs.value("lampLightCount", cfg.lampLightCount);
        cfg.lampLightRange = cs.value("lampLightRange", cfg.lampLightRange);
        cfg.lampGlowDistance = cs.value("lampGlowDistance", cfg.lampGlowDistance);
        cfg.startHour = cs.value("startHour", cfg.startHour);
        // (`longCommuteShare` and `perceptionReliability`, the old driving's drivers' cross-town jobs and the cars'
        // perception misses, went with ADR-0463; ignored if a level still sets them)
        cfg.debugWidgets = cs.value("debugWidgets", cfg.debugWidgets);
        cfg.tieredAgents = cs.value("tiered", cfg.tieredAgents);
        cfg.dormantAgents = cs.value("dormancy", cfg.dormantAgents);
        cfg.showPlan = cs.value("showPlan", false);
        cfg.schedule = cs.value("schedule", cfg.schedule);
        // (`homeNear`, the lab person's home, went with the old driving: it moved the first resident with an old car,
        // ADR-0462; ignored if a level still sets it)
        readCityMarkers(cs, g_levelPath, cfg);
        cfg.ambientBus = cs.value("ambientBus", cfg.ambientBus);
        // Scripted goal tables (ADR-0064): `"agents": "agents.lua"` names a
        // goal-table script; its TEXT rides the config so the citysim bridge
        // (scripting builds only) can install the tables at build. Missing
        // file -> warn and fall back to the built-in tables.
        std::string agentsFile = cs.value("agents", std::string());
        if (!agentsFile.empty()) {
            cfg.agentScript = loadScriptCode(agentsFile, levelDir);
            if (cfg.agentScript.empty())
                LOG_WARN << "citysim: agents script '" << agentsFile
                         << "' not found — using built-in goal tables";
        }
        // Data-driven fleet bodies (ADR-0065): `"vehicles": "vehicles.lua"`
        // names a car-body script; its TEXT rides the config so the citysim
        // bridge (scripting builds only) builds the instanced fleet meshes from
        // its `vehicle.fleet` recipes. Missing file -> warn and fall back to the
        // built-in C++ fleet meshes. Opt-in per level, exactly like `agents`.
        std::string vehiclesFile = cs.value("vehicles", std::string());
        if (!vehiclesFile.empty()) {
            cfg.vehicleScript = loadScriptCode(vehiclesFile, levelDir);
            if (cfg.vehicleScript.empty())
                LOG_WARN << "citysim: vehicles script '" << vehiclesFile
                         << "' not found — using built-in fleet meshes";
            // `"fleet": "fleet_mixed"` picks one of the script's named fleets (vehicles.lua: fleet_kit, classic,
            // fleet_mixed). The citysim bridge points vehicle.fleet at it after running the script
            // (selectFleet); appending that line to the script text broke it -- vehicles.lua ends in `return`.
            cfg.fleet = cs.value("fleet", std::string());
        }
        // Authored places (ADR-0066): a `"places"` array of labelled destinations
        // the citysim bridge snaps onto the sidewalk network and turns into a
        // PlaceMap. Each: {type, position:[x,y,z] (y ignored), name?, open?, close?}.
        if (cs.contains("places") && cs["places"].is_array()) {
            for (const auto& pj : cs["places"]) {
                engine::AuthoredPlace p;
                p.type = pj.value("type", std::string());
                Vec3 pos = parseVec3(pj.value("position", json()));
                p.x = static_cast<float>(pos.x);
                p.z = static_cast<float>(pos.z);
                p.name = pj.value("name", std::string());
                p.openHour = pj.value("open", 0.0f);
                p.closeHour = pj.value("close", 24.0f);
                // Optional building footprint [w, h, d] + colour: a place that
                // names a `"building"` size becomes a real solid structure.
                Vec3 bs = parseVec3(pj.value("building", json()), Vec3(0, 0, 0));
                p.buildingW = static_cast<float>(bs.x);
                p.buildingH = static_cast<float>(bs.y);
                p.buildingD = static_cast<float>(bs.z);
                p.buildingColor = parseVec3(pj.value("color", json()),
                                            Vec3(0.72, 0.70, 0.64));
                cfg.places.push_back(p);

                // Spawn the building STRUCTURE (Living City Phase 4): a static box
                // resting on the ground at the site, so the labelled place is an
                // actual structure the player and agents collide with. Regenerated
                // from the recipe each load (no SourceSpec), like the road meshes.
                if (bs.x > 0 && bs.y > 0 && bs.z > 0) {
                    Entity b = world.create();
                    Transform t;
                    t.position = Vec3(pos.x, pos.y + bs.y * 0.5, pos.z);
                    world.add<Transform>(b, t);
                    world.add<PrevTransform>(b, PrevTransform{t});
                    Renderable r;
                    r.mesh = assets.acquirePrimitive("box", bs);
                    r.drawClass = engine::DrawClass::Structure;   // (a building: in the draw index's cells, ADR-0626)
                    r.material.albedo = p.buildingColor;
                    r.material.metallic = 0.0f;
                    r.material.roughness = 0.9f;
                    r.renderLayer = engine::LayerBuildings;   // debug layer toggle
                    world.add<Renderable>(b, r);
                    Collider c;
                    c.shape = ColliderShape::Box;
                    c.halfExtent = bs * 0.5;
                    c.friction = 0.9;
                    world.add<Collider>(b, c);
                    RigidBody rb;
                    rb.motion = BodyMotion::Static;
                    world.add<RigidBody>(b, rb);
                }
            }
        }
        // Grow buildings on the ROAD NETWORK's blocks (ADR-0066): the Living City
        // path — real roads (a shape:"road" `generate` recipe, the tech grown.json
        // uses) whose enclosed blocks become lots and REAL shape-grammar buildings
        // (floors/windows/roof, fitting the lot), each tagged as a place agents
        // start/end their schedules at. Runs on the RoadEntity(s) already in the world.
        if (!cs.value("buildLots", false) && cs.value("planOnly", false)) {
            // PLAN-ONLY (device: "show me the city blocks and then the
            // individual lots — no buildings, just the demarcation lines"):
            // grow the full block/lot plan and publish ONLY the outlines.
            GrownLots grown = std::move(preLots);
            if (!grown.grown) {
                std::vector<engine::RoadEntity> nets;
                world.each<engine::RoadEntity>(
                    [&](Entity, engine::RoadEntity& net) { nets.push_back(net); });
                engine::Vec2 spawnXZ2;
                const bool haveSpawn2 = authoredSpawnXZ(root, spawnXZ2);
                engine::bundle::LevelInputs lotInputs2;
                lotInputs2.levelPath = path; lotInputs2.level = root; lotInputs2.levelDir = levelDir;
                grown = growCityLots(lotInputs2, nets, cs, levelDir, entityGround,
                                     nullptr,
                                     lotMeshCell,
                                     haveSpawn2 ? &spawnXZ2 : nullptr);
            }
            if (!grown.plan.blocks.empty() || !grown.plan.lots.empty()) {
                engine::CityPlanDebug dbg;
                dbg.blocks = std::move(grown.plan.blocks);
                dbg.lots = std::move(grown.plan.lots);
                world.add<engine::CityPlanDebug>(world.create(), std::move(dbg));
                LOG_INFO << "[plan-only] " << dbg.blocks.size() << " blocks, "
                         << dbg.lots.size() << " lots (outlines only)";
            }
        }
        if (cs.value("buildLots", false)) {
            // The lots: grown by the terrain pre-pass (city-on-terrain — their
            // graded pads are already baked into the ground), or grown here for
            // a flat city. Same helper, same deterministic result.
            GrownLots grown = std::move(preLots);
            if (!grown.grown) {
                std::vector<engine::RoadEntity> nets;
                world.each<engine::RoadEntity>(
                    [&](Entity, engine::RoadEntity& net) { nets.push_back(net); });
                engine::Vec2 spawnXZ2;
                const bool haveSpawn2 = authoredSpawnXZ(root, spawnXZ2);
                engine::bundle::LevelInputs lotInputs2;
                lotInputs2.levelPath = path; lotInputs2.level = root; lotInputs2.levelDir = levelDir;
                grown = growCityLots(lotInputs2, nets, cs, levelDir, entityGround,
                                     nullptr,
                                     lotMeshCell,
                                     haveSpawn2 ? &spawnXZ2 : nullptr);
            }
            // Stage timings for the tail after the grow (what a bundle does not yet cover), one log line.
            const auto tLots0 = std::chrono::steady_clock::now(); auto tLotsPrev = tLots0; std::string lotStages;
            auto lotStage = [&](const char* name) {
                const auto now = std::chrono::steady_clock::now(); char buf[64];
                std::snprintf(buf, sizeof buf, "%s%s %.2f s", lotStages.empty() ? "" : ", ", name, std::chrono::duration<double>(now - tLotsPrev).count());
                lotStages += buf; tLotsPrev = now;
            };
            // RT_LOT_PLAN_SVG=<path>: the parceller's plan as a plain SVG (block
            // interiors, every lot, every built plan) for levels without a city
            // map — the lanelab lab levels — so "why is this block empty" is a
            // picture, not a log line.
            if (const char* planSvg = std::getenv("RT_LOT_PLAN_SVG")) {
                double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
                auto grow = [&](const engine::Poly2& poly) { for (const engine::Vec2& q : poly) { x0 = std::min(x0, q.x); y0 = std::min(y0, q.y); x1 = std::max(x1, q.x); y1 = std::max(y1, q.y); } };
                for (const auto& b : grown.plan.blocks) grow(b);
                for (const auto& l : grown.plan.lots) grow(l);
                if (x1 > x0 && y1 > y0) {
                    std::ofstream f(planSvg);
                    f << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='" << x0 - 20 << " " << y0 - 20 << " " << (x1 - x0) + 40 << " " << (y1 - y0) + 40 << "'>\n";
                    f << "<rect x='" << x0 - 20 << "' y='" << y0 - 20 << "' width='" << (x1 - x0) + 40 << "' height='" << (y1 - y0) + 40 << "' fill='#eef0e6'/>\n";
                    auto poly = [&](const engine::Poly2& pl, const char* fill, const char* stroke, double w) {
                        f << "<polygon fill='" << fill << "' stroke='" << stroke << "' stroke-width='" << w << "' points='";
                        for (const engine::Vec2& q : pl) f << q.x << "," << q.y << " ";
                        f << "'/>\n";
                    };
                    for (const auto& b : grown.plan.blocks) poly(b, "#cfd8c0", "#44557a", 0.8);
                    for (const auto& l : grown.plan.lots) poly(l, "none", "#c0392b", 0.4);
                    for (const auto& lb : grown.lots) poly(lb.plan, lb.type == "park" ? "#7fb069" : "#333333", "none", 0);
                    f << "</svg>\n";
                    LOG_INFO << "[citylots] plan svg -> " << planSvg << " (" << grown.plan.blocks.size() << " blocks, " << grown.plan.lots.size() << " lots)";
                }
            }
            engine::LotPlanDebug& plan = grown.plan;   // debug overlay (below)
            // The buildings' geometry, merged by shape-grammar PartId across the
            // whole district — the SAME structure as CityModel::parts, so the same
            // PBR recipes bind below.
            std::vector<RenderMesh>& lotParts = grown.parts;
            // THE DRAWN GROUND the lot pass's ground-relative dressing lands on
            // (city_lots.h, kDrapedPartBase: yards, door walks, parks, alleys): the
            // CDLOD leaf mesh's surface when the level has one — what the renderer
            // draws and the leaf collider is built from — else the carved field the
            // entities drape on. The terrain is final by now; the lot pass ran before
            // its pads and grades were stamped in, which is why it cannot drape itself.
            // With the leaf grid known, the drape also CUTS each piece along the mesh's cell
            // lines and diagonals first, so a walk follows the triangles exactly instead of
            // chording between its joints (drapeOnGround).
            std::function<Real(Real, Real)> dressingGround;
            Real dressingStep = 0;
            engine::Vec2 dressingOrigin(0, 0);
            dressingGround = cdlodDrawnGround(world);
            world.each<TerrainLodConfig>([&](Entity, TerrainLodConfig& c) {
                const TerrainLodConfig& cfg = c;
                const int res = std::max(2, cfg.gridRes + (cfg.gridRes % 2));
                const float leaf = (2.0f * cfg.worldHalf) / static_cast<float>(1 << std::max(0, cfg.numLods - 1));
                dressingStep = static_cast<Real>(leaf / static_cast<float>(res));   // the mesher's float step
                dressingOrigin = engine::Vec2(-cfg.worldHalf, -cfg.worldHalf);
            });
            if (!dressingGround && entityGround)
                dressingGround = [g = entityGround](Real x, Real z) { return g(x, z); };
            // THE BEACH (~/.claude/plans/beach-town.md; Glenn: "people actually hanging out on the beach lounging and
            // sunbathing"): along every LINE hub (a beach town's seafront), the sand between its beachfront row and the
            // water, cut into "beach" activity areas every 60 m -- where the sunbathers, the picnics and the games go
            std::vector<engine::OutdoorPiece> beachFurniture;   // (laid with the lots' furniture below)
            if (dressingGround && cs.contains("districts") && cs["districts"].contains("hubs")) {
                int beachAreas = 0;
                for (const auto& hj : cs["districts"]["hubs"]) {
                    if (!hj.contains("line") || !hj["line"].is_array() || hj["line"].size() < 2) continue;
                    std::vector<engine::Vec2> L;
                    for (const auto& q : hj["line"]) L.push_back(engine::Vec2(q[0].get<double>(), q[1].get<double>()));
                    const double from = hj.value("beachFrom", 90.0);   // the beachfront row and its promenade, first
                    double run = 0.0, next = 30.0;
                    for (std::size_t i = 0; i + 1 < L.size(); ++i) {
                        const engine::Vec2 d = L[i + 1] - L[i];
                        const double len = d.length();
                        if (len < 1e-6) continue;
                        const engine::Vec2 t = d * (1.0 / len);
                        for (; next <= run + len; next += 60.0) {
                            const engine::Vec2 at = L[i] + t * (next - run);
                            // the sea side: where the ground falls
                            engine::Vec2 n(-t.y, t.x);
                            if (dressingGround(at.x + n.x * 150.0, at.y + n.y * 150.0) > dressingGround(at.x - n.x * 150.0, at.y - n.y * 150.0)) n = n * -1.0;
                            double water = -1.0;
                            for (double o = from; o <= 600.0; o += 5.0)
                                if (dressingGround(at.x + n.x * o, at.y + n.y * o) < 0.25) { water = o; break; }
                            if (water < 0 || water - 12.0 - from < 18.0) continue;   // no sand to lie on
                            // THE LOUNGERS (Glenn, 2026-11-02: "lounge chairs -- a new type of chair that the agents
                            // and player can use"): two stretches in three, where the sand is deep enough, get a row
                            // for hire at the back -- an umbrella every 4.5 m with a lounger each side, feet to the
                            // sea, all in the stretch's colour; the groups' sand starts in front of it
                            double back = from;
                            const uint32_t h = engine::posHash(at);
                            if (h % 3u != 0 && water - 12.0 - from >= 34.0) {
                                const engine::Vec2 heads = at + n * (from + 3.0);
                                auto lay = [&](engine::Piece pc, const engine::Vec2& p) {
                                    engine::OutdoorPiece op = engine::outdoorPiece(pc, h, p, n, 0.0, true);
                                    op.variant |= (h >> 4) % 8u;   // (the beach's colours: the low bits)
                                    beachFurniture.push_back(op);
                                };
                                for (double u = -22.0; u <= 22.01; u += 4.5) {
                                    const engine::Vec2 p = heads + t * u;
                                    lay(engine::Piece::BeachUmbrella, p - n * 0.2);   // (its pole 1.1 m in: 0.9 m down the loungers)
                                    lay(engine::Piece::SunLounger, p - t * 0.62);
                                    lay(engine::Piece::SunLounger, p + t * 0.62);
                                }
                                back = from + 7.0;
                            }
                            // the sand, its long axis out to the sea (Glenn, 2026-11-02: "orient them ... so they have
                            // their feet to the ocean"): a group lying side by side lies along the shore, feet seaward
                            const double mid = 0.5 * (back + water - 12.0);
                            const engine::Vec2 c = at + n * mid;
                            cfg.activityAreas.push_back({"beach", c.x, c.y, n.x, n.y, 0.5 * (water - 12.0 - back) - 2.0, 26.0});
                            // ...and THE SHORE, the wet sand along the water's edge (Glenn: "people walking around the
                            // beach too -- on the sand"): where the strollers go, clear of the groups lying out
                            const engine::Vec2 w = at + n * (water - 6.0);
                            cfg.activityAreas.push_back({"shore", w.x, w.y, t.x, t.y, 29.0, 3.5});
                            ++beachAreas;
                        }
                        run += len;
                    }
                }
                if (beachAreas)
                    LOG_INFO << "[citysim] the beach: " << beachAreas << " areas on the sand, " << beachFurniture.size()
                             << " loungers and umbrellas";
            }
            // The road as drawn, for the lot trees below (drawn_road.h).
            const engine::DrawnRoad lotRoad = engine::gatherDrawnRoad(world, /*withHeights=*/true);
            int lotTreesOnRoad = 0, treesThinned = 0;
            engine::StreetPropsSpec lotTreeRules;   // how many trees the gardens have, and how big (street_props.lua `street_trees`)
#ifdef RT_ENABLE_SCRIPTING
            engine::loadStreetProps(levelDir, lotTreeRules);   // (what is wrong with it is said where the kerbs are planned)
#endif
            std::map<std::string, int> tradePlaces;   // the shop units that became places, by trade
            std::vector<engine::ShopSign> shopSigns;   // ...and the boards that name them
            int depotYards = 0, depotBays = 0;          // the bus depots' yards (built and drawn; no bus parks there)
            int fuelStops = 0;                            // the gas stations' pump sides (ADR-0357)
            struct OpenSpot { Vec3 at; Vec2 n; int place; };
            std::vector<OpenSpot> openSpots;            // ...and the OPEN signs in their windows
            MeshHandle pad = assets.acquirePrimitive("box", Vec3(1, 1, 1));   // park pads
            // THE GARDENS' AND PARKS' TREES (cityRecipeKits; which, and how old: street_props.lua `street_trees.yard` and
            // `.park`, ADR-0780), instanced by 280 m cell, each level a group, as the street trees are. The yards' kits come
            // first, the parks' after them.
            std::vector<CityRecipeKit> lotRecipeKits;
            std::size_t yardKits = 0;
            std::map<std::pair<int, int>, std::map<std::size_t, std::vector<Mat4>>> lotRecipeCells;
#ifdef RT_ENABLE_SCRIPTING
            for (const std::vector<engine::CityTreeModel>* trees : {&lotTreeRules.yardTrees, &lotTreeRules.parkTrees}) {
                for (std::size_t m = 0; m < trees->size(); ++m) {
                    const engine::CityTreeModel& tree = (*trees)[m];
                    std::vector<CityRecipeKit> k = cityRecipeKits(tree.recipe, tree.age, {0xF00Du + static_cast<uint32_t>(m) * 977u},
                                                                  "lotTree:recipe:" + tree.recipe + ":" + tree.age, 600.0,
                                                                  renderer, assets, nullptr, /*impostors=*/true);
                    if (!k.empty()) lotRecipeKits.push_back(std::move(k.front()));
                    else LOG_WARN << "[citylots] no tree recipe '" << tree.recipe << "' (street_props.lua)";
                }
                if (trees == &lotTreeRules.yardTrees) yardKits = lotRecipeKits.size();
            }
#endif
            // Building PHYSICS (device: "I can shoot through them"): one
            // static mesh collider of PLAN PRISMS — each building's grown
            // plan polygon extruded to its height. The prism follows the
            // massing exactly, so L / courtyard / prow buildings collide
            // where their walls are, with nothing spilling onto the sidewalk
            // (the failure that got box colliders removed).
            engine::MeshCollider buildingsMc;
            engine::CityBuildings cityB;
            std::size_t blockedDoors = 0;
            std::vector<engine::CityPlanDebug::Prism> colliderPrisms;
            // TREES IN THE ROAD (Glenn: "one lot being built in the middle of a
            // street which is placing trees in the road"). Counted, not assumed.
            int treesOnPad = 0, treesOffPad = 0, treesNoPad = 0;
            // OUTDOOR FURNITURE (the furniture library, M2; Glenn, 2026-10-01: benches you can sit or lie on): every
            // lot's placed library pieces, their floors resolved (a park's on the finished ground), drawn instanced in
            // 160 m cells -- one InstanceGroup per piece and finish a cell -- and each cell ONE Interactables set the
            // interaction system offers from.
            {
#ifdef RT_ENABLE_SCRIPTING
                engine::ensureFurnitureLibraryLoaded();
#endif
                const engine::FurnitureLibrary& flib = engine::FurnitureLibrary::global();
                std::map<std::string, int> unnamed;
                // THE PREFABS a lot places (OutdoorPiece::prefab; #315, ADR-0524): each a copy in the batches of the
                // 256 m ground tile it stands on (prefab_batch.h). A tile's copies are solid only while the player is
                // near it (PrefabBatches::bodiesWithin), so a city's thousands cost no bodies far away.
                // (RT_PREFAB_TILE=<metres>: the A/B for the tile's size. Smaller tiles are more draw groups, which the
                // renderer walks every pass; larger ones are bigger bodies near the player.)
                const double prefabTile = std::getenv("RT_PREFAB_TILE") ? std::max(64.0, std::atof(std::getenv("RT_PREFAB_TILE"))) : 256.0;
                std::map<std::pair<long, long>, Entity> prefabTiles;
                std::map<std::string, std::pair<bool, engine::Prefab>> prefabLines;
                const std::shared_ptr<ModelDresser> outdoorDresser = std::make_shared<ModelDresser>(renderer, assets);
                std::size_t prefabsStood = 0;
                auto place = [&](const engine::OutdoorPiece& op) {
                    const Real fy = op.draped ? (dressingGround ? dressingGround(op.at.x, op.at.y) : Real(0)) + op.y : op.y;
                    if (!op.prefab.empty()) {
#ifdef RT_ENABLE_SCRIPTING
                        std::map<std::string, std::pair<bool, engine::Prefab>>::iterator line = prefabLines.find(op.prefab);
                        if (line == prefabLines.end()) {
                            std::pair<bool, engine::Prefab> found;
                            std::string why;
                            found.first = engine::findPrefab(op.prefab, found.second, levelDir, &why);
                            if (!found.first) LOG_WARN << "[furniture] a lot's prefab '" << op.prefab << "': " << why << " (none are stood)";
                            // drawn as far as the kit's outdoor furniture was (150 m), or twice that for a structure
                            // (a stand of bleachers): without this a bench's far shape is drawn at any distance, and
                            // the island has thirteen thousand
                            const Real reach = found.second.drawClass == "structure" ? Real(300) : Real(150);
                            found.second.drawDistance = found.second.drawDistance > 0 ? std::min(found.second.drawDistance, reach) : reach;
                            line = prefabLines.emplace(op.prefab, std::move(found)).first;
                        }
                        if (!line->second.first) return;
                        const std::pair<long, long> tile{static_cast<long>(std::floor(op.at.x / prefabTile)), static_cast<long>(std::floor(op.at.y / prefabTile))};
                        std::map<std::pair<long, long>, Entity>::iterator holder = prefabTiles.find(tile);
                        if (holder == prefabTiles.end()) {
                            const Entity e = world.create();
                            engine::PrefabBatches held;
                            held.dresser = outdoorDresser;
                            held.bodiesWithin = 60;
                            world.add<engine::PrefabBatches>(e, std::move(held));
                            holder = prefabTiles.emplace(tile, e).first;
                        }
                        Transform at;
                        at.position = Vec3(op.at.x, fy, op.at.y);
                        at.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), op.yaw);
                        std::string why;
                        if (engine::batchPrefab(world, holder->second, outdoorDresser.get(), line->second.second, at, levelDir, &why) != engine::kNoBatchCopy) ++prefabsStood;
                        else LOG_WARN << "[furniture] a lot's prefab '" << op.prefab << "': " << why;
#endif
                        return;
                    }
                    // (a kit piece open_lots.lua names no prefab for: nothing stands there)
                    ++unnamed[engine::furniturePieceName(static_cast<engine::Piece>(op.piece))];
                };
                for (const engine::LotBuilding& lb : grown.lots)
                    for (const engine::OutdoorPiece& op : lb.furniture) place(op);
                for (const engine::OutdoorPiece& op : beachFurniture) place(op);   // (the beach's loungers)
                for (const std::pair<const std::string, int>& u : unnamed)
                    LOG_WARN << "[furniture] " << u.second << " '" << u.first << "' a lot placed outdoors have no prefab in open_lots.lua `furniture`: not stood";
                if (prefabsStood > 0) {
                    Vec3 first;
                    if (const engine::PrefabBatches* b = world.get<engine::PrefabBatches>(prefabTiles.begin()->second))
                        if (!b->copies.empty()) first = b->copies.front().at.position;
                    engine::BatchCount all;
                    for (const std::pair<const std::pair<long, long>, Entity>& t : prefabTiles) {
                        const engine::BatchCount one = engine::countBatches(world, t.second);
                        all.groups += one.groups; all.transforms += one.transforms;
                    }
                    LOG_INFO << "[furniture] outdoor prefabs: " << prefabsStood << " copies in " << prefabTiles.size()
                             << " ground tiles (" << all.groups << " groups, " << all.transforms << " transforms); one at " << first.x << " " << first.y << " " << first.z;
                }
            }
            {   // THE LOTS' DRIVEWAYS (ADR-0731), stated to the level's built road model: each finds its street there, and
                // no kerb space is left across its entrance. Added to any a city loaded before this one stated.
                std::shared_ptr<engine::RoadModel> model;
                world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) { if (!model) model = m.builtCity(); });
                std::size_t mine = 0;
                if (model) {
                    std::vector<engine::ModelDriveway> all = model->driveways;
                    for (const engine::LotBuilding& lb : grown.lots)
                        for (const engine::LotBuilding::Driveway& dw : lb.driveways) {
                            engine::ModelDriveway d;
                            d.stall = dw.stall;
                            d.inward = dw.inward;
                            d.mouth = dw.mouth;
                            d.width = dw.width;
                            d.site = lb.site;
                            d.garage = dw.garage;
                            all.push_back(d);
                            ++mine;
                        }
                    // A CAR PARK'S STALLS (sculptCarPark's areas: each "car_bay", nose in along its axis, and the
                    // "car_gate" where its drive meets the street edge, axis out): each stall a shared driveway reached
                    // through the gate, along the cross aisle behind the street edge, and up its own aisle.
                    // where a person getting out beside a stall joins the walks: the nearest of its lot's own paths to the
                    // aisle beside it, within an aisle's width (none: joined by position)
                    auto lotPathNear = [](const engine::LotBuilding& lb, Vec2 at) {
                        engine::StatedFrontage f;
                        Real best = engine::kCarParkAisle;
                        for (const engine::ModelWalkway& w : lb.walkways) {
                            if (w.id.empty() || w.line.size() < 2) continue;
                            const engine::PolylineNearest near = engine::nearestOnPolyline(at, w.line);
                            if (!(near.dist < best)) continue;
                            best = near.dist;
                            Real along = 0;
                            for (std::size_t s = 0; s < near.seg; ++s) along += (w.line[s + 1] - w.line[s]).length();
                            along += (w.line[near.seg + 1] - w.line[near.seg]).length() * near.t;
                            f = engine::StatedFrontage();
                            f.walkway = w.id;
                            f.along = along;
                        }
                        return f;
                    };
                    std::size_t carParks = 0, parkStalls = 0;
                    constexpr Real kToSidewalk = 1.3;   // (the gate's middle is the lot's edge: the mouth the sidewalk's)
                    for (const engine::LotBuilding& lb : grown.lots) {
                        const engine::LotBuilding::Area* gate = nullptr;
                        for (const engine::LotBuilding::Area& a : lb.areas)
                            if (a.kind == "car_gate") gate = &a;
                        if (!gate || gate->axis.length() < 1e-6) continue;
                        const Vec2 out = normalize(gate->axis), in = Vec2() - out, across(-in.y, in.x);
                        // the cross aisle's middle: half an aisle short of the nearest stall row's front
                        Real feeder = 1e30;
                        for (const engine::LotBuilding::Area& a : lb.areas)
                            if (a.kind == "car_bay") feeder = std::min(feeder, dot(a.center - gate->center, in) - a.halfW - engine::kCarParkAisle * 0.5);
                        if (feeder > 1e29) continue;
                        feeder = std::max(feeder, Real(1.5));
                        const Vec2 inGate = gate->center + in * feeder;
                        ++carParks;
                        for (const engine::LotBuilding::Area& a : lb.areas) {
                            if (a.kind != "car_bay" || a.axis.length() < 1e-6) continue;
                            const Vec2 nose = normalize(a.axis);
                            const Vec2 aisle = a.center - nose * (a.halfL + engine::kCarParkAisle * 0.5);   // where its car turns in off the aisle
                            engine::ModelDriveway d;
                            d.stall = a.center;
                            d.inward = nose;
                            d.mouth = gate->center + out * kToSidewalk;
                            d.width = 6.0;   // (two ways through the gate)
                            d.site = lb.site;
                            d.shared = true;
                            d.via = {gate->center, inGate, inGate + across * dot(aisle - inGate, across), aisle};
                            // on foot: the nearest of the lot's own paths to the aisle beside the stall (its aisle path)
                            d.walkAt = lotPathNear(lb, aisle);
                            all.push_back(d);
                            ++mine;
                            ++parkStalls;
                        }
                    }
                    if (carParks > 0) LOG_INFO << "[roads] car parks: " << carParks << " with " << parkStalls << " stalls, shared";
                    // A PARKING GARAGE'S STALLS (ADR-0736): every stall on every deck a shared driveway, its way in from
                    // the portal up the ramps (garageWaysOf: the layout its decks are drawn and collide from), each point
                    // at its height; on foot, the lot's path along the ground floor's aisle beneath it
                    std::size_t garages = 0, garageStalls = 0;
                    for (const engine::LotBuilding& lb : grown.lots)
                        for (const engine::BuildingUnit& u : lb.units) {
                            if (!u.params.parkingDecks || u.plan.size() < 3) continue;
                            Vec2 portal, out;
                            std::vector<engine::GarageWay> ways;
                            if (!engine::garageWaysOf(u.plan, u.params, lb.baseY, portal, out, ways) || ways.empty()) continue;
                            ++garages;
                            for (const engine::GarageWay& gw : ways) {
                                engine::ModelDriveway d;
                                d.stall = gw.stall;
                                d.stallY = gw.y;
                                d.headroom = gw.headroom;
                                d.inward = gw.face;
                                d.mouth = portal + out * kToSidewalk;
                                d.width = 6.0;
                                d.site = lb.site;
                                d.shared = true;
                                for (const Vec3& q : gw.via) {
                                    d.via.push_back(Vec2(q.x, q.z));
                                    d.viaY.push_back(q.y);
                                }
                                d.walkAt = lotPathNear(lb, d.via.back());
                                all.push_back(d);
                                ++mine;
                                ++garageStalls;
                            }
                        }
                    if (garages > 0) LOG_INFO << "[roads] parking garages: " << garages << " with " << garageStalls << " stalls on their decks, shared";
                    const std::size_t before = model->driveways.size();
                    if (mine > 0) {
                        const std::size_t kept = model->stateDriveways(std::move(all));
                        LOG_INFO << "[roads] driveways: " << mine << " grown on this city's lots; the road model holds " << kept
                                 << " (each on a street, its entrance kept clear of kerb spaces)";
                        for (std::size_t i = 0; i < model->driveways.size() && i < 3; ++i)
                            LOG_INFO << "[roads]   driveway " << i << ": stall " << model->driveways[i].stall.x << " "
                                     << model->driveways[i].stall.y << ", mouth " << model->driveways[i].mouth.x << " "
                                     << model->driveways[i].mouth.y;
                        // THE DROPPED KERB at each entrance: a concrete ramp in the gutter from the road up to the
                        // sidewalk's top, the entrance's width, drawn and solid (a player's car rolls up it). The
                        // sidewalk slab stands kSidewalkLift over the deck (deck_mesh.h); the ramp's toe 0.7 m out.
                        constexpr Real kRampLift = 0.12, kRampReach = 0.7;
                        std::size_t ramps = 0;
                        std::set<std::pair<Real, Real>> ramped;   // (a car park's stalls share one gate: one ramp)
                        for (std::size_t i = before; i < model->driveways.size(); ++i) {
                            const engine::ModelDriveway& dw = model->driveways[i];
                            if (!ramped.insert({dw.mouth.x, dw.mouth.y}).second) continue;
                            const engine::RoadFrontage f = model->frontageOn(dw.street, dw.station, dw.dir);
                            if (!f.valid()) continue;
                            const Vec2 kerb = f.on + f.towards * f.section->carriagewayHalfWidth();
                            const Vec2 toe = kerb - f.towards * kRampReach, t(-f.towards.y, f.towards.x);
                            Real y = 0;
                            if (!model->streetHeightAt(dw.street, kerb, y)) continue;
                            const Real hw = (dw.to - dw.from) * 0.5;
                            const Vec2 c[4] = {kerb - t * hw, kerb + t * hw, toe + t * hw, toe - t * hw};
                            const Real top[4] = {y + kRampLift + 0.005, y + kRampLift + 0.005, y + 0.008, y + 0.008};
                            Vec3 foot[4], head[4];
                            for (int k = 0; k < 4; ++k) {
                                foot[k] = Vec3(c[k].x, y - 0.06, c[k].y);
                                head[k] = Vec3(c[k].x, top[k], c[k].y);
                            }
                            engine::RenderMesh ramp;
                            engine::MeshBuilder::emitBlock(ramp, foot, head, Vec3(0.66, 0.65, 0.62));
                            buildingsMc.append(ramp);
                            InstanceGroup g;
                            g.mesh = assets.acquireMesh(ramp, "roads:dropped_kerb:" + std::to_string(i));
                            g.material.albedo = Vec3(1, 1, 1);
                            g.material.roughness = 0.85f;
                            g.transforms.push_back(Mat4());
                            g.boundsCenter = Vec3(kerb.x, y, kerb.y);
                            g.boundsRadius = hw + 1.0;
                            g.drawDistance = 250.0;
                            g.drawClass = engine::DrawClass::Furniture;
                            world.add<InstanceGroup>(world.create(), g);
                            ++ramps;
                        }
                        LOG_INFO << "[roads] dropped kerbs: " << ramps << " driveway entrances";
                    }
                }
            }
            {   // THE GROWN LOTS by recipe, boxed (ADR-0359): what `frame lot` and `lots?` find
                engine::LotSites ls;
                for (const engine::LotBuilding& lb : grown.lots) {
                    const engine::Poly2& ring = lb.plan.size() >= 3 ? lb.plan : lb.pad;
                    if (ring.size() < 3) continue;
                    engine::LotSites::Site site;
                    site.recipe = lb.recipe;
                    site.type = lb.type;
                    double x0 = 1e30, z0 = 1e30, x1 = -1e30, z1 = -1e30;
                    for (const engine::Vec2& q : lb.pad.size() >= 3 ? lb.pad : ring) {
                        x0 = std::min(x0, q.x); x1 = std::max(x1, q.x);
                        z0 = std::min(z0, q.y); z1 = std::max(z1, q.y);
                    }
                    const double y0 = lb.groundY, top = lb.height > 1.0 ? lb.height : 6.0;   // (an open lot: its canopy, its lamps)
                    site.lo = Vec3(x0, y0, z0);
                    site.hi = Vec3(x1, std::max(lb.baseY, lb.groundY) + top, z1);
                    ls.sites.push_back(std::move(site));
                }
                world.add<engine::LotSites>(world.create(), std::move(ls));
            }
            for (const engine::LotBuilding& lb : grown.lots) {
                const double gy = entityGround ? entityGround(lb.site.x, lb.site.y) : 0.0;
                // Park FENCES + TREE TRUNKS are solid (drive feedback: "Parks
                // also have no collision detection") — thin walls / posts in
                // the same static collider mesh the buildings use.
                auto wall = [&](const Vec2& a2, const Vec2& b2, double h2,
                                double thick) {
                    engine::Vec2 d2 = b2 - a2;
                    const double l2 = d2.length();
                    if (l2 < 1e-3) return;
                    d2 = d2 * (1.0 / l2);
                    const engine::Vec2 n2(-d2.y, d2.x);
                    const double y0 =
                        (entityGround ? entityGround(a2.x, a2.y) : 0.0) - 0.3;
                    // a closed block from the mesh library (it was four hand-indexed sides), its triangles into
                    // the collider
                    const engine::Vec2 c2[4] = {a2 + n2 * (thick * 0.5), a2 - n2 * (thick * 0.5),
                                                b2 - n2 * (thick * 0.5), b2 + n2 * (thick * 0.5)};
                    Vec3 foot[4], head[4];
                    for (int c4 = 0; c4 < 4; ++c4) {
                        foot[c4] = Vec3(c2[c4].x, y0, c2[c4].y);
                        head[c4] = Vec3(c2[c4].x, y0 + 0.3 + h2, c2[c4].y);
                    }
                    engine::RenderMesh blockMesh;
                    engine::MeshBuilder::emitBlock(blockMesh, foot, head, Vec3(1, 1, 1));
                    buildingsMc.append(blockMesh);
                };
                for (const auto& fs : lb.fenceSegs)
                    wall(fs.first, fs.second, 0.95, 0.14);
                // a bus depot's shed, and a gas station's kiosk and pump islands (ADR-0357): their four walls
                for (const engine::LotBuilding::Area& ar : lb.areas) {
                    const double h = ar.kind == "bus_shed" ? 7.5 : ar.kind == "kiosk" ? 3.6 : ar.kind == "pump_island" ? 1.9 : 0.0;
                    if (h <= 0.0) continue;
                    const engine::Vec2 au = ar.axis, av(-ar.axis.y, ar.axis.x);
                    const engine::Vec2 q[4] = {ar.center - au * ar.halfL - av * ar.halfW, ar.center + au * ar.halfL - av * ar.halfW,
                                               ar.center + au * ar.halfL + av * ar.halfW, ar.center - au * ar.halfL + av * ar.halfW};
                    for (int k = 0; k < 4; ++k) wall(q[k], q[(k + 1) % 4], h, 0.3);
                }
                for (const Vec3& ts : lb.treeSpots) {
                    const engine::Vec2 t2(ts.x, ts.z);
                    wall(t2 + engine::Vec2(-0.16, 0), t2 + engine::Vec2(0.16, 0),
                         2.2, 0.32);
                }
                if (lb.type != "park" && lb.type != "green" &&
                    lb.plan.size() >= 3) {
                    const double base = lb.baseY - 0.5, top = lb.baseY + lb.height;
                    // ADR-0080: prism extrusion extracted to building_collider
                    // (door notches for ENTERABLE units, roof cap, and a floor
                    // cap at the drawn Ground slab so whoever is inside stands
                    // on the floor they see -- not the pad 0.5 m below it).
                    // EXIT AUDIT (citywide enable): a door whose exit point
                    // (foot + 1.5 n) lands inside ANY building plan opens
                    // into a neighbour -- stepping out would embed the
                    // player in that neighbour's collider. Such units demote
                    // to non-enterable BEFORE the notch is cut (the aperture
                    // stays drawn; TECH_DEBT: the lot pass should re-pick
                    // the entrance edge instead).
                    std::vector<engine::BuildingUnit> units = lb.units;
                    // (the baked lots do not hold a unit's use nor its facade kit: found once here, for its collider, its
                    // record and all that read them)
                    for (engine::BuildingUnit& u : units) engine::applyFloorUse(u.params, u.recipe.empty() ? lb.recipe : u.recipe, lb.type);
                    for (engine::BuildingUnit& u : units) {
                        if (!u.enterable) continue;
                        bool clear = true;
                        for (const engine::DoorSpec& d : u.doors) {
                            const engine::Vec2 outP = d.foot + d.normal * 1.5;
                            for (const engine::LotBuilding& ob : grown.lots) {
                                if (ob.type == "park" ||
                                    ob.type == "green" || ob.plan.size() < 3)
                                    continue;
                                // A COMPLEX's doors open into its own lot by design (cells.h, issue #105 step 5):
                                // a bundle's inner tube is entered through its neighbour's lobby (two coincident
                                // doorways, each unit's own notch), a courtyard's shops open onto the court. The
                                // lot's plan is the whole block; its units collide one by one.
                                if (&ob == &lb && units.size() > 1) continue;
                                if (engine::pointInPolygon(ob.plan, outP)) {
                                    clear = false;
                                    if (std::getenv("RT_PRINT_DEMOTED"))
                                        LOG_INFO << "[demoted] " << lb.recipe << " at (" << lb.site.x << ", "
                                                 << lb.site.y << ") floors " << u.params.floors
                                                 << " envelope " << static_cast<int>(u.params.envelope)
                                                 << " door (" << d.foot.x << ", " << d.foot.y << ") n ("
                                                 << d.normal.x << ", " << d.normal.y << ") exits into "
                                                 << ob.recipe << " at (" << ob.site.x << ", " << ob.site.y
                                                 << ")" << (&ob == &lb ? " [ITSELF]" : "");
                                    break;
                                }
                            }
                            if (!clear) break;
                        }
                        if (!clear) {
                            u.enterable = false;
                            ++blockedDoors;
                        }
                    }
                    std::vector<engine::DoorSpec> doorCuts;
                    for (const engine::BuildingUnit& u : units)
                        if (u.enterable)
                            doorCuts.insert(doorCuts.end(), u.doors.begin(),
                                            u.doors.end());
                    // A PARKING GARAGE you can drive into: its decks, ramps and rails, not a solid prism
                    bool garage = false;
                    for (const engine::BuildingUnit& u : units)
                        if (u.params.parkingDecks && u.plan.size() >= 3 &&
                            engine::garageColliderOf(u.plan, u.params, lb.baseY, buildingsMc.vertices, buildingsMc.indices))
                            garage = true;
                    // ONE BUILDING, ITS TIERS (architectural toolkit, issue #105, step 1): a flat-roofed single
                    // unit collides tier by tier -- every setback deck and the roof deck walkable where the
                    // exterior draws them, the parapets standing, the top cut through over the core's stairs
                    // (the roof exit). Strips and compounds keep the one prism.
                    bool tiered = false;
                    std::size_t ownUnits = 0;   // (a house's garage is a unit of its own, walled on its own below)
                    for (const engine::BuildingUnit& u : units) ownUnits += u.recipe != "house_garage";
                    if (!garage && ownUnits == 1) {
                        const engine::BuildingUnit& u = units.front();
                        // The core's shafts cut every setback deck; the stairs' shafts cut the roof where
                        // the core reaches it.
                        std::vector<engine::Poly2> deckHoles, roofHoles;
                        if (engine::wantsCore(u.params)) {
                            const engine::CorePlan core =
                                engine::coreFor(u.plan, u.params, engine::entranceEdgeFor(u.plan, u.params));
                            deckHoles = engine::coreDeckHoles(core);
                            if (engine::coreReachesRoof(u.params)) roofHoles = engine::coreRoofHoles(core);
                        }
                        tiered = engine::appendBuildingTiers(buildingsMc.vertices, buildingsMc.indices, u.plan,
                                                             u.params, u.baseY, lb.groundY, doorCuts, deckHoles,
                                                             roofHoles);
                    }
                    if (!garage && !tiered) {
                        std::vector<engine::WallCut> cuts;   // (under a pitched roof: the balcony doors)
                        for (const engine::BuildingUnit& u : units)
                            if (u.params.balconies)
                                for (const engine::WallCut& c : engine::balconyCuts(lb.plan, engine::balconyDoors(u.plan, u.params, u.baseY))) cuts.push_back(c);
                        engine::appendBuildingPrism(
                            buildingsMc.vertices, buildingsMc.indices, lb.plan,
                            base, top, lb.baseY + 0.05, doorCuts,
                            lb.baseY - lb.groundY, {}, cuts.empty() ? nullptr : &cuts);
                    }
                    // A HOUSE'S GARAGE (ADR-0731): a unit outside the lot's plan, its own prism at its own height, its bay
                    // the gap a car drives in by
                    for (const engine::BuildingUnit& u : units)
                        if (u.recipe == "house_garage" && u.plan.size() >= 3)
                            engine::appendBuildingPrism(buildingsMc.vertices, buildingsMc.indices, u.plan, u.baseY - 0.3,
                                                        u.baseY + u.params.groundHeight + 0.2, u.baseY + 0.05, doorCuts,
                                                        u.baseY - lb.groundY);
                    // WHAT STANDS ON THE ROOF collides (the tanks, the HVAC, the masts' bases, a lantern, a screen's
                    // ring): the items the grow recorded, walled on the deck they stand on.
                    for (const engine::BuildingUnit& u : units)
                        engine::appendRoofItems(buildingsMc.vertices, buildingsMc.indices, u.roof);
                    // A PAVED lot (ADR-0086) is a walkable slab to its lot
                    // line: the plate the lot pass drew at paveY gets the
                    // same prism treatment (top cap at the plate, sides down
                    // into the ground), else whoever steps off the building
                    // sinks 0.3 m to the terrain under the concrete.
                    if (lb.pavedLot.size() >= 3)
                        engine::appendBuildingPrism(
                            buildingsMc.vertices, buildingsMc.indices, lb.pavedLot,
                            lb.paveY - 1.0, lb.paveY, lb.paveY - 0.5, {}, 0.0);
                    // ...and the strip from it to the sidewalk (pavingAprons), as drawn
                    if (g_lanes.sidewalkTop) {
                        const engine::RenderMesh apron = engine::pavingAprons(lb, g_lanes.sidewalkTop);
                        const uint32_t from = static_cast<uint32_t>(buildingsMc.vertices.size());
                        for (const engine::Vertex& v : apron.vertices) buildingsMc.vertices.push_back(v.position);
                        for (uint32_t ix : apron.indices) buildingsMc.indices.push_back(from + ix);
                    }
                    // Runtime records: one per grown unit (ADR-0080).
                    for (const engine::BuildingUnit& u : units) {
                        cityB.records.push_back({u.plan, u.baseY, lb.groundY,
                                                 lb.height, u.params, u.doors,
                                                 u.enterable, u.recipe.empty() ? lb.recipe : u.recipe,
                                                 lb.type, lb.district});
                        cityB.records.back().beacons = u.beacons;
                        cityB.records.back().roof = u.roof;
                    }
                    // Record the exact prism for the collider debug layer.
                    colliderPrisms.push_back({lb.plan, base, top, lb.district, lb.type});
                }
                // Tag it as a place the agents can route to. An unbuilt GREEN is
                // scenery, not a schedule destination — no place tag.
                // A BUS DEPOT (sculptBusDepot): no place for the schedules, its bays a garage only buses use, anchored
                // on the street in front of its gate
                // ...and an OPEN LOT's CAR PARK (recipe "car_park", sculptCarPark): the same yard, its stalls a garage for cars
                // A GAS STATION's pumps (ADR-0357): a FuelStop per standing place, where the player's car fills
                for (const engine::LotBuilding::Area& ar : lb.areas) {
                    if (ar.kind != "fuel_pump") continue;
                    const Entity fe = world.create();
                    world.add<engine::FuelStop>(fe, {ar.center, ar.axis, ar.halfL, ar.halfW});
                    ++fuelStops;
                }
                // (a bus depot's yard, an open lot's car park, a garage's decks and a big box's parking lot are built and
                // drawn, but nobody parks in them: their stalls were the old driving's bays, gone with ADR-0460 and
                // ADR-0462; the new driving parks in the road model's kerb spaces)
                if (lb.type == "depot" && lb.recipe != "gas_station" && lb.recipe != "car_park") {
                    int bays = 0;
                    for (const engine::LotBuilding::Area& ar : lb.areas) bays += ar.kind == "bus_bay" ? 1 : 0;
                    if (bays > 0) {
                        ++depotYards;
                        depotBays += bays;
                    }
                }
                if (lb.type != "green" && lb.type != "depot") {
                    engine::AuthoredPlace p;
                    p.type = lb.type;
                    p.x = static_cast<float>(lb.site.x);
                    p.z = static_cast<float>(lb.site.y);
                    // WHAT IT IS, to the citysim: its recipe (the place kind -- a teaching hall, a residence hall
                    // -- and a home's dwellings come from it there, places.lua) and how many units it grew.
                    p.recipe = lb.recipe;
                    p.units = std::max<int>(1, static_cast<int>(lb.units.size()));
                    // The real door (ADR-0080): first unit that has one --
                    // the citysim snaps this place's entrance from a step
                    // outside it instead of from the centroid.
                    for (const engine::BuildingUnit& u : lb.units) {
                        if (u.doors.empty()) continue;
                        const engine::DoorSpec& d0 = u.doors.front();
                        p.hasEntrance = true;
                        p.ex = static_cast<float>(d0.foot.x + d0.normal.x * 1.5);
                        p.ez = static_cast<float>(d0.foot.y + d0.normal.y * 1.5);
                        p.frontage = d0.frontage;   // where it fronts, as the lot pass recorded it (ADR-0474)
                        break;
                    }
                    // (its paths are the road model's walkways now, stated when the lots were read: ADR-0476)
                    for (const engine::LotBuilding::SitSpot& sp : lb.sitSpots)
                        cfg.sitSpots.push_back({sp.at.x, sp.at.y, sp.face.x, sp.face.y, sp.hip, true, {}});
                    // (on an open lot, the part of each inside the lot's own outline: a park's lawn is its bounding box, and
                    // where the lot has a slanted corner that box reaches out over the street -- ci_town's chats stood
                    // in the road there, and a bus waited behind one for good)
                    constexpr double kInsideLotLine = 1.0;
                    for (const engine::LotBuilding::Area& ar : lb.areas) {
                        engine::OBB2 box;
                        box.center = ar.center;
                        box.axis[0] = ar.axis;
                        box.axis[1] = engine::Vec2(-ar.axis.y, ar.axis.x);
                        box.half[0] = ar.halfL;
                        box.half[1] = ar.halfW;
                        if (lb.pad.size() >= 3) box = engine::boxInside(lb.pad, box, kInsideLotLine);
                        if (std::getenv("RT_AREAS_DEBUG") && (box.half[0] != ar.halfL || box.half[1] != ar.halfW))
                            LOG_INFO << "[areas] " << ar.kind << " of " << lb.recipe << " at " << ar.center.x << ' ' << ar.center.y << ", axis "
                                     << ar.axis.x << ' ' << ar.axis.y << ": half " << ar.halfL << " x " << ar.halfW << " -> " << box.half[0]
                                     << " x " << box.half[1] << " at " << box.center.x << ' ' << box.center.y;
                        if (box.half[0] <= 0 || box.half[1] <= 0) continue;
                        cfg.activityAreas.push_back({ar.kind, box.center.x, box.center.y, ar.axis.x, ar.axis.y, box.half[0], box.half[1]});
                    }
                    // A PLAYGROUND (an open lot's, the swings and the frames): where the children play (activities.lua
                    // `play`; Glenn, 2026-11-02: "play at parks and playgrounds") -- its box, a metre in off the fence
                    if (lb.recipe == "playground" && lb.plan.size() >= 3) {
                        const engine::OBB2 ob = engine::orientedBoundingBox(lb.plan);
                        const int la = ob.longAxis();
                        const double hl = ob.half[la] - 1.0, hw = ob.half[1 - la] - 1.0;
                        if (hl > 2.0 && hw > 2.0)
                            cfg.activityAreas.push_back({"playground", ob.center.x, ob.center.y, ob.axis[la].x, ob.axis[la].y, hl, hw});
                    }
                    for (const engine::Poly2& lp : lb.loops) {
                        std::vector<std::array<double, 2>> pts;
                        for (const engine::Vec2& v : lp) pts.push_back({v.x, v.y});
                        if (pts.size() >= 3) cfg.jogLoops.push_back(std::move(pts));
                    }
                    // ONE BUSINESS PER SHOP UNIT (storefronts plan, stage 1): each shopfront of the ground storey is
                    // its own place, of its trade's type and hours (trades.h), its door the entrance, its site a step
                    // inside -- the trade the facade drew, the interior was furnished for, and the fascia wears. A shop
                    // building with fronts is its shops; without, it stays one generic shop (the citysim deals it a
                    // kind: retailKindFor).
                    int fronts = 0;
                    for (const engine::BuildingUnit& u : lb.units) {   // a Japanese tower's store and restaurant floors
                        std::vector<engine::MallSign> boards;
                        if (u.plan.size() < 3 || !engine::towerSignsOf(u.plan, u.params, boards)) continue;
                        const uint32_t ts = static_cast<uint32_t>(std::lround(u.plan[0].x * 3.0)) * 73856093u ^
                                            static_cast<uint32_t>(std::lround(u.plan[0].y * 3.0)) * 19349663u;
                        const Vec2 door = u.doors.empty() ? centroid(u.plan) : u.doors.front().foot + u.doors.front().normal * 1.5;
                        for (const engine::MallSign& b : boards) {
                            engine::ShopSign sign;
                            sign.text = b.sky ? engine::skyName(ts) : engine::anchorName(ts);
                            sign.trade = b.sky ? 14 : 2;
                            sign.n = Vec3(b.n.x, 0, b.n.y);
                            if (b.vertical) {   // reads down the board
                                sign.right = Vec3(0, -1, 0);
                                sign.up = cross(sign.n, Vec3(0, 1, 0)) * -1.0;
                                sign.width = (b.y1 - b.y0);
                                sign.height = b.width - 0.2;
                            } else {
                                sign.up = Vec3(0, 1, 0);
                                sign.right = cross(sign.n * -1.0, sign.up);
                                sign.width = b.width - 0.4;
                                sign.height = (b.y1 - b.y0) - 0.3;
                            }
                            sign.centre = Vec3(b.centre.x, u.baseY + 0.5 * (b.y0 + b.y1), b.centre.y);
                            shopSigns.push_back(std::move(sign));
                            // and the places they name: the store (a shop), the restaurant floors (a restaurant and a bar
                            // each), all entered by the tower's own door
                            const int n = b.sky ? 2 * u.params.dineFloors : 1;
                            for (int k = 0; k < n; ++k) {
                                engine::AuthoredPlace sp;
                                sp.type = !b.sky ? "shop" : (k & 1) ? "bar" : "restaurant";
                                sp.x = static_cast<float>(centroid(u.plan).x);
                                sp.z = static_cast<float>(centroid(u.plan).y);
                                sp.openHour = !b.sky ? 10.0f : (k & 1) ? 17.0f : 11.0f;
                                sp.closeHour = !b.sky ? 20.0f : (k & 1) ? 1.0f : 23.0f;
                                sp.hasEntrance = true;
                                sp.ex = static_cast<float>(door.x);
                                sp.ez = static_cast<float>(door.y);
                                sp.name = b.sky ? engine::skyName(ts + 31u * static_cast<uint32_t>(k)) : sign.text;
                                cfg.places.push_back(std::move(sp));
                            }
                        }
                    }
                    for (const engine::BuildingUnit& u : lb.units) {   // a mall's: a board over every entrance and anchor
                        std::vector<engine::MallSign> boards;
                        if (u.plan.size() < 3 || !engine::mallSignsOf(u.plan, u.params, boards)) continue;
                        const uint32_t ms = static_cast<uint32_t>(std::lround(u.params.mallCourt.x)) * 73856093u ^
                                            static_cast<uint32_t>(std::lround(u.params.mallCourt.y)) * 19349663u;
                        int ai = 0;
                        for (const engine::MallSign& b : boards) {
                            engine::ShopSign sign;
                            sign.text = b.anchor ? engine::anchorName(ms + 977u * static_cast<uint32_t>(++ai)) : engine::mallName(ms);
                            sign.trade = b.anchor ? 13 : 2;
                            sign.n = Vec3(b.n.x, 0, b.n.y);
                            sign.up = Vec3(0, 1, 0);
                            sign.right = cross(sign.n * -1.0, sign.up);
                            sign.width = b.width - 0.4;
                            sign.height = (b.y1 - b.y0) - 0.3;
                            sign.centre = Vec3(b.centre.x, u.baseY + 0.5 * (b.y0 + b.y1), b.centre.y);
                            shopSigns.push_back(std::move(sign));
                        }
                    }
                    for (const engine::BuildingUnit& u : lb.units) {
                        if (u.plan.size() < 3) continue;
                        for (const engine::ShopFront& sf : engine::shopFrontsOf(u.plan, u.params)) {
                            const engine::TradeInfo* tr = engine::tradeById(sf.trade);
                            if (!tr) continue;
                            engine::AuthoredPlace sp;
                            sp.type = tr->placeType;
                            sp.x = static_cast<float>(sf.door.x - sf.n.x * 2.5);
                            sp.z = static_cast<float>(sf.door.y - sf.n.y * 2.5);
                            sp.openHour = tr->openHour;
                            sp.closeHour = tr->closeHour;
                            sp.hasEntrance = true;
                            sp.ex = static_cast<float>(sf.door.x + sf.n.x * 1.5);
                            sp.ez = static_cast<float>(sf.door.y + sf.n.y * 1.5);
                            if (sf.indoor) {   // a mall's unit: in through the mall's own doors
                                sp.ex = static_cast<float>(sf.entry.x);
                                sp.ez = static_cast<float>(sf.entry.y);
                            }
                            ++tradePlaces[tr->name];
                            // ITS NAME, and the board over its fascia that carries it (shop_signs.h)
                            const uint32_t nameSeed = static_cast<uint32_t>(std::lround(sf.door.x * 4.0)) * 73856093u ^
                                                      static_cast<uint32_t>(std::lround(sf.door.y * 4.0)) * 19349663u;
                            sp.name = engine::shopName(sf.trade, nameSeed);
                            if (sf.fasciaY1 > sf.fasciaY0 + 0.2) {
                                const Vec2 d = normalize(sf.b - sf.a);
                                const Vec2 x0 = sf.a + d * 0.25, x1 = sf.b - d * 0.25;
                                engine::ShopSign sign;
                                sign.text = sp.name;
                                sign.trade = sf.trade;
                                // NEON (stage 3): a bar's name in script, a club's in tube letters
                                sign.style = sf.trade == 14 ? 1 : sf.trade == 15 ? 2 : 0;
                                sign.neon = engine::neonColour(sf.trade, nameSeed);
                                sign.n = Vec3(sf.n.x, 0, sf.n.y);
                                sign.up = Vec3(0, 1, 0);
                                sign.right = cross(sign.n * -1.0, sign.up);   // reads left to right from the street
                                sign.width = (x1 - x0).length();
                                sign.height = (sf.fasciaY1 - sf.fasciaY0) - 0.08;
                                const Vec2 mid = (x0 + x1) * 0.5 + sf.n * (sf.fasciaProud + 0.03);
                                sign.centre = Vec3(mid.x, u.baseY + 0.5 * (sf.fasciaY0 + sf.fasciaY1), mid.y);
                                if (sign.width > 1.0) shopSigns.push_back(std::move(sign));
                            }
                            // THE OPEN SIGN (stage 3): in the window beside the door, under the fascia, a hand's
                            // width behind the glass -- lit by the citysim while someone is on shift (not a club's: it
                            // has its neon and a doorman)
                            if (sf.trade != 15) {
                                const Real L = (sf.b - sf.a).length();
                                const Vec2 d = (sf.b - sf.a) * (1.0 / std::max(L, Real(1e-6)));
                                const Real td = dot(sf.door - sf.a, d);
                                // the middle of the wider pane: between the door's frame (~1 m off its centre)
                                // and the unit's end pier
                                const bool left = td > L - td;
                                const Real lo = left ? 0.35 : td + 1.0, hi = left ? td - 1.0 : L - 0.35;
                                const Real at = 0.5 * (lo + hi);
                                if (hi - lo > engine::kOpenSignW + 0.3) {
                                    const Vec2 c = sf.a + d * at - sf.n * 0.3;
                                    const Real top = sf.fasciaY1 > sf.fasciaY0 + 0.2 ? sf.fasciaY0 : Real(2.6);
                                    openSpots.push_back({Vec3(c.x, u.baseY + top - 0.45, c.y), sf.n,
                                                         static_cast<int>(cfg.places.size())});
                                }
                            }
                            cfg.places.push_back(std::move(sp));
                            ++fronts;
                        }
                    }
                    // ITS FLOOR AREA (the busy streets): every storey of every unit, the weight the citysim draws its
                    // residents or its staff by -- less the shop fronts, which are places of their own
                    {
                        double m2 = 0;
                        for (const engine::BuildingUnit& u : lb.units)
                            if (u.plan.size() >= 3) m2 += engine::area(u.plan) * (1.0 + std::max(0, u.params.floors));
                        p.floorArea = static_cast<float>(std::max(0.0, m2 - 60.0 * fronts));
                    }
                    // FLATS OVER THE SHOPS (Glenn, 2026-11-01: "build denser housing"): a shop building whose upper
                    // floors are homes (BuildingParams::residential -- mixed use, a brick shop, a corner shop) is a
                    // HOME as well, its floor the storeys above the ground. It housed nobody: 15,658 dwellings on
                    // island_8_nature, 40% more than its homes.
                    if (lb.type == "shop") {
                        double flats = 0;
                        for (const engine::BuildingUnit& u : lb.units)
                            if (u.params.residential && u.plan.size() >= 3) flats += engine::area(u.plan) * std::max(0, u.params.floors);
                        if (flats > 0) {
                            engine::AuthoredPlace h = p;
                            h.type = "home";
                            h.units = 1;   // one block of flats, cut by its floor
                            h.floorArea = static_cast<float>(flats);
                            h.name.clear();
                            cfg.places.push_back(std::move(h));
                            p.floorArea = static_cast<float>(std::max(0.0, p.floorArea - flats));   // the shop is its ground floor
                        }
                    }
                    if (!(fronts > 0 && lb.type == "shop")) cfg.places.push_back(std::move(p));
                }

                // One tree (bark + leaf entities) planted at a world spot —
                // shared by the legacy scatter and the sculpted treeSpots.
                // Lot trees (yard spots, park spots, green lots) are the city's own planting
                // and follow the scatter's two rules: stand on the DRAWN ground (the leaf mesh,
                // dressingGround — not the smooth field, which sits metres off it across a pad
                // edge) and never on the road AS DRAWN (drawn_road.h — the lot pass's own
                // pruning only knows the centreline graph, which misses junction pads).
                auto plantTreeAt = [&](double px, double pz, double scale,
                                       uint32_t th) {
                    if (lotRoad.covers(px, pz)) { ++lotTreesOnRoad; return; }
                    Vec3 tPos(px, 0, pz);
                    tPos.y = dressingGround ? dressingGround(tPos.x, tPos.z)
                                            : (entityGround ? entityGround(tPos.x, tPos.z) : 0.0);
                    const bool park = lb.type == "park" || lb.type == "green";
                    const std::size_t from = park ? yardKits : 0, kinds = park ? lotRecipeKits.size() - yardKits : yardKits;
                    if (!kinds) return;
                    const std::size_t ki = from + th % kinds;
                    const double h = lotRecipeKits[ki].height;
                    if (!park && (th >> 5) % 1000u >= lotTreeRules.yardKeep * 1000.0) { ++treesThinned; return; }
                    scale = engine::sizeForCrown(lotRecipeKits[ki].reach, scale, park ? lotTreeRules.parkCrown : lotTreeRules.yardCrown,
                                                 (th % 97u) / 96.0);
                    // ...and never up through what is drawn over it (a track, a viaduct): see the street trees
                    if (lotRoad.blocksTree(tPos.x, tPos.z, tPos.y, h * scale, 0.3 * h * scale)) { ++lotTreesOnRoad; return; }
                    lotRecipeCells[{static_cast<int>(std::floor(tPos.x / 280.0)), static_cast<int>(std::floor(tPos.z / 280.0))}][ki].push_back(
                        Mat4::trs(tPos, Quat::fromAxisAngle(Vec3(0, 1, 0), (th % 628u) / 100.0), Vec3(scale, scale, scale)));
                };
                // SCULPTED lots (parks, house yards) carry their own
                // deterministic tree spots: (x, trunk scale, z).
                if (!lb.treeSpots.empty()) {
                    ProcRng thRng(static_cast<uint32_t>(
                        std::llround(lb.site.x * 73.1 + lb.site.y * 37.7)) *
                        2654435761u);
                    for (const Vec3& s : lb.treeSpots) {
                        const uint32_t th = thRng.bits();
                        plantTreeAt(s.x, s.z, s.y, th >> 8);
                    }
                }
                if (lb.type == "park" || lb.type == "green" || lb.type == "depot") {
                    // The lot's GROUND is the terrain (device: "remove the
                    // green pads ... make sure they adhere to the ground").
                    // Sculpted parks still carry a padMesh — but it holds only
                    // the plaza + walking paths now; a green has none. The
                    // oriented-box pad survives solely for legacy grid levels
                    // whose lots have no polygon.
                    if (!lb.padMesh.vertices.empty() || lb.pad.empty()) {
                        Entity e = world.create();
                        Transform t;
                        Renderable r;
                        if (!lb.padMesh.vertices.empty()) {
                            t.position = Vec3(0, 0, 0);   // world-space once draped
                            // Ground-relative (kDrapedPartBase): laid on the finished terrain.
                            RenderMesh onGround = lb.padMesh;
                            engine::drapeOnGround(onGround, dressingGround, dressingStep, dressingOrigin,
                                                  /*followCreases=*/lb.type == "park");   // the plaza and its paths
                            r.mesh = assets.acquireMesh(
                                onGround, "lotPad:" + std::to_string(lb.site.x) +
                                          ":" + std::to_string(lb.site.y));
                        } else {
                            t.position = Vec3(lb.site.x, gy + lb.height * 0.5, lb.site.y);
                            t.scale = Vec3(lb.width, lb.height, lb.depth);
                            t.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), lb.yaw);
                            r.mesh = pad;
                        }
                        world.add<Transform>(e, t);
                        world.add<PrevTransform>(e, PrevTransform{t});
                        r.material.albedo = lb.color;
                        r.material.roughness = 1.0f;
                        if (lb.recipe == "car_park") r.material.setSurface(RenderMaterial::Surface::CarPark);   // (its UVs say where its stalls are)
                        r.renderLayer = engine::LayerBuildings;   // debug layer toggle
                        // ground paint: draped flat on the ground, drawn to the level's groundPaint distance (ADR-0585;
                        // the island's ~630 pads past 3 km were each a draw a few pixels across, with no class at all)
                        r.drawClass = engine::DrawClass::GroundPaint;
                        world.add<Renderable>(e, r);
                        // A park's plaza and walking paths: the dressing gate reads them as Path.
                        if (lb.type == "park" && !lb.padMesh.vertices.empty())
                            world.add<LotPartChunk>(e, LotPartChunk{static_cast<uint8_t>(PartId::Path)});
                    }

                    // Trees: deterministic count + spots from the lot position,
                    // scaled by the pad's real area so a block-sized park reads
                    // as a park (device: "scatter more trees around it").
                    // Sculpted lots already planted their own spots above.
                    const uint32_t h = static_cast<uint32_t>(
                        std::llround(lb.site.x * 73.1 + lb.site.y * 37.7)) * 2654435761u;
                    const double padArea = lb.pad.empty()
                        ? static_cast<double>(lb.width * lb.depth)
                        : engine::area(lb.pad);
                    const int nTrees = lb.type == "depot" || lb.recipe == "playground" || lb.recipe == "community_garden" ? 0
                        : lb.type == "park"
                        ? std::max(3, std::min(14, static_cast<int>(padArea / 60.0)))
                        : std::max(1, std::min(4, static_cast<int>(padArea / 140.0)));
                    for (int ti = 0; lb.treeSpots.empty() && ti < nTrees; ++ti) {
                        const uint32_t th = h ^ (0x9e3779b9u * static_cast<uint32_t>(ti + 1));
                        // Spread across ~90% of the pad; the point-in-polygon
                        // shrink below pulls strays back onto the grass.
                        const double fx = ((th & 0xFFu) / 255.0 - 0.5) * 0.9;
                        const double fz = (((th >> 8) & 0xFFu) / 255.0 - 0.5) * 0.9;
                        const double cy = std::cos(lb.yaw), sy = std::sin(lb.yaw);
                        double lx = fx * lb.width, lz = fz * lb.depth;
                        // Keep the tree on the pad: shrink toward the centroid
                        // until the spot is inside the lot polygon.
                        //
                        // THE TRAPDOOR. The exit test used to be
                        // `pointInPolygon(...) || f * 0.55 <= 0.1`, so a spot
                        // that never landed on the pad was given up on at
                        // f ~ 0.166 and planted ANYWAY -- unvetted, right where
                        // the shrink was heading. The pads themselves ARE
                        // pushed clear of roads (pushPolyClearOfRoads, in
                        // emitGreen and the park path), but `lb.site` is the
                        // centroid of the ORIGINAL footprint, so for a lot
                        // straddling a street the shrink converges INTO the
                        // carriageway. Same shape as the lot pass's
                        // `planOk ? plan : site`: a fallback that silently
                        // accepts an unvetted value. A tree that cannot be put
                        // on its own pad is not planted at all.
                        bool onPad = false;
                        if (!lb.pad.empty()) {
                            for (double f = 1.0; f > 0.1; f *= 0.55) {
                                engine::Vec2 spot(lb.site.x + (lx * cy - lz * sy) * f,
                                                  lb.site.y + (lx * sy + lz * cy) * f);
                                if (engine::pointInPolygon(lb.pad, spot)) {
                                    lx *= f; lz *= f; onPad = true; break;
                                }
                            }
                            if (!onPad) { ++treesOffPad; continue; }
                            ++treesOnPad;
                        } else {
                            // No pad to test against. Counted separately so the
                            // census says how many these are before anyone
                            // tightens it further.
                            ++treesNoPad;
                        }
                        const double scale = 0.8 + ((th >> 24) & 0x3Fu) / 63.0 * 0.6;
                        plantTreeAt(lb.site.x + lx * cy - lz * sy,
                                    lb.site.y + lx * sy + lz * cy, scale,
                                    th >> 16);
                    }
                }
            }
            {   // (the recipe lot trees: a group a cell, a kit and a level part)
                std::size_t planted = 0, groups = 0, cardMeshes = 0;
                // each fitted beside the buildings (tree_room.h, ADR-0779): turned, then smaller, then left out
                {
                    engine::TreeRoom room(cityB.records);
                    std::size_t touched = 0, smaller = 0, out = 0;
                    for (auto& [cell, byKit] : lotRecipeCells)
                        for (auto& [ki, xf] : byKit) {
                            std::vector<Mat4> kept;
                            for (const Mat4& m : xf) {
                                const Vec3 foot(m.m[0][3], m.m[1][3], m.m[2][3]);
                                const Real scale = std::hypot(m.m[0][0], m.m[2][0]);
                                const engine::TreeFit f = room.fit(lotRecipeKits[ki].reach, foot, std::atan2(-m.m[2][0], m.m[0][0]), scale);
                                touched += f.touched;
                                if (!f.fits) { ++out; continue; }
                                smaller += f.scale < scale - 1e-6;
                                kept.push_back(f.touched ? Mat4::trs(foot, Quat::fromAxisAngle(Vec3(0, 1, 0), f.yaw), Vec3(f.scale, f.scale, f.scale)) : m);
                            }
                            xf = std::move(kept);
                        }
                    if (touched)
                        LOG_INFO << "[citylots] lot trees that grew into a building: " << touched << " (" << touched - smaller - out
                                 << " turned, " << smaller << " planted smaller, " << out << " left out)";
                }
                for (auto& [cell, byKit] : lotRecipeCells)
                    for (auto& [ki, xf] : byKit) {
                        if (xf.empty()) continue;
                        planted += xf.size();
                        for (const RecipeTreePart& pt : lotRecipeKits[ki].parts) {
                            InstanceGroup g;
                            g.mesh = pt.mesh;
                            g.material = pt.mat;
                            g.transforms = xf;
                            g.drawDistance = pt.drawM;
                            g.minDistance = pt.minM;
                            g.drawClass = engine::DrawClass::Scenery;
                            g.renderLayer = engine::LayerFoliage;
                            Vec3 cen(0, 0, 0);
                            for (const Mat4& m : xf) cen = cen + Vec3(m.m[0][3], m.m[1][3], m.m[2][3]);
                            cen = cen / static_cast<Real>(xf.size());
                            Real spread = 0;
                            for (const Mat4& m : xf) spread = std::max(spread, (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - cen).length());
                            g.boundsCenter = cen;
                            g.boundsRadius = spread + lotRecipeKits[ki].height * 1.3;
                            world.add<InstanceGroup>(world.create(), g);
                            ++groups;
                        }
                        // ...and the far half of their shadows, the impostor's crossed cards, one mesh a cell and kit
                        // (ADR-0586): each tree's place, turn and size read back from its own transform
                        const CityRecipeKit& kit = lotRecipeKits[ki];
                        if (!kit.impostor) continue;
                        RenderMesh cards;
                        for (const Mat4& m : xf) {
                            ForestTree t;
                            t.scale = static_cast<float>(std::hypot(m.m[0][0], m.m[2][0]));   // (local x: (cos, 0, sin) x scale)
                            t.yaw = static_cast<float>(std::atan2(m.m[2][0], m.m[0][0]));
                            t.pos = Vec3(m.m[0][3], m.m[1][3] + 0.15 * t.scale, m.m[2][3]);   // (the cards sit 0.15 down, as the forest's)
                            appendImpostorShadow(cards, t, kit.slot);
                        }
                        cards.materialIndex = 0;
                        Entity e = world.create();
                        world.add<Transform>(e, Transform{});
                        world.add<PrevTransform>(e, PrevTransform{Transform{}});
                        Renderable r;
                        r.mesh = assets.acquireMesh(cards, "lotTree:cards:" + std::to_string(cell.first) + ":" + std::to_string(cell.second) +
                                                               ":" + std::to_string(ki));
                        r.material = kit.shadowMat;
                        r.drawDistance = 610.0;
                        r.drawClass = engine::DrawClass::Scenery;
                        r.renderLayer = engine::LayerFoliage;
                        world.add<Renderable>(e, r);
                        ++cardMeshes;
                    }
                if (planted) LOG_INFO << "[trees] lot trees as recipe trees: " << planted << " in " << groups << " groups, "
                                      << cardMeshes << " impostor shadow meshes";
            }
            LOG_INFO << "[trees] scatter: " << treesOnPad << " on pad, "
                     << treesOffPad << " skipped (not placeable on their pad), "
                     << treesNoPad << " planted with no pad to test, "
                     << lotTreesOnRoad << " kept off the drawn road, " << treesThinned << " thinned out of the gardens";
            if (depotYards) LOG_INFO << "[citylots] " << depotYards << " bus depots, " << depotBays << " bus bays";
            if (fuelStops) LOG_INFO << "[citylots] " << fuelStops << " fuel stops at the gas stations";
            if (!tradePlaces.empty()) {
                std::string line;
                int all = 0;
                for (const auto& kv : tradePlaces) { line += " " + kv.first + " " + std::to_string(kv.second); all += kv.second; }
                LOG_INFO << "[citylots] " << all << " shop units are places of their trade:" << line;
            }
            // THE SHOP SIGNS (storefronts stage 2): each business's name on its fascia, lettered into atlas pages
            // and merged per 200 m cell, like the street-name blades
            if (const engine::Font* font = engine::signFont(); font && !shopSigns.empty()) {
                // two sets: the lettered boards (the page is its own emissive map) and the NEON (stage 3: its own
                // glow pages, the tubes and their halo, much brighter)
                std::vector<engine::ShopSign> boardSigns, neonSigns;
                for (engine::ShopSign& sg : shopSigns)
                    ((sg.style != 0 && engine::neonFont()) ? neonSigns : boardSigns).push_back(sg);
                int cellNo = 0;
                auto place = [&](const std::vector<engine::ShopSign>& set, const engine::Font& face, const engine::Font* tube,
                                 double glow) { return placeShopSignSet(world, renderer, assets, set, face, tube, glow, cellNo); };
                const engine::ShopSignAtlas atlas = place(boardSigns, *font, nullptr, 1.1);   // (2.2 washed the colours to white)
                const engine::ShopSignAtlas neon = neonSigns.empty() ? engine::ShopSignAtlas{}
                                                                     : place(neonSigns, *engine::neonFont(), engine::tubeFont(), 2.4);
                LOG_INFO << "[signs] neon: " << neonSigns.size() << " signs on " << neon.pages.size() << " page(s); smallest capitals "
                         << neon.smallestCapPx << " px";
                if (std::getenv("RT_SIGN_DEBUG"))
                    for (std::size_t k = 0; k < shopSigns.size(); k += std::max<std::size_t>(1, shopSigns.size() / 12))
                        std::fprintf(stderr, "[sign] \"%s\" centre %.1f %.1f %.1f n %.2f %.2f w %.1f h %.2f\n", shopSigns[k].text.c_str(),
                                     shopSigns[k].centre.x, shopSigns[k].centre.y, shopSigns[k].centre.z, shopSigns[k].n.x, shopSigns[k].n.z,
                                     shopSigns[k].width, shopSigns[k].height);
                LOG_INFO << "[signs] " << shopSigns.size() << " shop signs on " << atlas.pages.size()
                         << " atlas page(s), " << cellNo << " cells; smallest capitals " << atlas.smallestCapPx << " px";
            }
            // THE OPEN SIGNS (stage 3): one sign mesh, two groups per 200 m cell -- lit and dark -- and the citysim
            // deals the signs between them by who is on shift (engine::OpenSigns)
            if (const engine::Font* tube = engine::tubeFont(); tube && !openSpots.empty()) {
                engine::TextImage day, lit;
                engine::openSignImages(*tube, day, lit);
                const TextureHandle dayTex = renderer.uploadTexture(day.w, day.h, 4, day.rgba.data());
                const TextureHandle litTex = renderer.uploadTexture(lit.w, lit.h, 4, lit.rgba.data());
                const MeshHandle mesh = assets.acquireMesh(engine::openSignMesh(), "city:opensign");
                std::map<std::pair<int, int>, std::vector<std::size_t>> cells;
                for (std::size_t k = 0; k < openSpots.size(); ++k)
                    cells[{static_cast<int>(std::floor(openSpots[k].at.x / 200.0)), static_cast<int>(std::floor(openSpots[k].at.z / 200.0))}].push_back(k);
                for (const auto& [key, idx] : cells) {
                    InstanceGroup g;
                    g.mesh = mesh;
                    g.material.albedo = Vec3(1, 1, 1);
                    g.material.roughness = 0.3f;
                    g.material.albedoMap = dayTex;
                    g.material.emissiveMap = litTex;
                    g.material.flags |= RenderMaterial::FLAG_TWO_SIDED | RenderMaterial::FLAG_ALPHA_TEST;
                    g.boundsCenter = Vec3((key.first + 0.5) * 200.0, 0, (key.second + 0.5) * 200.0);
                    Real lo = 1e30, hi = -1e30;
                    for (std::size_t k : idx) { lo = std::min(lo, openSpots[k].at.y); hi = std::max(hi, openSpots[k].at.y); }
                    g.boundsCenter.y = 0.5 * (lo + hi);
                    g.boundsRadius = 150.0 + 0.5 * (hi - lo);
                    g.drawDistance = 140.0;
                    g.drawClass = engine::DrawClass::Furniture;
                    engine::OpenSigns os;
                    for (std::size_t k : idx) {
                        const OpenSpot& sp = openSpots[k];
                        os.at.push_back(Mat4::translate(sp.at.x, sp.at.y, sp.at.z) * Mat4::rotateY(std::atan2(sp.n.x, sp.n.y)));
                        os.place.push_back(sp.place);
                    }
                    os.lit.assign(idx.size(), 0xFF);
                    InstanceGroup dark = g;
                    dark.transforms = os.at;   // dark until the citysim says otherwise
                    g.material.emission = Vec3(1.0, 1.0, 1.0) * 2.2;   // (a lit sign: bright by day too)
                    os.dark = world.create();
                    world.add<InstanceGroup>(os.dark, dark);
                    const Entity litE = world.create();
                    world.add<InstanceGroup>(litE, g);
                    world.add<engine::OpenSigns>(litE, std::move(os));
                }
                LOG_INFO << "[signs] " << openSpots.size() << " OPEN signs in " << cells.size() << " cells";
            }
            if (!buildingsMc.indices.empty()) {
                // Jolt mesh triangles are SINGLE-SIDED, and the grown plans
                // arrive with mixed winding (offset/prow/courtyard plans flip
                // orientation) — a wrong-way wall lets bullets sail through
                // from outside (device: "I can shoot through them at certain
                // angles"). Emit every triangle both ways so the prism is
                // solid regardless of plan winding.
                engine::mirrorTriangles(buildingsMc.indices);
                Entity ce = world.create();
                Transform ct;
                world.add<Transform>(ce, ct);
                world.add<PrevTransform>(ce, PrevTransform{ct});
                buildingsMc.friction = 0.85;
                world.add<engine::MeshCollider>(ce, std::move(buildingsMc));
            }
            lotStage("buildings+trees+collider");
            if (!cityB.records.empty()) {
                cityB.buildIndex();
                std::size_t doorCount = 0, enterableCount = 0;
                for (const engine::BuildingRecord& r : cityB.records) {
                    doorCount += r.doors.size();
                    if (r.enterable) ++enterableCount;
                }
                LOG_INFO << "[buildings] " << cityB.records.size()
                         << " records, " << doorCount << " doors, "
                         << enterableCount << " enterable (" << blockedDoors
                         << " demoted: exit into a neighbour)";
                {   // Finish census (device: "most buildings ... still
                    // white"): the classes actually DEALT across enterable
                    // units, so dead seed bits or a skewed palette shows
                    // in one line instead of a walkthrough.
                    int hf[5] = {0, 0, 0, 0, 0}, hs2[4] = {0, 0, 0, 0},
                        hp[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                    for (const auto& r : cityB.records) {
                        if (!r.enterable) continue;
                        ++hf[((r.params.seed >> 6) & 7u) % 5u];
                        ++hs2[(r.params.seed >> 9) & 3u];
                        ++hp[(r.params.seed >> 11) & 7u];
                    }
                    char fin[192];
                    std::snprintf(fin, sizeof fin,
                                  "[interiors] floors %d/%d/%d/%d/%d "
                                  "stairs %d/%d/%d/%d "
                                  "paints %d/%d/%d/%d/%d/%d/%d/%d",
                                  hf[0], hf[1], hf[2], hf[3], hf[4], hs2[0],
                                  hs2[1], hs2[2], hs2[3], hp[0], hp[1],
                                  hp[2], hp[3], hp[4], hp[5], hp[6], hp[7]);
                    LOG_INFO << fin;
                }
                // every city stands the prefabs there are, unless its level names other lists
                const nlohmann::json simJson = root.contains("citysim") && root["citysim"].is_object() ? root["citysim"] : nlohmann::json::object();
                cityB.prefabSwaps = simJson.value("prefabSwaps", std::string("prefab_swaps.lua"));
                cityB.prefabDoors = simJson.value("prefabDoors", std::string("building_doors.lua"));
                world.add<engine::CityBuildings>(world.create(),
                                                std::move(cityB));
            }
            // NO HOLES WHILE A CELL STREAMS (the city's next ten #10; every aerial shot after a jump or a fast flight
            // showed empty blocks): a cell's mass-box proxy draws only past facadeDistance, so while its facade and
            // detail tiers were still streaming in nothing at all stood there. The tiers' commit and unload keep a
            // count per cell; with none resident the proxy draws at every distance, and goes back to the far ring the
            // moment a tier lands.
            struct CellCover {
                std::map<std::pair<int, int>, int> resident;
                std::map<std::pair<int, int>, std::vector<Entity>> proxies;
                double farFrom = 0;   // the proxies' minDistance when a tier is resident
            };
            auto cellCover = std::make_shared<CellCover>();
            static const bool noStandIn = std::getenv("RT_NO_STANDIN") != nullptr;   // A/B: the proxies' old far-only rule
            auto setCover = [cellCover, wpc = &world](std::pair<int, int> key, int delta) {
                if (noStandIn) return;
                int& n = cellCover->resident[key];
                const bool was = n > 0;
                n = std::max(0, n + delta);
                if (was == (n > 0)) return;
                for (Entity e : cellCover->proxies[key])
                    if (wpc->alive(e))
                        if (Renderable* r = wpc->get<Renderable>(e)) r->minDistance = n > 0 ? cellCover->farFrom : 0.0;
            };
            // One entity per non-empty part class, with the shape-grammar's OWN
            // material recipes: materialFor(PartId) names the procedural surface
            // (brick/concrete/stucco/metal), which gets world-scaled UVs + the
            // baked PBR texture set — identical to the shape:"city" pipeline
            // (user: "we absolutely should be using the pre-existing recipes").
            {
                using Surface = RenderMaterial::Surface;
                // The part materials, their surface textures and the chunk spawner outlive the load:
                // streamed building cells (ADR-0095) are spawned later, by the residency service.
                // Chunked per grid cell (plan P1.1): the whole-district merged
                // mesh defeated frustum culling — any visible corner drew the
                // entire city. One Renderable per (cell, part) gives the AABB
                // cull real granularity. renderCell 0 restores the old merge.
                const double renderCell = cs.value("renderCell", 250.0);
                // HLOD (P1.2): full-detail chunks draw to detailDistance; past
                // it each cell's MASS-BOX proxy takes over (baked below from
                // the lots' oriented boxes). 0 disables the swap.
                const auto [detailDistance, facadeDistance] = buildingTiers(cs);
                // R2 (city-render-perf): the optional MIDDLE tier. When
                // facadeDistance > detailDistance, full facades stop at
                // detailDistance, the FLAT LOD1 facades carry the ring out to
                // facadeDistance, and the mass boxes take over past that.
                // Absent (0), everything behaves exactly as before.
                const bool haveFlat = !grown.flatParts.empty() ||
                    std::any_of(grown.cellParts.begin(), grown.cellParts.end(), [](const engine::lotcache::LotCellPart& c) { return c.flat; });
                const bool threeTier =
                    facadeDistance > detailDistance && detailDistance > 0 && haveFlat;
                // Per part: the material, its surface textures (one bake per surface class) and the
                // draw-distance scale — derived once and applied to every chunk of the part, whichever
                // tier and wherever the chunk came from (grown here or read per cell from the bundle).
                struct PartProto { Renderable proto; Surface surf = Surface::None; bool reUV = false; double ddScale = 1.0; bool ready = false; };
                struct PartSpawnState {
                    SurfaceTexCache lotTex;                  // one bake+upload per surface class
                    std::map<std::size_t, PartProto> protos;
                    TextureHandle roomAtlas{};               // baked on first sight of a lit-glass part (interior mapping)
                };
                auto spawnState = std::make_shared<PartSpawnState>();
                Renderer* rendererP = &renderer;
                std::function<PartProto&(std::size_t, bool)> protoFor = [spawnState, rendererP](std::size_t pi, bool scaleSmallParts) -> PartProto& {
                    Renderer& renderer = *rendererP;
                    SurfaceTexCache& lotTex = spawnState->lotTex;
                    TextureHandle& roomAtlas = spawnState->roomAtlas;
                    PartProto& pp = spawnState->protos[pi * 2 + (scaleSmallParts ? 1 : 0)];
                    if (pp.ready) return pp;
                    pp.proto.renderLayer = engine::LayerBuildings;   // debug layer toggle
                    pp.proto.material = materialFor(static_cast<PartId>(pi), Vec3(0.80, 0.78, 0.75));
                    if (static_cast<PartId>(pi) == PartId::GlassLit) {
                        // The faked tier: every lit pane shows a virtual room (interior mapping),
                        // the atlas in the albedo slot; the glass albedo stays for the day look.
                        if (roomAtlas.index == 0) roomAtlas = bakeRoomAtlas(renderer);
                        pp.proto.material.albedoMap = roomAtlas;
                        pp.proto.material.flags |= RenderMaterial::FLAG_INTERIOR_MAP;
                    }
                    pp.surf = pp.proto.material.surface();
                    if (pp.surf != Surface::None) {
                        // FanTop/VentGrille/RoofShingle bake their own UVs in the grammar (centred disc /
                        // plate-fitted / slope-fitted) — a world-planar re-UV would break them. InteriorFloor
                        // is exempt BY PART, not by surface: it authors plank-direction UVs (u along the
                        // room's long axis) but shares WoodSiding with the water tanks, whose world-planar
                        // re-UV must stay.
                        pp.reUV = !surfaceBakesOwnUVs(pp.surf) &&
                                  static_cast<PartId>(pi) != PartId::InteriorFloor &&
                                  static_cast<PartId>(pi) != PartId::InteriorFloorTile &&
                                  static_cast<PartId>(pi) != PartId::InteriorFloorMarble &&
                                  static_cast<PartId>(pi) != PartId::InteriorFloorCarpet;
                        bindSurfaceMaps(pp.proto.material, bakeSurfaceTextures(renderer, pp.surf, lotTex));
                    }
                    // MID TIER: small dressing (HVAC, tanks, trim, doors, hedges) is subpixel long before
                    // the shell swaps to its proxy — cull those parts earlier so the far half of the detail
                    // ring draws bare shells. Superseded in three-tier mode, where EVERY part swaps to LOD1
                    // together at detailDistance (a clean lockstep swap beats a ring of buildings missing
                    // their trim).
                    if (scaleSmallParts) {
                        switch (static_cast<PartId>(pi)) {
                            case PartId::Vent: case PartId::Utility: case PartId::Fan:
                            case PartId::Wood: case PartId::Detail: case PartId::Trim:
                            case PartId::Door: case PartId::Foliage: case PartId::Path:
                                pp.ddScale = 0.55; break;
                            default: break;
                        }
                    }
                    pp.ready = true; return pp;
                };
                const bool farShadows = outlinesCast(cs);
                auto outlined = std::make_shared<std::vector<engine::Poly2>>();   // the plans of what casts by its outline
                if (farShadows)
                    for (const engine::LotBuilding& lb : grown.lots)
                        if (hasOutline(lb)) engine::appendLotPlans(*outlined, lb);
                const auto outsideOutlines = [outlined, farShadows](std::size_t slot, const RenderMesh& chunk) {
                    return farShadows && !engine::isDrapedSlot(slot) && isBuildingShell(static_cast<PartId>(engine::baseSlot(slot)))
                               ? engine::outsidePlans(chunk, *outlined, kOutlineMargin) : RenderMesh{};
                };
                // One chunk (a render cell's share of a part) → one Renderable. World-planar UVs are a
                // per-vertex function of position and normal, so a chunk gets the UVs the whole part would.
                World* worldP = &world;
                AssetManager* assetsP = &assets;
                // A chunk is made in two halves (ADR-0095): PREPARE touches only the mesh -- the drape
                // and the world-planar UVs, the slow part -- and may run on a worker thread; COMMIT binds
                // the material, uploads and makes the entity, on the render thread. The UV rule per part
                // comes from protoFor, which bakes textures, so it is tabled up front (reUVFor).
                auto reUVTable = std::make_shared<std::vector<double>>();   // per base part: 1/tile, 0 = keep UVs
                std::function<void()> tableReUV = [reUVTable, protoFor]() {
                    if (!reUVTable->empty()) return;
                    reUVTable->assign(engine::kDrapedPartBase, 0.0);
                    for (std::size_t pi = 0; pi < engine::kDrapedPartBase; ++pi) {
                        PartProto& pp = protoFor(pi, false);
                        if (pp.reUV) (*reUVTable)[pi] = 1.0 / surfaceWorldTileSize(pp.surf);
                    }
                };
                std::function<void(std::size_t, RenderMesh&)> prepareChunk =
                    [reUVTable, dressingGround, dressingStep, dressingOrigin](std::size_t slot, RenderMesh& chunk) {
                    if (chunk.vertices.empty()) return;
                    // A DRAPED slot is ground-relative dressing: lay it on the drawn ground and
                    // draw it as its base part (city_lots.h, kDrapedPartBase).
                    if (engine::isDrapedSlot(slot))
                        engine::drapeOnGround(chunk, dressingGround, dressingStep, dressingOrigin,
                                              /*followCreases=*/engine::baseSlot(slot) == static_cast<std::size_t>(PartId::Path));
                    const double inv = (*reUVTable)[engine::baseSlot(slot)];
                    if (inv > 0.0) applyWorldPlanarUVs(chunk, inv);
                };
                // Where a beacon chunk stands (its blink phase hashes the cell); zero for anything else.
                auto beaconCentroid = [](std::size_t slot, const RenderMesh& chunk) {
                    const PartId id = static_cast<PartId>(engine::baseSlot(slot));
                    if ((id != PartId::Beacon && id != PartId::BeaconGlow && id != PartId::BeaconHaze) || chunk.vertices.empty())
                        return Vec3(0, 0, 0);
                    Vec3 c(0, 0, 0);
                    for (const Vertex& v : chunk.vertices) c += v.position;
                    return c * (1.0 / static_cast<double>(chunk.vertices.size()));
                };
                // COMMIT takes the chunk already uploaded: in place (spawnChunk) or converted on a
                // residency worker and only copied here (the streamed cells, ADR-0096).
                std::function<Entity(std::size_t, MeshHandle, const Vec3&, double, double, bool)> commitChunk =
                    [protoFor, worldP, renderCell, farShadows](
                        std::size_t slot, MeshHandle mesh, const Vec3& centroid, double minDist, double drawDist, bool scaleSmallParts) -> Entity {
                    World& world = *worldP;
                    const std::size_t pi = engine::baseSlot(slot);
                    PartProto& pp = protoFor(pi, scaleSmallParts);
                    Renderable r = pp.proto;
                    if (drawDist > 0) r.drawDistance = drawDist * pp.ddScale;
                    r.minDistance = minDist;
                    r.lodCell = renderCell > 0 ? renderCell : 250.0;   // every part of the cell swaps together
                    r.drawClass = engine::DrawClass::Structure;
                    r.mesh = mesh;   // world-space, unkeyed
                    if (farShadows && isBuildingShell(static_cast<PartId>(pi)) && !engine::isDrapedSlot(slot))
                        r.material.flags |= RenderMaterial::FLAG_SHADOW_NEAR_HALF;   // (its square's outline casts there)
                    Entity e = world.create();
                    Transform t;   // identity — the mesh sits in world space
                    world.add<Transform>(e, t);
                    world.add<PrevTransform>(e, PrevTransform{t});
                    world.add<Renderable>(e, r);
                    world.add<LotPartChunk>(e, LotPartChunk{static_cast<uint8_t>(pi)});
                    // The lit-window part (WS3): warm interior glow, raised after dusk by the day/night
                    // NightGlow pass — dark at noon by construction (emission starts 0; the material
                    // equals Glass by day).
                    if (static_cast<PartId>(pi) == PartId::LitBand)
                        // Crown bands, signage, podium uplights: the vertex colour is the tint.
                        world.add<engine::NightGlow>(e, engine::NightGlow{Vec3(1.0, 1.0, 1.0) * 1.3, 1.0f, Vec3(1.0, 1.0, 1.0), -1.0f,
                                                                          engine::lightGlowNits("lit_band")});
                    if (static_cast<PartId>(pi) == PartId::GlassLit)
                        // White: the pane's vertex colour is its tint (litTint, FLAG_EMISSIVE_VERTEX_TINT);
                        // 0.5, not 1.3: the room atlas carries the contrast now (a fixture at 1, walls
                        // at ~0.6, floor ~0.25) and the night exposure lifts it, so the fixture clips
                        // to white and the walls keep their tint instead of the whole pane clipping.
                        world.add<engine::NightGlow>(e, engine::NightGlow{Vec3(1.0, 1.0, 1.0) * kPaneEmission, 1.0f, Vec3(1.0, 1.0, 1.0), -1.0f,
                                                                          engine::lightGlowNits("window_pane")});
                    const bool beaconFamily = static_cast<PartId>(pi) == PartId::Beacon ||
                                              static_cast<PartId>(pi) == PartId::BeaconGlow ||
                                              static_cast<PartId>(pi) == PartId::BeaconHaze;
                    if (beaconFamily) {
                        // Aviation beacons: FLASHING on a phase hashed from the 24 m cell the chunk
                        // stands in (beacon chunks are cut that small, so neighbouring towers differ;
                        // the lamp and its halo share the cell, so they share the phase).
                        const Vec3& c = centroid;
                        engine::BeaconBlink bb;
                        engine::beaconCellPhase(static_cast<int>(std::floor(c.x / kBeaconChunk)),
                                                static_cast<int>(std::floor(c.z / kBeaconChunk)), bb.period, bb.phase);
                        bb.baseOpacity = r.material.opacity;   // the halos fade out with the flash
                        if (bb.baseOpacity < 1.0f) r.material.opacity = 0.0f;   // dark at noon by construction
                        // ON SCREEN (the beacon pass divides by the night exposure adaptation, up
                        // to 6x, because a red brighter than ~1 tonemaps to orange, then white —
                        // Glenn: "white and red tinged"): the lamp itself 1.3, a saturated red; its
                        // translucent halo hotter, so the blended haze crosses the bloom threshold
                        // and the light GLOWS (Glenn: "missing an emissive quality").
                        // On screen through their opacity: bulb 0.55 x 3.0 = 1.65, haze 0.22 x 4.5 = 1.0.
                        const Real glow = static_cast<PartId>(pi) == PartId::BeaconGlow ? 3.0
                                        : static_cast<PartId>(pi) == PartId::BeaconHaze ? 4.5 : 1.3;
                        const char* cls = static_cast<PartId>(pi) == PartId::BeaconGlow ? "beacon_glow"
                                        : static_cast<PartId>(pi) == PartId::BeaconHaze ? "beacon_haze" : "beacon_bulb";
                        world.add<engine::NightGlow>(e, engine::NightGlow{Vec3(1.0, 1.0, 1.0) * glow, 1.0f, Vec3(1.0, 1.0, 1.0), -1.0f,
                                                                          engine::lightGlowNits(cls)});
                        world.add<engine::BeaconBlink>(e, bb);
                    }
                    return e;
                };
                // The far half of what a chunk has off every building, kept or let go with the chunk
                std::function<Entity(MeshHandle, double, double)> commitFarShadow = [worldP, renderCell](MeshHandle mesh, double minDist, double drawDist) {
                    Renderable r;
                    r.renderLayer = engine::LayerBuildings;
                    r.drawClass = engine::DrawClass::Structure;
                    r.material = farShadowMaterial();
                    r.minDistance = minDist;
                    if (drawDist > 0) r.drawDistance = drawDist;
                    r.lodCell = renderCell > 0 ? renderCell : 250.0;
                    r.mesh = mesh;
                    const Entity e = worldP->create();
                    worldP->add<Transform>(e, Transform{});
                    worldP->add<PrevTransform>(e, PrevTransform{});
                    worldP->add<Renderable>(e, r);
                    return e;
                };
                tableReUV();
                std::function<Entity(std::size_t, RenderMesh&, double, double, bool)> spawnChunk =
                    [prepareChunk, commitChunk, beaconCentroid, assetsP, outsideOutlines, commitFarShadow](std::size_t slot, RenderMesh& chunk, double minDist, double drawDist, bool scale) -> Entity {
                    prepareChunk(slot, chunk);
                    if (chunk.vertices.empty()) return Entity{};
                    if (const RenderMesh rest = outsideOutlines(slot, chunk); !rest.indices.empty())
                        commitFarShadow(assetsP->acquireMesh(rest, ""), minDist, drawDist);
                    return commitChunk(slot, assetsP->acquireMesh(chunk, ""), beaconCentroid(slot, chunk), minDist, drawDist, scale);
                };
                // Whole parts (grown here, or a whole-part bundle): split per render cell now. One spawner
                // for both tiers, so material binding and chunking cannot diverge between LOD0 and LOD1.
                auto spawnPartChunks = [&](std::vector<RenderMesh>& partsVec, double minDist, double drawDist, bool scaleSmallParts) {
                    for (std::size_t pi = 0; pi < partsVec.size(); ++pi) {
                        RenderMesh& pm = partsVec[pi];
                        if (pm.vertices.empty()) continue;
                        // Beacons chunk FINE (one tower, not one cell), so each roof can flash on its own phase.
                        const bool beaconPart = static_cast<PartId>(pi) == PartId::Beacon ||
                                                static_cast<PartId>(pi) == PartId::BeaconGlow ||
                                                static_cast<PartId>(pi) == PartId::BeaconHaze;
                        const double cellFor = beaconPart ? kBeaconChunk : renderCell;
                        for (RenderMesh& chunk : chunkMeshByCell(pm, cellFor)) spawnChunk(pi, chunk, minDist, drawDist, scaleSmallParts);
                    }
                };
                const char* streamEnv = std::getenv("RT_STREAM_BUILDINGS");
                const bool streamCells = !(streamEnv && streamEnv[0] == '0');
                if (!grown.cellParts.empty() && grown.bundle && streamCells) {
                    // STREAMED (ADR-0095): the bundle's per-cell part sections are registered with the
                    // residency service instead of all instantiated -- full detail within detailDistance
                    // of the camera, flat facades out to facadeDistance, each cell's mass-box proxy
                    // (below, always resident) beyond. One item per cell and tier.
                    std::map<std::tuple<int, int, bool>, std::vector<engine::lotcache::LotCellPart>> cellsOf;
                    for (const engine::lotcache::LotCellPart& cp : grown.cellParts) {
                        if (cp.flat && !threeTier) continue;
                        cellsOf[{cp.cx, cp.cz, cp.flat}].push_back(cp);
                    }
                    auto residency = std::make_shared<engine::Residency>();
                    std::shared_ptr<const engine::bundle::Bundle> bundle = grown.bundle;
                    const double cell = renderCell > 0 ? renderCell : 250.0;
                    for (auto& [key, parts] : cellsOf) {
                        const auto [cx, cz, flat] = key;
                        engine::Residency::Item it;
                        it.client = flat ? "building facades" : "buildings";
                        const double x = (cx + 0.5) * cell, z = (cz + 0.5) * cell;
                        it.center = Vec3(x, entityGround ? entityGround(x, z) : 0.0, z);
                        it.radius = cell * 0.72;   // the cell's half-diagonal
                        // A cell of margin: loaded before it is drawn, in ordinary movement.
                        const double reach = flat ? facadeDistance : detailDistance;
                        it.dueWithin = reach;      // drawn inside here (a facade from the detail ring out): the proxy showing there is a pop
                        it.drawnFrom = flat ? detailDistance : 0.0;
                        it.loadWithin = reach + cell;
                        it.dropBeyond = reach + cell * 1.5;
                        if (flat) it.dropWithin = std::max(0.0, detailDistance - cell);   // not drawn inside the detail ring
                        auto ents = std::make_shared<std::vector<Entity>>();
                        const double minD = flat ? detailDistance : 0.0, maxD = flat ? facadeDistance : detailDistance;
                        const bool scale = flat ? false : !threeTier;
                        // Two-phase (residency.h): read + drape + UVs + the GPU vertex conversion on a
                        // worker; the upload copy and the entities on the render thread.
                        struct Chunk { std::size_t slot; PreparedMesh mesh; Vec3 centroid; };
                        struct Prepared { std::vector<Chunk> chunks; std::vector<PreparedMesh> farShadows; };
                        it.prepare = [parts, bundle, prepareChunk, beaconCentroid, assetsP, outsideOutlines]() -> std::shared_ptr<void> {
                            auto out = std::make_shared<Prepared>();
                            for (const engine::lotcache::LotCellPart& cp : parts) {
                                RenderMesh chunk;
                                if (!engine::lotcache::readLotPart(*bundle, cp.section, chunk)) continue;
                                const std::size_t slot = static_cast<std::size_t>(cp.part);
                                const bool beacon = static_cast<PartId>(cp.part) == PartId::Beacon || static_cast<PartId>(cp.part) == PartId::BeaconGlow ||
                                                    static_cast<PartId>(cp.part) == PartId::BeaconHaze;
                                if (beacon) {
                                    for (RenderMesh& sub : chunkMeshByCell(chunk, kBeaconChunk)) {
                                        prepareChunk(slot, sub);
                                        if (sub.vertices.empty()) continue;
                                        const Vec3 c = beaconCentroid(slot, sub);
                                        out->chunks.push_back({slot, assetsP->prepareMesh(std::move(sub)), c});
                                    }
                                    continue;
                                }
                                prepareChunk(slot, chunk);
                                if (chunk.vertices.empty()) continue;
                                if (RenderMesh rest = outsideOutlines(slot, chunk); !rest.indices.empty())
                                    out->farShadows.push_back(assetsP->prepareMesh(std::move(rest)));
                                out->chunks.push_back({slot, assetsP->prepareMesh(std::move(chunk)), Vec3(0, 0, 0)});
                            }
                            return out;
                        };
                        const std::pair<int, int> coverKey{cx, cz};
                        it.commit = [commitChunk, commitFarShadow, assetsP, ents, minD, maxD, scale, setCover, coverKey](std::shared_ptr<void> payload) -> std::size_t {
                            auto* p = static_cast<Prepared*>(payload.get());
                            if (!p) return 0;
                            setCover(coverKey, +1);
                            std::size_t bytes = 0;
                            for (Chunk& c : p->chunks) {
                                bytes += c.mesh.vertexCount * 56 + c.mesh.indexCount * 4;
                                const Entity e = commitChunk(c.slot, assetsP->acquirePrepared(std::move(c.mesh)), c.centroid, minD, maxD, scale);
                                if (e.valid()) ents->push_back(e);
                            }
                            for (PreparedMesh& rest : p->farShadows) {
                                bytes += rest.vertexCount * 56 + rest.indexCount * 4;
                                ents->push_back(commitFarShadow(assetsP->acquirePrepared(std::move(rest)), minD, maxD));
                            }
                            return bytes;
                        };
                        World* wp = &world;
                        AssetManager* ap = &assets;
                        it.unload = [ents, wp, ap, setCover, coverKey]() {
                            setCover(coverKey, -1);
                            for (Entity e : *ents) {
                                if (!wp->alive(e)) continue;
                                if (const Renderable* r = wp->get<Renderable>(e)) ap->releaseMesh(r->mesh);
                                wp->destroy(e);
                            }
                            ents->clear();
                        };
                        residency->add(std::move(it));
                    }
                    // The first frame is complete: load what the spawn point sees, unbudgeted.
                    Vec3 spawnAt(0, 0, 0);
                    {
                        engine::Vec2 sp;
                        if (authoredSpawnXZ(root, sp)) spawnAt = Vec3(sp.x, entityGround ? entityGround(sp.x, sp.y) : 0.0, sp.y);
                    }
                    residency->update(spawnAt, 0.0);
                    std::size_t resident = 0, bytes = 0;
                    for (const auto& kv : residency->stats()) { resident += kv.second.resident; bytes += kv.second.bytes; }
                    LOG_INFO << "[lots] " << grown.cellParts.size() << " cell parts in " << residency->size()
                             << " streamed cells; " << resident << " resident at the spawn (" << bytes / 1048576 << " MB)";
                    Entity re = world.create();
                    world.add<engine::ResidencyService>(re, engine::ResidencyService{residency});
                } else if (!grown.cellParts.empty() && grown.bundle) {
                    // Parts already split per render cell in the bundle (ADR-0084 B): one section → one
                    // Renderable, unpacked one chunk at a time; nothing is chunked at load.
                    std::size_t spawned = 0;
                    for (const engine::lotcache::LotCellPart& cp : grown.cellParts) {
                        if (cp.flat && !threeTier) continue;   // the LOD1 tier is drawn only in three-tier mode
                        RenderMesh chunk;
                        if (!engine::lotcache::readLotPart(*grown.bundle, cp.section, chunk)) { LOG_WARN << "[lots] " << cp.section << ": unreadable, skipped"; continue; }
                        if (static_cast<PartId>(cp.part) == PartId::Beacon || static_cast<PartId>(cp.part) == PartId::BeaconGlow ||
                            static_cast<PartId>(cp.part) == PartId::BeaconHaze) {
                            // The bundle cut beacons per render cell; re-cut them fine so each roof flashes alone.
                            for (RenderMesh& sub : chunkMeshByCell(chunk, kBeaconChunk)) {
                                if (cp.flat) spawnChunk(static_cast<std::size_t>(cp.part), sub, detailDistance, facadeDistance, false);
                                else spawnChunk(static_cast<std::size_t>(cp.part), sub, 0.0, detailDistance, !threeTier);
                            }
                            ++spawned;
                            continue;
                        }
                        if (cp.flat) spawnChunk(static_cast<std::size_t>(cp.part), chunk, detailDistance, facadeDistance, false);
                        else spawnChunk(static_cast<std::size_t>(cp.part), chunk, 0.0, detailDistance, !threeTier);
                        ++spawned;
                    }
                    LOG_INFO << "[lots] " << spawned << " cell parts instantiated from the bundle";
                } else {
                    spawnPartChunks(lotParts, 0.0, detailDistance, !threeTier);
                    if (threeTier) spawnPartChunks(grown.flatParts, detailDistance, facadeDistance, false);
                }
            }
            lotStage("part chunks");
            // HLOD PROXIES (P1.2): one mass-box mesh per render cell, baked
            // from the lots' oriented boxes in their own colours — a distant
            // chunk becomes a handful of boxes, visually the same silhouette
            // for a fraction of the triangles. Drawn only PAST detailDistance.
            if (cs.value("detailDistance", 700.0) > 0) {
                const double cell = cs.value("renderCell", 250.0);
                const auto [detail, facade] = buildingTiers(cs);
                const double dd = std::max(detail, facade);
                // Two proxy meshes per cell: MASONRY (matte, the wall colour) and GLASS
                // (a curtain-wall tower's proxy is metallic like its facade — a matte box in
                // the wall colour its facade never shows read as a pale slab by day and
                // night beside the mirror-dark real towers; Glenn's skyline shot).
                std::map<std::tuple<int, int, int>, RenderMesh> proxies;
                std::map<std::pair<int, int>, RenderMesh> casting;   // what casts for each square in the widest shadow map
                const char* shapes = std::getenv("RT_FAR_SHAPES");   // (RT_FAR_SHAPES=0: the plain boxes, the A/B)
                const bool plainBoxes = shapes && shapes[0] == '0';
                if (std::getenv("RT_FAR_COUNT")) {
                    constexpr double kTexel = 0.5;   // metres (docs/far-buildings-plan.md)
                    const engine::FarCityCount c = engine::countFarCity(grown.lots, kTexel);
                    LOG_INFO << "[lots] far city: " << c.buildings << " buildings, " << c.distinct << " distinct | triangles " << c.triangles
                             << " (boxes " << c.boxTriangles << "), most " << c.mostTriangles << " in " << c.mostRecipe << " | texels at "
                             << kTexel << " m: " << c.texels / 1e6 << " M, distinct " << c.distinctTexels / 1e6 << " M";
                }
                // PICTURES OF THE NEAR BUILDINGS on those outlines (ADR-0801), where the level asks for them: `farPictures`
                // metres a texel. RT_FAR_PICTURES=0: the plain colours, the A/B.
                const char* picturesEnv = std::getenv("RT_FAR_PICTURES");
                const double farTexel = plainBoxes || (picturesEnv && picturesEnv[0] == '0') ? 0.0 : cs.value("farPictures", 0.0);
                std::map<std::pair<int, int>, std::vector<engine::FarLot>> pictured;
                for (const engine::LotBuilding& lb : grown.lots) {
                    if (!hasOutline(lb)) continue;
                    const bool curtain = !lb.units.empty() && lb.units.front().params.curtainWall;
                    // Value-match the detail look (device: pop at the swap):
                    // real facades read darker than their wall colour because
                    // of the window grid, and every roof deck is near-charcoal
                    // — sides bake that window duty cycle in, the cap takes
                    // the roof material's tone.
                    // The distant tier's foundation reach: min ground along
                    // the plan perimeter (the same carved+dilated sampler
                    // placement uses), bedded in — so the far building can't
                    // hover where its LOD0 twin stands on concrete.
                    Real boxBottom = std::numeric_limits<Real>::quiet_NaN();
                    if (entityGround && lb.plan.size() >= 3) {
                        double lo = 1e30;
                        for (std::size_t pi = 0; pi < lb.plan.size(); ++pi) {
                            const engine::Vec2& a2 = lb.plan[pi];
                            const engine::Vec2& b2 =
                                lb.plan[(pi + 1) % lb.plan.size()];
                            lo = std::min(lo, entityGround(a2.x, a2.y));
                            const engine::Vec2 m2 = (a2 + b2) * 0.5;
                            lo = std::min(lo, entityGround(m2.x, m2.y));
                        }
                        boxBottom = static_cast<Real>(lo - 0.5);
                    }
                    // Glass carries the pane colour; masonry the wall colour, a touch darker
                    // than the day match so the far blocks do not float pale at night.
                    const Vec3 sideCol = curtain ? Vec3(0.10, 0.14, 0.18) : lb.color * 0.74;
                    // by its real outline (ADR-0800); the plain box only for a lot with no grown building in it
                    const int cx = (int)std::floor(lb.site.x / cell), cz = (int)std::floor(lb.site.y / cell);
                    if (outlinesCast(cs)) {
                        RenderMesh& m = casting[{cx, cz}];
                        if (!engine::appendLotShape(m, m, lb, boxBottom, engine::FacadeDetail::Shadow))
                            engine::appendLotMassBox(m, lb, sideCol, sideCol, boxBottom);
                    }
                    if (farTexel > 0 && !lb.units.empty()) { pictured[{cx, cz}].push_back({&lb, boxBottom}); continue; }
                    if (plainBoxes || !engine::appendLotShape(proxies[{cx, cz, 0}], proxies[{cx, cz, 1}], lb, boxBottom))
                        engine::appendLotMassBox(proxies[{cx, cz, curtain ? 1 : 0}], lb, sideCol, Vec3(0.20, 0.20, 0.22), boxBottom);
                }
                // The distant tier's NIGHT: a baked lit-window emissive map — one window
                // per bay and storey (the mass box's UVs are in those cells), a third of
                // them lit in the same tints the real panes wear — under a NightGlow tag,
                // so past detailDistance a tower still shows its windows after dusk instead
                // of going grey while its beacons flash (Glenn's skyline shot, 2026-09-14).
                // Mipmapping averages the grid to a soft glow at a kilometre, which is what
                // the real chunk collapses to as well.
                const TextureHandle litWindows = bakeLitWindowMap(renderer, engine::kMassBoxTile * 8, 4242u);
                // One square's stand-in: past the facade ring -- or anywhere, while the cell's tiers are still streaming (CellCover)
                const auto spawnFar = [&](const std::pair<int, int>& ck, const RenderMesh& mesh, const RenderMaterial& material, engine::NightGlow glow) {
                    const bool streamed = grown.bundle && !grown.cellParts.empty() && !(std::getenv("RT_STREAM_BUILDINGS") && std::getenv("RT_STREAM_BUILDINGS")[0] == '0');
                    Renderable r;
                    r.renderLayer = engine::LayerBuildings;
                    // structure: they stand still, so the draw index files them in its cells (ADR-0626; unclassed, all
                    // 458 at the tower view were on its short list, visited every frame wherever they stood)
                    r.drawClass = engine::DrawClass::Structure;
                    r.material = material;
                    cellCover->farFrom = dd;
                    r.minDistance = !streamed || noStandIn || cellCover->resident[ck] > 0 ? dd : 0.0;
                    r.lodCell = cell;   // swaps with the cell's facades (render_system lockstep)
                    r.mesh = assets.acquireMesh(mesh, "");
                    glow.dayAlbedo = material.albedo;
                    Entity e = world.create();
                    Transform t;
                    world.add<Transform>(e, t);
                    world.add<PrevTransform>(e, PrevTransform{t});
                    world.add<Renderable>(e, r);
                    world.add<engine::NightGlow>(e, glow);
                    if (streamed) cellCover->proxies[ck].push_back(e);
                };
                // ...and a square's outline as the far half of its buildings' shadows: cast in the widest map, drawn nowhere
                for (const auto& [key, mesh] : casting) {
                    if (mesh.indices.empty()) continue;
                    Renderable r;
                    r.renderLayer = engine::LayerBuildings;
                    r.drawClass = engine::DrawClass::Structure;
                    r.material = farShadowMaterial();
                    r.drawDistance = dd;
                    r.lodCell = cell;
                    r.mesh = assets.acquireMesh(mesh, "");
                    const Entity e = world.create();
                    world.add<Transform>(e, Transform{});
                    world.add<PrevTransform>(e, PrevTransform{});
                    world.add<Renderable>(e, r);
                }
                for (auto& [key, pmesh] : proxies) {
                    if (pmesh.vertices.empty()) continue;
                    const bool glass = std::get<2>(key) == 1;
                    RenderMaterial m;
                    m.albedo = Vec3(1, 1, 1);   // colour rides the verts
                    // Glass proxies are MATTE and dark, not metallic: a metallic box mirrors
                    // the sky — pale by day, and pale at night under the six-fold exposure,
                    // whatever its albedo — where the real tower's panes break the sky up
                    // and read dark. (Measured: a red-painted metallic proxy still drew white.)
                    m.roughness = glass ? 0.8f : 0.9f;
                    m.metallic = 0.0f;
                    m.emissiveMap = litWindows;
                    // 0.4, not the panes' 1.3: mipmapping has already averaged the grid to a
                    // third, and at the night exposure a box glowing evenly at 1.3 read as a
                    // pale slab — the far city should be a soft, tinted glow, not lit boxes.
                    engine::NightGlow ng;
                    // (it WAS 1.0 despite the note above: the far city drew as grey-white slabs at night --
                    // Glenn: "LOD buildings are just white". Warm, and a sixth of that)
                    ng.fullEmission = Vec3(1.0, 0.82, 0.58) * 0.16;
                    ng.nightAlbedo = 0.08f;   // the body goes dark with dusk; the window glow carries it
                    ng.nits = engine::lightGlowNits("far_city");
                    spawnFar({std::get<0>(key), std::get<1>(key)}, pmesh, m, ng);
                }
                if (!pictured.empty()) {
                    const auto t0 = std::chrono::steady_clock::now();
                    std::vector<std::vector<engine::FarLot>> squares;
                    std::vector<std::pair<int, int>> keys;
                    for (auto& [key, lots] : pictured) { keys.push_back(key); squares.push_back(std::move(lots)); }
                    const std::vector<engine::FarPictures> taken = engine::takeFarPictures(squares, farTexel, roomLights());
                    std::size_t bytes = 0, held = 0, triangles = 0, charts = 0;
                    double used = 0;
                    for (std::size_t i = 0; i < taken.size(); ++i) {
                        const engine::FarPictures& f = taken[i];
                        if (f.empty()) continue;
                        const auto up = [&](const std::vector<uint8_t>& px) { return renderer.uploadTexture(f.width, f.height, 4, px.data()); };
                        RenderMaterial m;   // the near parts' own light: everything about it is in the pictures
                        m.albedo = Vec3(1, 1, 1);
                        m.roughness = 1.0f;
                        m.metallic = 1.0f;
                        m.albedoMap = up(f.colour);
                        m.metallicRoughnessMap = m.aoMap = up(f.finish);
                        m.emissiveMap = renderer.uploadTextureSharp(f.width, f.height, f.glow.data());
                        engine::NightGlow ng;   // as the near panes glow, in the picture's scale
                        ng.fullEmission = Vec3(1.0, 1.0, 1.0) * (kPaneEmission * engine::kFarGlowRange);
                        ng.nits = static_cast<float>(engine::lightGlowNits("window_pane") * engine::kFarGlowRange);
                        spawnFar(keys[i], f.mesh, m, ng);
                        const std::size_t texels = static_cast<std::size_t>(f.width) * f.height;
                        bytes += (f.colour.size() + f.finish.size()) * 4 / 3 + f.glow.size();   // (two with their smaller copies)
                        held += texels;
                        used += f.used * static_cast<double>(texels);
                        triangles += f.mesh.indices.size() / 3;
                        charts += f.charts;
                    }
                    LOG_INFO << "[lots] far pictures: " << taken.size() << " squares, " << charts << " walls and roofs, " << triangles << " triangles, "
                             << bytes / 1e6 << " MB (" << (held > 0 ? 100.0 * used / static_cast<double>(held) : 0.0) << "% used), taken in "
                             << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
                }
            }
            {
                int cells = 0, near0 = 0;
                for (const auto& [k, es] : cellCover->proxies) { ++cells; if (cellCover->resident[k] == 0) ++near0; }
                LOG_INFO << "[lots] stand-ins: " << cells << " cells' proxies follow their tiers' residency (" << near0
                         << " drawing at every distance until a tier lands)";
            }
            lotStage("hlod proxies");
            // Publish the plan (blocks + lots + collider prisms) for the
            // citysim debug overlay.
            if (!plan.blocks.empty() || !colliderPrisms.empty()) {
                engine::CityPlanDebug dbg;
                dbg.blocks = std::move(plan.blocks);
                dbg.lots = std::move(plan.lots);
                dbg.prisms = std::move(colliderPrisms);
                world.add<engine::CityPlanDebug>(world.create(), std::move(dbg));
            }
            lotStage("plan debug");
            LOG_INFO << "[lots] load tail: " << lotStages << " (" << std::chrono::duration<double>(std::chrono::steady_clock::now() - tLots0).count() << " s after the grow)";
        }
        world.add<CitySimConfig>(world.create(), cfg);
    }

    // Day/night policy (device: "the scene loads bright but everything gets
    // dark when the level starts" — the cycle was overwriting the authored
    // sun + ambient every frame). "dayNight": {"enabled": false} pins the
    // level's static lighting; {"timeOfDay": .., "dayMinutes": ..,
    // "latitude": .., "dayOfYear": ..} seeds the cycle (real minutes per
    // loop, and where/when on Earth the sun's arc is drawn for).
    if (root.contains("dayNight") && root["dayNight"].is_object()) {
        const auto& dn = root["dayNight"];
        DayNightConfig dc;
        dc.enabled = dn.value("enabled", dc.enabled);
        dc.timeOfDay = dn.value("timeOfDay", dc.timeOfDay);
        dc.dayMinutes = dn.value("dayMinutes", dc.dayMinutes);
        {   // "clock": "real" opens at the wall clock; "fixed" (default) opens
            // at timeOfDay. "utcOffsetHours" tunes the zone.
            const std::string c = dn.value("clock", std::string());
            if (c == "real") dc.clockSource = 1;
            else if (c == "fixed") dc.clockSource = 0;
            dc.utcOffsetHours = dn.value("utcOffsetHours", dc.utcOffsetHours);
        }
        dc.speed = dn.value("speed", dc.speed);   // legacy days/sec
        dc.latitude = dn.value("latitude", dc.latitude);
        dc.dayOfYear = dn.value("dayOfYear", dc.dayOfYear);
        dc.newMoonDay = dn.value("newMoonDay", dc.newMoonDay);
        dc.lightPollution = dn.value("lightPollution", dc.lightPollution);
        dc.pollutionFalloff = dn.value("pollutionFalloff", dc.pollutionFalloff);
        {
            const std::string w = dn.value("weather", std::string());
            if (w == "off") dc.weather = 0;
            else if (w == "auto") dc.weather = 1;
            else if (w == "clear") dc.weather = 2;
            else if (w == "fair") dc.weather = 3;
            else if (w == "overcast") dc.weather = 4;
            else if (w == "storm") dc.weather = 5;
        }
        if (dn.contains("climate") && dn["climate"].is_object()) {   // ADR-0340
            const auto& cj = dn["climate"];
            dc.hasClimate = true;
            auto odds = [&](const char* key, float* out) {
                if (cj.contains(key) && cj[key].is_array() && cj[key].size() == 4)
                    for (int i = 0; i < 4; ++i) out[i] = cj[key][static_cast<std::size_t>(i)].get<float>();
            };
            odds("odds", dc.climate.summer);
            odds("odds", dc.climate.winter);
            odds("summer", dc.climate.summer);
            odds("winter", dc.climate.winter);
            dc.climate.prevailingFromDeg = cj.value("prevailingFrom", dc.climate.prevailingFromDeg);
            dc.climate.windScale = cj.value("windScale", dc.climate.windScale);
            dc.climate.summerMeanC = cj.value("summerMeanC", dc.climate.summerMeanC);   // (the air's warmth, ADR-0611)
            dc.climate.winterMeanC = cj.value("winterMeanC", dc.climate.winterMeanC);
            dc.climate.dayRangeC = cj.value("dayRangeC", dc.climate.dayRangeC);
        }
        world.add<DayNightConfig>(world.create(), dc);
    }

    // STREET FURNITURE at BUILD time (device: "place the stop lights when we
    // build the city instead of during the simulation ... the simulation
    // should use it but it shouldn't be responsible for where they are").
    // Plan every signal pole + street lamp from the level's street map (the
    // one the city sim routes on: LevelRoadModel::streetMap, ADR-0425), spawn them as city
    // geometry, and publish a StreetFurniture component: the sim animates the
    // lenses and reacts to phases, but never invents a pole.
    if (root.contains("citysim") &&
        root["citysim"].value("streetFurniture", true)) {
        std::function<Real(Real, Real)> furnGround;
        // ground is the level's own sampler (the entity no longer stores one).
        // The CARVED sampler, not levelGround: furniture grounded against the
        // NATURAL field floated over road fills and sank into cuts on every
        // graded hillside — poles must stand on the same surface the road and
        // sidewalk were draped on (entityGround also carries the mesh-matching
        // leaf dilate).
        if (entityGround)
            furnGround = [g = entityGround](Real x, Real z) { return g(x, z); };
        else if (levelGround)
            furnGround = [g = levelGround](Real x, Real z) { return g(x, z); };
        const std::function<Real(Real, Real)> carvedGround = furnGround;
        // ...and on the DECK where there is one: the carved sampler sits 0.22 m
        // under the drawn asphalt (road_net.cpp, "Carve a step BELOW"), and a
        // pole planted there stood with its foot inside the sidewalk band. The
        // band rides the deck + curb, which is where a kerb pole's foot goes.
        {
            auto decks = std::make_shared<std::vector<engine::RoadDeckField>>();
            Real curb = 0, margin = 0;
            world.each<engine::RoadDeck>(
                [&](Entity, engine::RoadDeck& d) { decks->push_back(d.field); });
            world.each<engine::RoadEntity>([&](Entity, engine::RoadEntity& net) {
                curb = std::max(curb, static_cast<Real>(net.look.curb));
                margin = std::max(margin, static_cast<Real>(net.look.sidewalk) + 2.0);
            });
            if (!decks->empty() && furnGround) {
                auto base = furnGround;
                furnGround = [base, decks, curb, margin](Real x, Real z) {
                    for (const engine::RoadDeckField& f : *decks) {
                        double y;
                        if (f.heightAt(x, z, margin, &y)) return static_cast<Real>(y) + curb;
                    }
                    return base(x, z);
                };
            }
        }
        // ...and ON WHAT WAS DRAWN. Deck + curb is a rule about the sidewalk band, not the band itself: on the lanes
        // cities the sidewalk was drawn up to 0.9 m below it, and past the drawn pavement (no sidewalk there) it
        // stood street trees 0.38 m over the grass (scenery_is_planted_on_the_ground, 2026-10-14: ~450 trees). So a
        // foot stands on the drawn road's top under it -- the highest no more than a metre over the rule's answer,
        // so a street under a viaduct keeps its own pavement -- and where nothing was drawn, on the drawn terrain.
        std::shared_ptr<const engine::DrawnRoad> drawnRoads;   // (with heights: the street trees look up, below)
        if (furnGround && carvedGround) {
            auto drawn = std::make_shared<const engine::DrawnRoad>(engine::gatherDrawnRoad(world, /*withHeights=*/true));
            drawnRoads = drawn;
            if (!drawn->empty()) {
                std::function<Real(Real, Real)> terrain = cdlodDrawnGround(world);
                if (!terrain) terrain = carvedGround;
                auto rule = furnGround;
                furnGround = [rule, terrain, drawn](Real x, Real z) {
                    double top = 0;
                    if (drawn->topAt(x, z, &top, rule(x, z) + 1.0)) return static_cast<Real>(top);
                    return terrain(x, z);
                };
            }
        }
        // THE LEVEL'S ROAD MODEL (ADR-0421; #306: the street map it was planned on went): the poles one per arriving arm of
        // a lit junction (its stated control), lamps and trees along the streets' kerbs, clear of the junctions, a
        // street's planting by its stated run.
        engine::LevelRoadModel* furnitureModel = nullptr;
        world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) { if (!furnitureModel) furnitureModel = &m; });
        std::vector<engine::FurnitureCity> furnitureCities;
        if (furnitureModel)
            for (std::size_t c = 0; c < furnitureModel->cities.size(); ++c)
                if (furnitureModel->cities[c]) furnitureCities.push_back({furnitureModel->cities[c].get(), static_cast<int>(c)});
        if (!furnitureCities.empty()) {
            const bool modelFurniture = furnitureModel && furnitureModel->controlsStated();
            // THE KERB PROPS THAT ARE DATA (street_props.lua, ADR-0354): the hydrants and their kind, and the bodies
            // of what the planner places
            engine::StreetPropsSpec streetProps;
#ifdef RT_ENABLE_SCRIPTING
            {
                std::string err;
                // (a kind whose mesh() fails is left out and the others kept: still said, so it is never silently gone)
                if (!engine::loadStreetProps(levelDir, streetProps, &err) || !err.empty()) LOG_WARN << "[street] " << err;
                if (const std::string sp = resolveScriptPath("street_props.lua", levelDir); !sp.empty())
                    g_loadedScriptFiles.push_back(sp);
            }
#endif
            // THE SIGNS THAT FOLLOW FROM THE ROAD'S FACTS (ADR-0424): stop, give-way, do-not-enter and one-way signs, in
            // every city level whose road file states its controls (ADR-0698: they were drawn only where a level asked,
            // agent_lab, while the cars obeyed the controls everywhere). Placed with the furniture, after the signal
            // poles and before what gives way to them.
            const bool controlSignsWanted = modelFurniture && root.contains("citysim") && root["citysim"].is_object();
#ifdef RT_ROADS_LANES
            std::vector<CityControlSigns> controlSigns;
#endif
            engine::StreetFurniturePlan fplan =
                [&] {
                    engine::StreetFurnitureParams fp;
                    for (const engine::StreetPropKind& k : streetProps.kinds)
                        fp.kerbKinds.push_back({k.every, k.verge, k.junction, k.mainOnly, k.atBusStops, k.minPavement, k.minPavementRegional});
                    fp.controlsStated = modelFurniture;
#ifdef RT_ROADS_LANES
                    if (modelFurniture) {
                        const engine::LevelRoadModel* rm = furnitureModel;
                        fp.wideFrom = streetProps.wideFrom;
                        fp.wide = streetProps.wideTrees;
                        fp.narrow = streetProps.narrowTrees;
                        fp.streetRun = [rm](int city, int street) -> uint64_t {
                            engine::LevelRoadModel::Place s;
                            s.city = city;
                            s.street = street;
                            return rm->runKey(s);
                        };
                    }
#endif
                    world.each<engine::RoadEntity>(
                        [&](Entity, engine::RoadEntity& net) {
                            fp.sidewalkWidth = std::max(
                                fp.sidewalkWidth,
                                static_cast<Real>(net.look.sidewalk));
                        });
                    // The asphalt that was actually drawn, not a width on a graph edge:
                    // whichever builder paved this city published a deck, and it is the
                    // only thing that cannot be wrong about where the road is.
                    world.each<engine::RoadDeck>([&](Entity, engine::RoadDeck& d) {
                        if (!fp.deck && !d.field.spines.empty()) fp.deck = &d.field;
                    });
                    // ...and the kerb line round all of it, junction corners included (a lane city's)
                    world.each<engine::RoadBandDebug>([&](Entity, engine::RoadBandDebug& b) {
                        if (!fp.kerbLoops && !b.loops.empty()) fp.kerbLoops = &b.loops;
                    });
                    fp.kerbLife = !std::getenv("RT_NO_KERB_LIFE");   // A/B: lamps and signals only
                    // EACH STREET ITS OWN PLANTING (RT_ONE_PLANTING=1: the three broadleaves everywhere, as before): its
                    // character from the lots round it (district, height), its ground (the hills are where the money
                    // lives; low ground by the sea gets palms), and how far it is from its town's centre (the old core
                    // against the new estates at the edge)
                    std::vector<engine::Vec2> hubAt;
                    if (root.contains("citysim") && root["citysim"].contains("districts") && root["citysim"]["districts"].contains("hubs"))
                        for (const auto& hb : root["citysim"]["districts"]["hubs"])
                            if (hb.contains("at") && hb["at"].size() >= 2) hubAt.push_back(engine::Vec2(hb["at"][0].get<double>(), hb["at"][1].get<double>()));
                    if (!charCells->empty() && !std::getenv("RT_ONE_PLANTING")) {
                        auto cells = charCells;
                        auto ground = furnGround;
                        // (procgen/noise.h's value noise over the planting's frozen lattice, hash.h)
                        auto noise = [](double x, double z, double cell, uint32_t salt) {
                            return latticeValueNoise(x / cell, z / cell, [salt](int64_t i, int64_t j) {
                                return frozenPlantingLattice(i, j, salt);
                            });
                        };
                        // the island's height bands (its ground cover's): a street above the upland line is a hill
                        // town's, more mountain the nearer the mountain line; a level without bands has no high ground
                        double uplandH = 1e30, mountainH = 1e30;
                        if (root.contains("terrain") && root["terrain"].contains("groundCover") && root["terrain"]["groundCover"].is_object()) {
                            const nlohmann::json& gc = root["terrain"]["groundCover"];
                            const double sea = root["terrain"].value("seaLevel", 0.0);
                            uplandH = sea + gc.value("uplandHeight", 1e30);
                            mountainH = sea + gc.value("mountainHeight", 1e30);
                        }
                        fp.character = [cells, ground, hubAt, noise, uplandH, mountainH](engine::Vec2 at) {
                            engine::StreetCharacter c;
                            const long long cx = static_cast<long long>(std::floor(at.x / 80.0)), cz = static_cast<long long>(std::floor(at.y / 80.0));
                            int votes[5] = {0, 0, 0, 0, 0}, n = 0;
                            double storeys = 0;
                            for (long long dz = -1; dz <= 1; ++dz)
                                for (long long dx = -1; dx <= 1; ++dx) {
                                    auto it = cells->find(((cx + dx) << 32) ^ ((cz + dz) & 0xffffffffLL));
                                    if (it == cells->end()) continue;
                                    for (int k = 0; k < 5; ++k) votes[k] += it->second.votes[k];
                                    storeys += it->second.storeys;
                                    n += it->second.n;
                                }
                            const double h = ground ? static_cast<double>(ground(at.x, at.y)) : 20.0;
                            double dHub = 1e9;
                            for (const engine::Vec2& hb : hubAt) dHub = std::min(dHub, static_cast<double>((hb - at).length()));
                            c.coastal = h < 5.0;
                            if (h > uplandH) c.highland = std::clamp(0.25 + 0.75 * (h - uplandH) / std::max(1.0, mountainH - uplandH), 0.0, 1.0);
                            c.wealth = std::clamp(0.38 + 0.4 * smoothstep(8.0, 70.0, h) + 0.7 * (noise(at.x, at.y, 650.0, 17u) - 0.5), 0.0, 1.0);
                            c.age = std::clamp(1.0 - smoothstep(250.0, 1900.0, dHub) + 0.4 * (noise(at.x, at.y, 500.0, 91u) - 0.5), 0.0, 1.0);
                            if (n == 0) { c.kind = engine::StreetCharacter::Rural; return c; }
                            const double avg = storeys / n;
                            int best = 2;
                            for (int k = 0; k < 5; ++k) if (votes[k] > votes[best]) best = k;
                            if (avg >= 7.0 || (best == 0 && avg >= 4.0)) c.kind = engine::StreetCharacter::Downtown;
                            else if (best == 1) c.kind = engine::StreetCharacter::Commercial;
                            else if (best == 3) c.kind = engine::StreetCharacter::OldTown;
                            else if (best == 4) c.kind = engine::StreetCharacter::Industrial;
                            else c.kind = engine::StreetCharacter::Residential;
                            return c;
                        };
                    }
                    engine::StreetFurniturePlan planned = engine::planStreetFurniture(furnitureCities, furnGround, fp);
                    // A STREET TREE GROWS CLEAR OF WHAT IS DRAWN OVER IT (Glenn, 2026-10-15: "a tree going through the
                    // elevated train deck"): the planter keeps a trunk off the carriageway, but a 15 m palm on the
                    // sidewalk under a track or a viaduct grew up through the deck. A pit with anything drawn over its
                    // canopy (0.3 of the tree's height round the trunk, half a metre over the pavement to its top)
                    // stays empty.
                    if (drawnRoads && !drawnRoads->empty()) {
                        const std::size_t before = planned.trees.size();
                        planned.trees.erase(std::remove_if(planned.trees.begin(), planned.trees.end(), [&](const engine::StreetTree& st) {
                            const double h = streetTreeHeight(st.species) * st.scale;
                            return drawnRoads->blocksTree(st.base.x, st.base.z, st.base.y, h, 0.3 * h);
                        }), planned.trees.end());
                        if (planned.trees.size() != before)
                            LOG_INFO << "[furniture] " << (before - planned.trees.size()) << " street trees left out under decks and tracks";
                    }
#ifdef RT_ROADS_LANES
                    // the control signs: off the drawn asphalt (the deck, and the kerb line round the junctions' corners),
                    // clear of the signal poles; then the lamps, trees and kerb props in their room give way
                    if (controlSignsWanted) {
                        const engine::RoadDeckField* deck = fp.deck;
                        std::shared_ptr<const engine::KerbLine> kerb;
                        if (fp.kerbLoops) kerb = std::make_shared<const engine::KerbLine>(fp.kerbLoops);
                        const std::function<Real(const Vec2&)> depth = [deck, kerb](const Vec2& p) -> Real {
                            Real d = deck ? static_cast<Real>(deck->depthInside(p.x, p.y)) : Real(0);
                            if (kerb) d = std::max(d, kerb->depth(p));
                            return d;
                        };
                        std::vector<Vec2> standing;
                        for (const engine::SignalSpot& s : planned.signals) standing.push_back(Vec2(s.base.x, s.base.z));
                        controlSigns = planControlSignsOf(furnitureModel, depth, standing);
                        clearRoomForSigns(planned, controlSigns);
                    }
#endif
                    // A DRIVEWAY'S ENTRANCE IS KEPT CLEAR (ADR-0731): no street tree, lamp or kerb prop where a car
                    // crosses the kerb into a house's driveway
                    if (furnitureModel)
                        if (const std::shared_ptr<engine::RoadModel> built = furnitureModel->builtCity(); built && !built->driveways.empty()) {
                            const auto inEntrance = [&](const Vec3& p) {
                                for (const engine::ModelDriveway& dw : built->driveways) {
                                    const Vec2 out = dw.toStreet(), side(-out.y, out.x);
                                    const Vec2 rel = Vec2(p.x, p.z) - dw.mouth;
                                    const Real across = std::fabs(dot(rel, side)), ahead = dot(rel, out);
                                    if (across < dw.width * 0.5 + 1.5 && ahead > -1.0 && ahead < 9.0) return true;
                                }
                                return false;
                            };
                            const std::size_t trees = planned.trees.size(), props = planned.props.size();
                            planned.trees.erase(std::remove_if(planned.trees.begin(), planned.trees.end(),
                                                               [&](const engine::StreetTree& t) { return inEntrance(t.base); }),
                                                planned.trees.end());
                            planned.props.erase(std::remove_if(planned.props.begin(), planned.props.end(),
                                                               [&](const engine::KerbProp& k) { return inEntrance(k.base); }),
                                                planned.props.end());
                            std::size_t lamps = 0;
                            for (std::size_t i = planned.lampBases.size(); i-- > 0;)
                                if (inEntrance(planned.lampBases[i])) {
                                    planned.lampBases.erase(planned.lampBases.begin() + static_cast<std::ptrdiff_t>(i));
                                    if (i < planned.lampHeads.size()) planned.lampHeads.erase(planned.lampHeads.begin() + static_cast<std::ptrdiff_t>(i));
                                    if (i < planned.lampStreets.size()) planned.lampStreets.erase(planned.lampStreets.begin() + static_cast<std::ptrdiff_t>(i));
                                    ++lamps;
                                }
                            LOG_INFO << "[furniture] driveway entrances kept clear: " << (trees - planned.trees.size()) << " street trees, "
                                     << lamps << " lamps, " << (props - planned.props.size()) << " kerb props not planted";
                        }
                    return planned;
                }();
            if (!fplan.unpoledApproaches.empty()) {
                std::string at;
                for (std::size_t i = 0; i < fplan.unpoledApproaches.size() && i < 12; ++i)
                    at += " (" + std::to_string(static_cast<int>(fplan.unpoledApproaches[i].x)) + "," +
                          std::to_string(static_cast<int>(fplan.unpoledApproaches[i].y)) + ")";
                LOG_WARN << "[furniture] " << fplan.unpoledApproaches.size()
                         << " signalled approaches have no pole (both corners in asphalt):" << at;
            }
            const double kerbDist = root.contains("citysim") ? root["citysim"].value("kerbLifeDistance", 450.0) : 450.0;   // (700 m: +4.6 M triangles downtown, ~1 ms)
            // THE STREET TREES' MODELS (Glenn, 2026-12-22: the trees "generated before the lsystem ... We should remove them
            // and use younger trees built with the lsystem"; ADR-0780): each kind some street planted, two seeds of its
            // recipe at the age street_props.lua gives (`street_trees.models`), at their levels, banded out to the kerb's
            // draw distance and kept in the tree cache
            constexpr int kVariants = 2;
            const int kKinds = static_cast<int>(engine::StreetSpecies::Count);
            const std::size_t modelCount = static_cast<std::size_t>(kKinds * kVariants);
            std::vector<char> used(static_cast<std::size_t>(kKinds), 0);
            for (const engine::StreetTree& st : fplan.trees) used[static_cast<std::size_t>(st.species) % used.size()] = 1;
            std::vector<std::vector<RecipeTreePart>> recipeKits(modelCount);
            std::vector<double> recipeTall(modelCount, 0.0);
            std::vector<engine::TreeReach> reaches(modelCount);   // how far each model grows, every way
#ifdef RT_ENABLE_SCRIPTING
            engine::StreetPropsSpec treeSpec;
            engine::loadStreetProps(levelDir, treeSpec);   // (what is wrong with it is said where the kerbs are planned)
            for (int kd = 0; kd < kKinds; ++kd) {
                if (!used[static_cast<std::size_t>(kd)]) continue;
                const engine::StreetSpecies ss = static_cast<engine::StreetSpecies>(kd);
                const std::string kind = engine::streetSpeciesName(ss);
                const std::map<engine::StreetSpecies, engine::CityTreeModel>::const_iterator given = treeSpec.treeModels.find(ss);
                const engine::CityTreeModel model = given != treeSpec.treeModels.end() ? given->second : engine::CityTreeModel{kind, ""};
                std::vector<uint32_t> seeds;
                for (int vr = 0; vr < kVariants; ++vr) seeds.push_back(0x57EE7u + static_cast<uint32_t>(kd) * 7919u + static_cast<uint32_t>(vr) * 104729u);
                bool hit = false;
                const std::vector<CityRecipeKit> rk = cityRecipeKits(model.recipe, model.age, seeds, "streetTree:recipe:" + kind, kerbDist,
                                                                     renderer, assets, &hit);
                if (rk.empty()) {
                    LOG_WARN << "[furniture] no tree recipe '" << model.recipe << "' for street kind " << kind << ": its pits stand empty";
                    continue;
                }
                for (int vr = 0; vr < kVariants; ++vr) {
                    const std::size_t ki = static_cast<std::size_t>(kd * kVariants + vr);
                    recipeKits[ki] = rk[static_cast<std::size_t>(vr)].parts;
                    recipeTall[ki] = rk[static_cast<std::size_t>(vr)].height;
                    reaches[ki] = rk[static_cast<std::size_t>(vr)].reach;
                }
                LOG_INFO << "[furniture] street " << kind << ": the " << model.recipe << " recipe"
                         << (model.age.empty() ? "" : " (" + model.age + ")") << (hit ? ", from the tree cache" : ", grown");
            }
#endif
            // (a kind with no model is not planted: no pit, no trunk to walk into)
            fplan.trees.erase(std::remove_if(fplan.trees.begin(), fplan.trees.end(), [&](const engine::StreetTree& st) {
                return recipeKits[static_cast<std::size_t>(static_cast<int>(st.species) % kKinds * kVariants)].empty();
            }), fplan.trees.end());
            for (engine::StreetTree& st : fplan.trees) {
                st.yaw = std::fmod(st.base.x * 1.7 + st.base.z * 2.3, 6.2831853);
                if (st.yaw < 0) st.yaw += 6.2831853;
            }
            // FITTED BESIDE THE BUILDINGS (tree_room.h, ADR-0779, #442): no branch through a wall into a room
            world.each<engine::CityBuildings>([&](Entity, engine::CityBuildings& cb) {
                engine::TreeRoom room(cb.records);
                std::size_t touched = 0, smaller = 0, other = 0, out = 0;
                std::vector<engine::StreetTree> kept;
                std::vector<std::size_t> narrow;   // the models this town grows, narrowest first
                for (std::size_t ki = 0; ki < reaches.size(); ++ki)
                    if (!reaches[ki].bands.empty()) narrow.push_back(ki);
                std::sort(narrow.begin(), narrow.end(), [&](std::size_t a, std::size_t b) { return reaches[a].widest() < reaches[b].widest(); });
                for (engine::StreetTree st : fplan.trees) {
                    const std::size_t ki = static_cast<std::size_t>(static_cast<int>(st.species) % kKinds * kVariants + static_cast<int>(st.variety % kVariants));
                    st.scale = engine::sizeForCrown(reaches[ki], st.scale, st.crown, st.yaw / 6.2831853);
                    engine::TreeFit f = room.fit(reaches[ki], st.base, st.yaw, st.scale);
                    touched += f.touched;
                    if (!f.fits) {   // no room for its kind at any size: a narrower one
                        for (const std::size_t n : narrow) {
                            if (reaches[n].widest() >= reaches[ki].widest()) break;
                            f = room.fit(reaches[n], st.base, st.yaw, engine::sizeForCrown(reaches[n], 1.0, st.crown, 0.5));
                            if (!f.fits) continue;
                            st.species = static_cast<engine::StreetSpecies>(static_cast<int>(n) / kVariants);
                            st.variety = static_cast<uint32_t>(static_cast<int>(n) % kVariants);
                            break;
                        }
                        if (!f.fits) { ++out; continue; }
                        ++other;
                    } else {
                        smaller += f.scale < st.scale - 1e-6;
                    }
                    st.yaw = f.yaw;
                    st.scale = f.scale;
                    kept.push_back(st);
                }
                LOG_INFO << "[furniture] street trees that grew into a building: " << touched << " of " << fplan.trees.size() << " ("
                         << touched - smaller - other - out << " turned, " << smaller << " planted smaller, " << other << " of a narrower kind, " << out
                         << " left out)";
                fplan.trees = std::move(kept);
            });
            engine::StreetFurniture sf;
            sf.lampHeads = fplan.lampHeads;
            for (const engine::StreetTree& st : fplan.trees) sf.streetTrees.push_back(st.base);
            // ONE POLE PER APPROACH: a signalled link whose pole would stand within 2.5 m of one already placed,
            // facing the same way (two links on one approach), shares that pole -- it planted its own a metre or
            // two off, two heads staggered over each other (Glenn: "the stoplights are doubled up"; 9 on the
            // island). Its lens then lights on the shared head; only one post is drawn.
            std::vector<char> sharedPole;
            for (const engine::SignalSpot& s : fplan.signals) {
                engine::StreetFurniture::Signal sig;
                sig.base = s.base;
                sig.face = s.face;
                // the arm attachFurniture attaches its head to, below (ADR-0456 lights it by it)
                sig.city = s.city;
                sig.junction = s.junction;
                sig.arm = s.armIndex;
                bool shared = false;
                for (const auto& o : sf.signalPoles) {
                    const Vec3 d = o.base - s.base;
                    if (d.x * d.x + d.z * d.z < 2.5 * 2.5 && o.face.x * s.face.x + o.face.z * s.face.z > 0.94) {
                        sig.base = o.base;
                        sig.face = o.face;
                        shared = true;
                        break;
                    }
                }
                sig.shared = shared;
                sf.signalPoles.push_back(sig);
                sharedPole.push_back(shared ? 1 : 0);
            }
            if (modelFurniture) attachFurniture(furnitureModel, fplan);
#ifdef RT_ROADS_LANES
            if (controlSignsWanted) {
                attachControlSigns(furnitureModel, controlSigns);
                if (const char* dumpPath = std::getenv("RT_SIGN_DUMP")) dumpControlSigns(furnitureModel, controlSigns, dumpPath);
            }
#endif
            // RT_FURNITURE_DUMP=<file>: which junctions are lit and which have poles (by id), the poles, lamps and trees --
            // what a before-and-after comparison reads (ADR-0421)
            if (const char* dumpPath = std::getenv("RT_FURNITURE_DUMP")) {
                nlohmann::json d;
                auto junctionId = [&](int c, int j) -> std::string {
                    if (!furnitureModel || c < 0 || j < 0 || static_cast<std::size_t>(c) >= furnitureModel->cities.size()) return std::string();
#ifdef RT_ROADS_LANES
                    const engine::ModelJunction* J = furnitureModel->junctionAt(c, j);
                    return J ? std::to_string(c) + ":" + J->id : std::string();
#else
                    return std::string();
#endif
                };
                d["lit_junctions"] = nlohmann::json::array();
#ifdef RT_ROADS_LANES
                for (const engine::FurnitureCity& fc : furnitureCities)
                    for (std::size_t j = 0; j < fc.model->junctions.size(); ++j)
                        if (engine::junctionLit(fc.model->junctions[j])) {
                            const Vec2 at = fc.model->junctions[j].at;
                            d["lit_junctions"].push_back({{"at", {at.x, at.y}}, {"junction", junctionId(fc.city, static_cast<int>(j))}});
                        }
#endif
                d["poles"] = nlohmann::json::array();
                for (const engine::StreetFurniture::Signal& s : sf.signalPoles)
                    d["poles"].push_back({{"at", {s.base.x, s.base.z}}, {"face", {s.face.x, s.face.z}}, {"arm", s.arm},
                                          {"shared", s.shared}, {"junction", junctionId(s.city, s.junction)}});
                d["lamps"] = fplan.lampBases.size();
                d["trees"] = fplan.trees.size();
                d["unpoled_approaches"] = fplan.unpoledApproaches.size();
                d["unarmed_approaches"] = fplan.unarmedApproaches;
                std::ofstream(dumpPath) << d.dump(1) << "\n";
            }
            {
                const double hubRadius =
                    root.contains("citysim") && root["citysim"].is_object()
                        ? root["citysim"].value("hubRadius", 220.0) : 220.0;
                engine::CityMap map{assembleCityMap(world, fplan, hubRadius)};
                std::vector<const engine::RoadDeckField*> decks;
                world.each<engine::RoadDeck>([&](Entity, engine::RoadDeck& d) { decks.push_back(&d.field); });
                if (const char* svgPath = std::getenv("RT_CITY_SVG")) {
                    const char* sel = std::getenv("RT_CITY_SVG_LAYERS");
                    engine::writeCityMapSvg(svgPath, *map.data,
                                            engine::CityMapLayers::fromList(sel ? sel : "all"), decks);
                }
                if (const char* svgPath = std::getenv("RT_FURNITURE_SVG"))
                    engine::writeCityMapSvg(svgPath, *map.data, engine::furnitureMapLayers(), decks);
                // The census itself, for the Teleport panel's place list.
                map.conflicts = std::make_shared<const std::vector<engine::SidewalkCrossing>>(
                    engine::findSidewalkRoadCrossings(*map.data, decks));
                if (!map.conflicts->empty())
                    LOG_INFO << "[citymap] " << map.conflicts->size()
                             << " sidewalk-on-asphalt places (Debug > Teleport lists them)";
                world.add<engine::CityMap>(world.create(), std::move(map));
            }

            auto groupBounds = [&](InstanceGroup& g, Real meshReach) {
                if (g.transforms.empty()) return;
                Vec3 c(0, 0, 0);
                for (const Mat4& m : g.transforms)
                    c = c + Vec3(m.m[0][3], m.m[1][3], m.m[2][3]);
                c = c / static_cast<Real>(g.transforms.size());
                Real spread = 0;
                for (const Mat4& m : g.transforms)
                    spread = std::max(spread,
                        (Vec3(m.m[0][3], m.m[1][3], m.m[2][3]) - c).length());
                g.boundsCenter = c;
                g.boundsRadius = spread + meshReach;
            };

            // Signal posts: ONE static group — the citysim bridge adopts this
            // entity (lens animation, pedestrian obstacles, physics poles).
            if (!sf.signalPoles.empty()) {
                InstanceGroup g;
                g.mesh = assets.acquireMesh(engine::trafficSignalProto(),
                                            "city:signalpost");
                g.material.albedo = Vec3(1, 1, 1);   // colour rides the verts
                g.material.roughness = 0.6f;
                for (std::size_t si = 0; si < sf.signalPoles.size(); ++si) {
                    if (sharedPole[si]) continue;   // its pole is an earlier one's
                    const auto& s = sf.signalPoles[si];
                    const Real yaw = std::atan2(s.face.x, s.face.z);
                    g.transforms.push_back(Mat4::trs(
                        s.base, Quat::fromAxisAngle(Vec3(0, 1, 0), yaw),
                        Vec3(1, 1, 1)));
                }
                groupBounds(g, 8.0);
                Entity pg = world.create();
                world.add<InstanceGroup>(pg, g);
                sf.postGroup = pg;
            }

            // Street lamps: per-cell groups so the frustum/draw-distance cull
            // works street by street, plus an emissive HEAD shell per lamp so
            // the fixture reads lit (it also feeds the night point lights —
            // see RenderSystem).
            if (!fplan.lampBases.empty()) {
                const Real cellSz = 280.0;
                std::map<std::pair<int, int>, std::vector<Mat4>> cells;
                for (const Vec3& b : fplan.lampBases)
                    cells[{(int)std::floor(b.x / cellSz),
                           (int)std::floor(b.z / cellSz)}]
                        .push_back(Mat4::translate(b.x, b.y, b.z));
                MeshHandle poleMesh =
                    assets.acquireMesh(engine::streetLamp(), "city:streetlamp");
                engine::LampParams lp;
                RenderMesh glowBox = MeshBuilder::box(
                    Vec3(lp.headSize.x + 0.05, lp.headSize.y + 0.04,
                         lp.headSize.z + 0.05));
                for (Vertex& v : glowBox.vertices)
                    v.position.y += lp.height;   // shell wraps the head
                MeshHandle glowMesh = assets.acquireMesh(glowBox, "city:lampglow");
                // The light LOD block: poles and glow shells draw to lampGlowDistance,
                // beyond which BeaconLightSystem's sprite tier carries every bulb.
                const double lampGlowDist = root.contains("citysim")
                                                ? root["citysim"].value("lampGlowDistance", 650.0)
                                                : 650.0;
                for (auto& [key, transforms] : cells) {
                    InstanceGroup g;
                    g.mesh = poleMesh;
                    g.material.albedo = Vec3(1, 1, 1);
                    g.material.roughness = 0.7f;
                    g.transforms = transforms;
                    g.drawDistance = lampGlowDist;
                    g.drawClass = engine::DrawClass::Furniture;
                    groupBounds(g, lp.height + 1.0);
                    world.add<InstanceGroup>(world.create(), g);
                    InstanceGroup glow;
                    glow.mesh = glowMesh;
                    glow.material.albedo = Vec3(0.25, 0.21, 0.12);
                    // Emission starts DARK: lamps glowed 24/7 before (WS3).
                    // The NightGlow tag hands the full emission to the
                    // day/night pass, which scales it on the shared dusk ramp.
                    glow.material.emission = Vec3(0, 0, 0);
                    glow.material.roughness = 0.4f;
                    glow.transforms = std::move(transforms);
                    glow.drawDistance = lampGlowDist;
                    glow.drawClass = engine::DrawClass::Effect;
                    groupBounds(glow, lp.height + 1.0);
                    Entity glowE = world.create();
                    world.add<InstanceGroup>(glowE, glow);
                    engine::NightGlow ng{Vec3(1.0, 0.85, 0.55) * 4.5};
                    ng.nits = engine::lightGlowNits("street_lamp_head");
                    world.add<engine::NightGlow>(glowE, ng);
                }
            }
            // STREET NAME SIGNS (Glenn, 2026-09-19: "It would be nice to have
            // in world signs for streets"). The streets' names and the junctions
            // they meet at are the level's road model's (ADR-0420: the road file
            // states them); a post at a kerb corner of every junction where two
            // named streets meet carries a blade per street, lettered into a
            // shared atlas (street_signs.h), and each blade is ATTACHED to the
            // junction arm it names. Blades merge per cell and atlas page. Where
            // a post stands keeps clear of the carriageways as drawn (`combined`).
            {
                engine::LevelRoadModel* roadModel = nullptr;
                world.each<engine::LevelRoadModel>([&](Entity, engine::LevelRoadModel& m) { if (!roadModel) roadModel = &m; });
                const std::vector<engine::SignCorner> corners = signCornersOf(roadModel);
                const engine::Font* font = engine::signFont();
                const bool wantSigns = root["citysim"].value("streetSigns", true);
                if (wantSigns && !font)
                    LOG_WARN << "[signs] no sign font (assets/fonts/Overpass-Bold.ttf): no street signs";
                if (wantSigns && font) {
                    engine::StreetSignParams sp = engine::streetSignParams();
                    world.each<engine::RoadEntity>([&](Entity, engine::RoadEntity& net) {
                        sp.sidewalkWidth = std::max(sp.sidewalkWidth, static_cast<Real>(net.look.sidewalk));
                    });
                    std::vector<Vec3> avoid;
                    for (const engine::SignalSpot& s : fplan.signals) avoid.push_back(s.base);
#ifdef RT_ROADS_LANES
                    // ...and the control signs, placed first (law and safety, ADR-0424)
                    for (const CityControlSigns& cs : controlSigns)
                        for (const engine::PlacedSign& s : cs.plan.signs) avoid.push_back(Vec3(s.at.x, 0, s.at.y));
#endif
                    std::vector<engine::SignCarriageway> carriageways;
                    for (const engine::FurnitureCity& fc : furnitureCities) {
                        const std::vector<engine::SignCarriageway> one = engine::carriagewaysOf(*fc.model);
                        carriageways.insert(carriageways.end(), one.begin(), one.end());
                    }
                    const std::vector<engine::StreetSignPost> posts =
                        engine::planStreetSigns(corners, carriageways, furnGround, sp, avoid);
                    attachSignBlades(roadModel, posts);
                    const engine::SignAtlas atlas = engine::buildSignAtlas(*font, posts, sp);
                    const engine::StreetSignMeshes sm = engine::buildStreetSignMeshes(posts, atlas, sp);
                    std::vector<TextureHandle> pages;
                    for (const engine::TextImage& pg : atlas.pages)
                        pages.push_back(renderer.uploadTexture(pg.w, pg.h, 4, pg.rgba.data()));
                    const double signDist = root["citysim"].value("streetSignDistance", 260.0);
                    int cellNo = 0;
                    for (const engine::StreetSignMeshes::Cell& c : sm.blades) {
                        if (c.mesh.vertices.empty()) continue;
                        InstanceGroup g;
                        g.mesh = assets.acquireMesh(c.mesh, "city:signblades:" + std::to_string(cellNo++));
                        g.material.albedo = Vec3(1, 1, 1);
                        g.material.roughness = 0.55f;
                        g.material.albedoMap = pages[static_cast<std::size_t>(c.page)];
                        g.material.flags |= RenderMaterial::FLAG_TWO_SIDED;
                        g.transforms.push_back(Mat4());
                        g.boundsCenter = c.centre;
                        g.boundsRadius = c.radius + 1.0;
                        g.drawDistance = signDist;
                        g.drawClass = engine::DrawClass::Furniture;
                        world.add<InstanceGroup>(world.create(), g);
                    }
                    if (!sm.posts.empty()) {
                        const Real cellSz = sp.cellSize;
                        std::map<std::pair<int, int>, std::vector<Mat4>> cells;
                        for (const Mat4& m : sm.posts)
                            cells[{(int)std::floor(m.m[0][3] / cellSz), (int)std::floor(m.m[2][3] / cellSz)}]
                                .push_back(m);
                        MeshHandle postMesh = assets.acquireMesh(sm.postMesh, "city:signpost");
                        for (auto& [key, transforms] : cells) {
                            InstanceGroup g;
                            g.mesh = postMesh;
                            g.material.albedo = Vec3(1, 1, 1);   // colour rides the verts
                            g.material.metallic = 0.4f;
                            g.material.roughness = 0.5f;
                            g.transforms = transforms;
                            g.drawDistance = signDist;
                            g.drawClass = engine::DrawClass::Furniture;
                            groupBounds(g, 4.0);
                            world.add<InstanceGroup>(world.create(), g);
                        }
                    }
                    int abbreviated = 0, condensed = 0;
                    float minCap = 1e9f;
                    for (const auto& [s, b] : atlas.blades) {
                        abbreviated += b.abbreviated ? 1 : 0;
                        condensed += b.xScale < 0.999f ? 1 : 0;
                        minCap = std::min(minCap, b.capPx);
                    }
                    LOG_INFO << "[signs] " << namedStreetCount(roadModel) << " named streets, "
                             << posts.size() << " sign posts, " << atlas.blades.size()
                             << " blades on " << atlas.pages.size() << " atlas page(s); "
                             << abbreviated << " abbreviated, " << condensed
                             << " condensed, smallest capitals " << minCap << " px";
                    // RT_STREET_DUMP=<file>: every named street (its name and centre line) and every sign post (where,
                    // and the names on its blades), as JSON -- what a before-and-after comparison of names reads
                    if (const char* dumpPath = std::getenv("RT_STREET_DUMP")) {
                        nlohmann::json d = namedStreetsJson(roadModel);
                        for (const engine::StreetSignPost& post : posts) {
                            nlohmann::json names = nlohmann::json::array();
                            for (const engine::StreetSignBlade& b : post.blades) names.push_back(b.name);
                            std::string junction;   // the model junction it signs
#ifdef RT_ROADS_LANES
                            if (const engine::ModelJunction* J = roadModel ? roadModel->junctionAt(post.city, post.junction) : nullptr)
                                junction = J->id;
#endif
                            d["posts"].push_back({{"at", {post.base.x, post.base.z}}, {"names", names},
                                                  {"city", post.city}, {"junction", junction}});
                        }
                        std::ofstream(dumpPath) << d.dump(1) << "\n";
                    }
                }
            }
#if defined(RT_ROADS_LANES) && defined(RT_ENABLE_SCRIPTING)
            // THE CONTROL SIGNS DRAWN (ADR-0424), as far off as the name signs
            if (controlSignsWanted)
                drawControlSigns(world, renderer, assets, controlSigns, furnGround, levelDir,
                                 root["citysim"].value("streetSignDistance", 260.0), groupBounds);
#endif
            // KERB LIFE (the city's next ten #3): street trees in their pits, litter bins, bike racks, news boxes --
            // instanced in 280 m cells like the lamps. The trees are the recipes' models above, a group a
            // level's part a cell.
            if (!fplan.trees.empty() || !fplan.props.empty()) {
                const Real cellSz = 280.0;
                auto cellOf = [&](const Vec3& b) { return std::make_pair((int)std::floor(b.x / cellSz), (int)std::floor(b.z / cellSz)); };
                std::map<std::pair<int, int>, std::map<int, std::vector<Mat4>>> treeCells;
                std::map<std::pair<int, int>, std::vector<Mat4>> pitCells;
                int bySpecies[16] = {0};
                for (const engine::StreetTree& st : fplan.trees) {
                    const int kd = static_cast<int>(st.species) % kKinds;
                    ++bySpecies[kd];
                    treeCells[cellOf(st.base)][kd * kVariants + static_cast<int>(st.variety % kVariants)].push_back(
                        Mat4::trs(st.base, Quat::fromAxisAngle(Vec3(0, 1, 0), st.yaw), Vec3(st.scale, st.scale, st.scale)));
                    pitCells[cellOf(st.base)].push_back(Mat4::translate(st.base.x, st.base.y, st.base.z));
                }
                for (auto& [key, byKit] : treeCells)
                    for (auto& [ki, xf] : byKit) {
                        for (const RecipeTreePart& pt : recipeKits[static_cast<std::size_t>(ki)]) {   // (a group a level part)
                            InstanceGroup g;
                            g.mesh = pt.mesh;
                            g.material = pt.mat;
                            g.transforms = xf;
                            g.drawDistance = std::min(pt.drawM, kerbDist);
                            g.minDistance = pt.minM;
                            g.drawClass = engine::DrawClass::Scenery;
                            g.renderLayer = engine::LayerFoliage;
                            groupBounds(g, recipeTall[static_cast<std::size_t>(ki)] * 1.3);
                            world.add<InstanceGroup>(world.create(), g);
                        }
                    }
                {
                    std::string mix;
                    for (int kd = 0; kd < kKinds; ++kd)
                        if (bySpecies[kd]) mix += std::string(" ") + engine::streetSpeciesName(static_cast<engine::StreetSpecies>(kd)) + " " + std::to_string(bySpecies[kd]);
                    std::string schemes;
                    for (int sc = 0; sc <= engine::StreetPlanting::Flowering; ++sc)
                        schemes += std::string(" ") + engine::plantingSchemeName(static_cast<engine::StreetPlanting::Scheme>(sc)) + " " + std::to_string(fplan.planted[sc]);
                    LOG_INFO << "[furniture] street trees by kind:" << mix << "; streets planted:" << schemes;
                    if (std::getenv("RT_PLANTING_DEBUG"))   // where to look: every 400th tree of each kind
                        for (int kd = 0; kd < kKinds; ++kd) {
                            int seen = 0;
                            for (const engine::StreetTree& st : fplan.trees)
                                if (static_cast<int>(st.species) == kd && seen++ % 400 == 0)
                                    std::fprintf(stderr, "[planting] %s at %.0f %.1f %.0f\n", engine::streetSpeciesName(st.species), st.base.x, st.base.y, st.base.z);
                        }
                }
                MeshHandle pitMesh = assets.acquireMesh(engine::treePitProto(), "city:treepit");
                for (auto& [key, transforms] : pitCells) {
                    InstanceGroup g;
                    g.mesh = pitMesh;
                    g.material.albedo = Vec3(1, 1, 1);
                    g.material.roughness = 0.9f;
                    g.transforms = std::move(transforms);
                    g.drawDistance = kerbDist * 0.6;
                    g.drawClass = engine::DrawClass::Furniture;
                    groupBounds(g, 1.0);
                    world.add<InstanceGroup>(world.create(), g);
                }
                // THE KINDS: the planner's own three, then street_props.lua's (ADR-0354). Each is drawn as a PREFAB
                // (#315, ADR-0523): a copy in the batches of the street cell it stands in (prefab_batch.h), so a bin's
                // flap swings and a bus stop's bench is a bench. What a car meets is still the box the entry gives
                // (below), streamed round the player; a piece knocked loose takes its copy out of the batch.
                const std::size_t nKinds = 3 + streetProps.kinds.size();
                std::vector<std::string> kindName = {"bin", "bike_rack", "news_boxes"};
                for (const engine::StreetPropKind& k : streetProps.kinds) kindName.push_back(k.name);
                std::vector<engine::StreetPropCollider> kindBody(nKinds);
                for (std::size_t k = 0; k < 3; ++k) {
                    auto it = streetProps.legacy.find(kindName[k]);
                    if (it != streetProps.legacy.end()) kindBody[k] = it->second;
                }
                for (std::size_t k = 3; k < nKinds; ++k) kindBody[k] = streetProps.kinds[k - 3].collider;
                std::vector<engine::Prefab> kindPrefab(nKinds);
                std::vector<std::shared_ptr<const engine::ProcModel>> kindModel(nKinds);
                const std::shared_ptr<ModelDresser> kerbDresser = std::make_shared<ModelDresser>(renderer, assets);
                for (std::size_t k = 0; k < nKinds; ++k) {
                    std::string why = "street_props.lua gives it no `prefab`";
                    if (!kindBody[k].prefab.empty() && engine::findPrefab(kindBody[k].prefab, kindPrefab[k], levelDir, &why))
                        kindModel[k] = engine::obtainModel(kindPrefab[k].model, levelDir, &why);
                    if (kindModel[k] == nullptr) {
                        LOG_WARN << "[furniture] kerb prop '" << kindName[k] << "': " << why << " (none are drawn)";
                        continue;
                    }
                    // (its body is the street's own box, below -- or, a kind that gives none (the bus shelter, ADR-0575), its
                    // model's own shapes, made bodies near the player as any batch copy's are: bodiesWithin)
                    if (kindBody[k].half.y > 0) kindPrefab[k].body = engine::Prefab::Body::None;
                    const Real reach = kerbDist * 0.5;
                    kindPrefab[k].drawDistance = kindPrefab[k].drawDistance > 0 ? std::min(kindPrefab[k].drawDistance, reach) : reach;
                }
                RenderMaterial looseMat;   // a piece knocked loose: its model as one mesh, its paint on its vertices
                looseMat.albedo = Vec3(1, 1, 1);
                looseMat.metallic = 0.2f;
                looseMat.roughness = 0.5f;
                // THE BODIES (ADR-0354): every kerb piece, tree trunk and lamp post a static shape the car meets,
                // streamed round the player with the forests' (NatureColliderSystem); the pieces with a breaking speed
                // are knocked loose
                engine::NatureColliders streetBodies;
                streetBodies.knockPush = streetProps.knockPush;
                streetBodies.knockUp = streetProps.knockUp;
                streetBodies.knockUpPerSpeed = streetProps.knockUpPerSpeed;
                std::vector<int> pieceKindOf(nKinds, -1);
                for (std::size_t k = 0; k < nKinds; ++k) {
                    if (kindModel[k] == nullptr || kindBody[k].breaksAt <= 0 || kindBody[k].half.y <= 0) continue;
                    // the loose body's mesh: the model as one mesh, re-centred on its box
                    engine::RenderMesh centred = engine::flattenModel(*kindModel[k]);
                    for (engine::Vertex& v : centred.vertices) v.position.y -= kindBody[k].half.y;
                    engine::NatureColliders::PieceKind pk;
                    pk.name = kindName[k];
                    pk.mesh = assets.acquireMesh(centred, "city:kerb:loose:" + kindName[k]);
                    pk.material = looseMat;
                    pk.breaksAt = kindBody[k].breaksAt;
                    pk.mass = kindBody[k].mass;
                    if (k >= 3) {
                        pk.spray = streetProps.kinds[k - 3].sprayEffect;
                        pk.sprayRate = streetProps.kinds[k - 3].sprayRate;
                        pk.sprayUp = streetProps.kinds[k - 3].sprayUp;
                    }
                    pieceKindOf[k] = static_cast<int>(streetBodies.pieceKinds.size());
                    streetBodies.pieceKinds.push_back(pk);
                }
                // The copies are held by the kilometre (four street cells a side). A prefab is several things to draw
                // (a news box is six parts and a far shape) where the old prop was one, and the renderer walks every
                // group several times a frame: held by the 280 m cell the island's kerb props were 4,026 groups and
                // cost a millisecond of drawing; by the kilometre they are a few hundred. Each copy is still culled
                // by its own distance.
                auto holderCell = [&](const Vec3& b) {
                    const std::pair<int, int> c = cellOf(b);
                    return std::make_pair(static_cast<int>(std::floor(c.first / 4.0)), static_cast<int>(std::floor(c.second / 4.0)));
                };
                std::map<std::pair<int, int>, Entity> cellHolder;
                std::vector<int> nProp(nKinds, 0);
                // (each prop's batch copy: its holder and number, for the seats below to name, ADR-0576)
                std::vector<std::pair<Entity, uint32_t>> propCopy(fplan.props.size(), {Entity(), engine::kNoBatchCopy});
                for (std::size_t pi = 0; pi < fplan.props.size(); ++pi) {
                    const engine::KerbProp& kp = fplan.props[pi];
                    if (kp.kind >= nKinds || kindModel[kp.kind] == nullptr) continue;
                    const std::size_t k = kp.kind;
                    // the model's +Z out to the pavement: a yaw about +Y takes +Z to (sin, cos)
                    const Real yaw = std::atan2(kp.toPavement.x, kp.toPavement.y);
                    Transform at;
                    at.position = kp.base;
                    at.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), yaw);
                    std::map<std::pair<int, int>, Entity>::iterator cell = cellHolder.find(holderCell(kp.base));
                    if (cell == cellHolder.end()) {
                        const Entity holder = world.create();
                        engine::PrefabBatches held;
                        held.dresser = kerbDresser;
                        held.bodiesWithin = 60;   // (the copies with bodies of their own: solid near the player, as a tile's)
                        world.add<engine::PrefabBatches>(holder, std::move(held));
                        cell = cellHolder.emplace(holderCell(kp.base), holder).first;
                    }
                    std::string why;
                    const uint32_t copy = engine::batchPrefab(world, cell->second, kerbDresser.get(), kindPrefab[k], at, levelDir, &why);
                    if (copy == engine::kNoBatchCopy) continue;
                    propCopy[pi] = {cell->second, copy};
                    ++nProp[k];
                    if (kindBody[k].half.y <= 0) continue;
                    // the body: a box standing where it stands, turned as it is
                    const Mat4 m = Mat4::trs(kp.base, at.orientation, Vec3(1, 1, 1));
                    engine::NatureCollider c;
                    c.centre = m.transformPoint(Vec3(0, kindBody[k].half.y, 0));
                    const Vec3 ax = m.transformPoint(Vec3(1, 0, 0)) - m.transformPoint(Vec3(0, 0, 0));
                    c.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(-ax.z, ax.x));
                    c.half = kindBody[k].half;
                    if (pieceKindOf[k] >= 0) {
                        c.piece = static_cast<int>(streetBodies.pieces.size());
                        engine::NatureColliders::Piece piece;
                        piece.kind = pieceKindOf[k];
                        piece.holder = cell->second;
                        piece.copy = copy;
                        streetBodies.pieces.push_back(piece);
                    }
                    streetBodies.add(c);
                }
                // THE SEATS AND THE TIMETABLES OF THE STOPS (ADR-0575): every seat marker of a kerb prop's model is a place
                // the city's people sit (its sit spots, as a fountain's rim; who is on it is the spot book's, ADR-0576),
                // and a stop's "timetable" marker is where the lines calling there are written
                std::vector<engine::ShopSign> posterSigns;   // (the shelters' adverts, ADR-0575)
                world.each<CitySimConfig>([&](Entity, CitySimConfig& cfg) {
                    for (std::size_t pi = 0; pi < fplan.props.size(); ++pi) {
                        const engine::KerbProp& kp = fplan.props[pi];
                        if (kp.kind >= nKinds || kindModel[kp.kind] == nullptr) continue;
                        const engine::ProcModel& pm = *kindModel[kp.kind];
                        // (the copy's seats by their markers: which of its uses sits there, ADR-0576)
                        const engine::PrefabBatches* held = propCopy[pi].second != engine::kNoBatchCopy
                                                                ? world.get<engine::PrefabBatches>(propCopy[pi].first)
                                                                : nullptr;
                        auto seatUse = [&](const std::string& marker) {
                            if (held == nullptr || propCopy[pi].second >= held->copies.size()) return -1;
                            const std::vector<engine::PrefabUse>& uses = held->copies[propCopy[pi].second].uses;
                            for (std::size_t u = 0; u < uses.size(); ++u)
                                if (uses[u].sit && uses[u].at == marker) return static_cast<int>(u);
                            return -1;
                        };
                        const Real yaw = std::atan2(kp.toPavement.x, kp.toPavement.y);
                        const Mat4 at = Mat4::trs(kp.base, Quat::fromAxisAngle(Vec3(0, 1, 0), yaw), Vec3(1, 1, 1));
                        // (a prop solid by its own shapes: its walls and posts that stand on the ground, a point every
                        // 0.8 m along each, for the walkers to step round -- not a seat, which they sit on)
                        if (kindPrefab[kp.kind].body != engine::Prefab::Body::None)
                            for (const engine::ProcCollider& c : pm.colliders) {
                                if (c.kind != engine::ProcCollider::Kind::Box || c.node != 0) continue;
                                if (c.center.y - c.halfExtent.y > 0.3 || c.halfExtent.y * 2 < 1.0) continue;
                                const Vec3 ax = c.rotation.rotate(Vec3(c.halfExtent.x, 0, 0)), az = c.rotation.rotate(Vec3(0, 0, c.halfExtent.z));
                                const bool alongX = c.halfExtent.x >= c.halfExtent.z;
                                const Vec3 axis = alongX ? ax : az;
                                const int n = std::max(1, static_cast<int>(std::ceil(axis.length() * 2 / 0.8)));
                                for (int i = 0; i <= n; ++i) {
                                    const Vec3 local = c.center + axis * (-1.0 + 2.0 * i / n);
                                    const Vec3 w = at.transformPoint(Vec3(local.x, 0, local.z));
                                    cfg.propObstacles.push_back({w.x, w.z});
                                }
                            }
                        for (const engine::ProcNode& node : pm.nodes)
                            for (const engine::ProcMarker& mk : node.markers) {
                                engine::ProcFrame f;
                                if (!pm.markerFrame(mk.name, f)) continue;
                                if (mk.role == "seat") {
                                    const Vec3 p = at.transformPoint(f.position);
                                    const Vec3 face = at.transformPoint(f.point(Vec3(0, 0, 1))) - p;
                                    const Vec2 fh(face.x, face.z);
                                    if (fh.lengthSquared() < 1e-8) continue;
                                    const Vec2 fn = fh * (1.0 / fh.length());
                                    // (the hip where the marker is in the world: the model stands on the pavement, which
                                    // is above the terrain, ADR-0576)
                                    cfg.sitSpots.push_back({p.x, p.z, fn.x, fn.y, p.y, false,
                                                            kp.kind >= 3 ? streetProps.kinds[kp.kind - 3].seatTags : std::string(),
                                                            propCopy[pi].first, propCopy[pi].second, seatUse(mk.name)});
                                } else if (mk.role == "poster") {
                                    // AN ADVERT (ADR-0575): a business of the town's kind, by the shop signs' own names
                                    // and boards, lettered across the poster facing out of its face
                                    const Vec3 c = at.transformPoint(f.position);
                                    const Vec3 n = at.transformPoint(f.point(Vec3(0, 0, 1))) - c;
                                    const uint32_t seed = engine::hashPair(static_cast<uint32_t>(std::lround(c.x * 10.0)),
                                                                           static_cast<uint32_t>(std::lround(c.z * 10.0)));
                                    engine::ShopSign sg;
                                    sg.trade = static_cast<uint8_t>(seed % static_cast<uint32_t>(std::max(1, engine::tradeCount())));
                                    sg.text = engine::shopName(sg.trade, seed);
                                    sg.centre = c;
                                    sg.n = n;
                                    sg.up = Vec3(0, 1, 0);
                                    sg.right = cross(n * -1.0, sg.up);
                                    sg.width = mk.size > 0 ? mk.size : 1.0;
                                    sg.height = 0.42;
                                    posterSigns.push_back(sg);
                                } else if (mk.name == "timetable" && !kp.lines.empty()) {
                                    CitySimConfig::StopTimetable tt;
                                    tt.at = at * f.matrix();
                                    tt.lines = kp.lines;
                                    cfg.stopTimetables.push_back(std::move(tt));
                                }
                            }
                    }
                });
                if (const engine::Font* font = engine::signFont(); font && !posterSigns.empty()) {
                    int posterCells = 100000;   // (their meshes' names past the shop signs' cells)
                    const engine::ShopSignAtlas pa = placeShopSignSet(world, renderer, assets, posterSigns, *font, nullptr, 1.1, posterCells);
                    LOG_INFO << "[signs] " << posterSigns.size() << " adverts on the bus shelters, " << pa.pages.size() << " atlas page(s)";
                }
                // the trunks and the lamp posts: they stop the car
                if (streetProps.trunkRadius > 0)
                    for (const engine::StreetTree& st : fplan.trees) {
                        engine::NatureCollider c;
                        c.capsule = true;
                        const Real r = streetProps.trunkRadius * st.scale, hh = streetProps.trunkHeight * 0.5;
                        c.half = Vec3(r, std::max(Real(0.05), hh - r), r);
                        c.centre = st.base + Vec3(0, hh, 0);
                        streetBodies.add(c);
                    }
                if (streetProps.lampRadius > 0)
                    for (const Vec3& b : fplan.lampBases) {
                        engine::NatureCollider c;
                        c.capsule = true;
                        const Real hh = streetProps.lampHeight * 0.5;
                        c.half = Vec3(streetProps.lampRadius, std::max(Real(0.05), hh - streetProps.lampRadius), streetProps.lampRadius);
                        c.centre = b + Vec3(0, hh, 0);
                        streetBodies.add(c);
                    }
                const std::size_t nBodies = streetBodies.shapes.size(), nPieces = streetBodies.pieces.size();
                // into the level's one set of streamed bodies (a forest level already has one)
                {
                    engine::NatureColliders* into = nullptr;
                    world.each<engine::NatureColliders>([&](Entity, engine::NatureColliders& nc) { if (!into) into = &nc; });
                    if (!into) {
                        world.add<engine::NatureColliders>(world.create(), std::move(streetBodies));
                    } else {
                        into->knockPush = streetBodies.knockPush;
                        into->knockUp = streetBodies.knockUp;
                        into->knockUpPerSpeed = streetBodies.knockUpPerSpeed;
                        const int pieceBase = static_cast<int>(into->pieces.size());
                        const int kindBase = static_cast<int>(into->pieceKinds.size());
                        for (const auto& pk : streetBodies.pieceKinds) into->pieceKinds.push_back(pk);
                        for (auto pc : streetBodies.pieces) { pc.kind += kindBase; into->pieces.push_back(pc); }
                        for (auto c : streetBodies.shapes) { if (c.piece >= 0) c.piece += pieceBase; into->add(c); }
                    }
                }
                {   // (what the kerb props cost to draw: the groups, which the renderer walks every frame)
                    engine::BatchCount all;
                    for (const std::pair<const std::pair<int, int>, Entity>& ch : cellHolder) {
                        const engine::BatchCount one = engine::countBatches(world, ch.second);
                        all.copies += one.copies; all.groups += one.groups; all.transforms += one.transforms;
                    }
                    LOG_INFO << "[furniture] kerb props as prefab copies: " << all.copies << " copies in " << cellHolder.size() << " holders (a kilometre each), "
                             << all.groups << " groups, " << all.transforms << " transforms";
                }
                std::string census;
                for (std::size_t k = 0; k < nKinds; ++k) census += ", " + std::to_string(nProp[k]) + " " + kindName[k];
                {   // (where to find the first of each kind, to go and look at one)
                    std::vector<char> said(nKinds, 0);
                    for (const engine::KerbProp& kp : fplan.props) {
                        if (kp.kind >= nKinds || said[kp.kind]) continue;
                        said[kp.kind] = 1;
                        char at[160];
                        std::snprintf(at, sizeof at, " (the first %s at %.1f %.1f %.1f, the pavement toward %.2f %.2f)", kindName[kp.kind].c_str(),
                              kp.base.x, kp.base.y, kp.base.z, kp.toPavement.x, kp.toPavement.y);
                        census += at;
                    }
                }
                census += "; " + std::to_string(nBodies) + " bodies, " + std::to_string(nPieces) + " breakable";
                LOG_INFO << "[furniture] kerb life: " << fplan.trees.size() << " street trees" << census;
            }
            LOG_INFO << "[furniture] " << sf.signalPoles.size() << " signals, "
                     << fplan.lampBases.size() << " street lamps";
            // DOUBLED SIGNALS (Glenn: "the stoplights are doubled up ... staggered over each other and z-fighting"):
            // poles within 2.5 m of another facing the same way -- two signalled links on one approach
            {
                std::map<std::pair<int, int>, std::vector<int>> cell;
                for (int i = 0; i < static_cast<int>(sf.signalPoles.size()); ++i) {
                    const Vec3& b0 = sf.signalPoles[static_cast<std::size_t>(i)].base;
                    cell[{static_cast<int>(std::floor(b0.x / 5.0)), static_cast<int>(std::floor(b0.z / 5.0))}].push_back(i);
                }
                int doubled = 0;
                std::string where;
                for (int i = 0; i < static_cast<int>(sf.signalPoles.size()); ++i) {
                    const auto& A = sf.signalPoles[static_cast<std::size_t>(i)];
                    const int cx = static_cast<int>(std::floor(A.base.x / 5.0)), cz = static_cast<int>(std::floor(A.base.z / 5.0));
                    bool dup = false;
                    for (int dx = -1; dx <= 1 && !dup; ++dx)
                        for (int dz = -1; dz <= 1 && !dup; ++dz) {
                            auto it = cell.find({cx + dx, cz + dz});
                            if (it == cell.end()) continue;
                            for (int j : it->second) {
                                if (j <= i) continue;
                                const auto& B = sf.signalPoles[static_cast<std::size_t>(j)];
                                const Vec3 d = A.base - B.base;
                                const double d2 = d.x * d.x + d.z * d.z;   // (a shared pole is the same pole: not a double)
                                if (d2 > 1e-4 && d2 < 2.5 * 2.5 && A.face.x * B.face.x + A.face.z * B.face.z > 0.94) { dup = true; break; }
                            }
                        }
                    if (dup) {
                        ++doubled;
                        if (doubled <= 6) where += " (" + std::to_string(static_cast<int>(A.base.x)) + "," + std::to_string(static_cast<int>(A.base.z)) + ")";
                    }
                }
                LOG_INFO << "[furniture] signal poles doubled (another within 2.5 m, same facing): " << doubled << where;
                {   // ...and HEADS crowding each other, whichever way they face: what reads as "stacked" lights
                    const engine::SignalParams sp0;
                    std::vector<Vec3> heads;
                    for (const auto& P : sf.signalPoles) {
                        if (P.shared) continue;
                        const Vec3 side(P.face.z, 0, -P.face.x);
                        heads.push_back(P.base + Vec3(0, sp0.armHeight - 0.65, 0) + side * (sp0.armLength - 0.2));
                    }
                    int crowded = 0;
                    std::string at;
                    for (std::size_t i = 0; i < heads.size(); ++i)
                        for (std::size_t j = 0; j < heads.size(); ++j) {
                            if (i == j) continue;
                            const Vec3 d = heads[i] - heads[j];
                            if (d.x * d.x + d.z * d.z < 1.5 * 1.5 && std::fabs(d.y) < 1.0) {
                                if (++crowded <= 6) at += " (" + std::to_string(static_cast<int>(heads[i].x)) + "," + std::to_string(static_cast<int>(heads[i].z)) + ")";
                                break;
                            }
                        }
                    LOG_INFO << "[furniture] signal heads within 1.5 m of another head: " << crowded << " of " << heads.size() << at;
                }
                // RT_SIGNAL_NEAR=x,z,r: every pole within r of (x, z) -- base, facing, its junction and arm
                if (const char* q = std::getenv("RT_SIGNAL_NEAR")) {
                    double qx = 0, qz = 0, qr = 40;
                    std::sscanf(q, "%lf,%lf,%lf", &qx, &qz, &qr);
                    for (std::size_t i = 0; i < sf.signalPoles.size(); ++i) {
                        const auto& P = sf.signalPoles[i];
                        if ((P.base.x - qx) * (P.base.x - qx) + (P.base.z - qz) * (P.base.z - qz) > qr * qr) continue;
                        LOG_INFO << "[signal near] pole " << i << (sharedPole[i] ? " (shared)" : "") << " base " << P.base.x << " "
                                 << P.base.y << " " << P.base.z << " face " << P.face.x << " " << P.face.z << " | city " << P.city
                                 << " junction " << P.junction << " arm " << P.arm;
                    }
                }
            }
            world.add<engine::StreetFurniture>(world.create(), std::move(sf));
        }
    }

    // RT_NO_PLAYER=1 suppresses the player entirely — for headless screenshots / debug renders, so
    // the first-person gun viewmodel and a settling capsule don't intrude on an overhead frame dump.
    if (!std::getenv("RT_NO_PLAYER")) {
        if (root.contains("player")) {
            json pj = root["player"];
            // RT_SPAWN=x,y,z: a debug spawn, taken verbatim — no walk-out of
            // prisms, no terrain lift — so a headless shot can start a walker
            // on the 20th floor of a tower and the interior streams around it.
            bool spawnOverride = false;
            if (const char* sp = std::getenv("RT_SPAWN")) {
                double sx = 0, sy = 0, sz = 0;
                if (std::sscanf(sp, "%lf,%lf,%lf", &sx, &sy, &sz) == 3) {
                    pj["position"] = json::array({sx, sy, sz});
                    spawnOverride = true;
                    LOG_INFO << "[player] RT_SPAWN override: (" << sx << ", " << sy << ", " << sz << ")";
                }
            }
            // Terrain levels: never spawn under a hill — authored spawns
            // assume flat ground, so lift the point to the surface when the
            // terrain there is higher.
            if (entityGround && !spawnOverride && pj.contains("position") &&
                pj["position"].is_array() && pj["position"].size() >= 3) {
                double px = pj["position"][0].get<double>();
                const double py = pj["position"][1].get<double>();
                double pz = pj["position"][2].get<double>();
                // NEVER SPAWN INSIDE A BUILDING (device: "I'm stuck inside of
                // a building for the player start"). Every lot building is a
                // solid plan prism (the district collider, above), so a spawn
                // inside a footprint is a capsule inside a static mesh with
                // no way out. Nothing checked this: the terrain lift below
                // is the only adjustment the spawn ever got, and the
                // playable-levels test's CDLOD branch cannot see a prism
                // (it has no bottom face). metro_v2's authored spawn sat
                // inside a 417 m2 building, 17.6 m from its street.
                //
                // Walk the spawn out: to the nearest edge of the offending
                // prism, 2.5 m past it along the outward normal, and re-test
                // (a neighbour's prism may be there too). Loud, not silent.
                std::vector<const CityPlanDebug::Prism*> prisms;
                world.each<CityPlanDebug>([&](Entity, CityPlanDebug& plan) {
                    for (const CityPlanDebug::Prism& pr : plan.prisms)
                        prisms.push_back(&pr);
                });
                const double ox = px, oz = pz;
                // Prisms near the spawn (the sweep below stays within 24 m).
                std::vector<const CityPlanDebug::Prism*> nearby;
                for (const CityPlanDebug::Prism* pr : prisms) {
                    if (pr->plan.size() < 3) continue;
                    double x0 = 1e300, x1 = -1e300, z0 = 1e300, z1 = -1e300;
                    for (const engine::Vec2& v : pr->plan) {
                        x0 = std::min(x0, v.x); x1 = std::max(x1, v.x);
                        z0 = std::min(z0, v.y); z1 = std::max(z1, v.y);
                    }
                    if (px > x0 - 26.0 && px < x1 + 26.0 &&
                        pz > z0 - 26.0 && pz < z1 + 26.0)
                        nearby.push_back(pr);
                }
                const auto insideAny =
                    [&](double x, double z) -> const CityPlanDebug::Prism* {
                    for (const CityPlanDebug::Prism* pr : nearby)
                        if (engine::pointInPolygon(pr->plan, engine::Vec2(x, z)))
                            return pr;
                    return nullptr;
                };
                bool moved = false;
                if (const CityPlanDebug::Prism* hit = insideAny(px, pz)) {
                    // A building plan can be CONCAVE (metro_v2's civic
                    // spawn building is one L-shaped polygon — measured: 1
                    // containing prism): from inside one wing the nearest
                    // edge is the notch, and stepping 2.5 m "outward" past
                    // it crosses into the other wing, still inside. The
                    // first cut of this guard did exactly that, ping-ponged,
                    // and logged success after its attempts ran out. Sweep
                    // rings around the authored point instead: the nearest
                    // deterministic candidate outside EVERY prism wins. The
                    // containing count in the warn keeps overlap measurable.
                    int containing = 0;
                    for (const CityPlanDebug::Prism* pr : nearby)
                        if (engine::pointInPolygon(pr->plan,
                                                   engine::Vec2(px, pz)))
                            ++containing;
                    for (double r = 3.0; r <= 24.0 && !moved; r += 1.5) {
                        for (int h = 0; h < 16 && !moved; ++h) {
                            const double a = h * (3.14159265358979323846 / 8.0);
                            const double cx = ox + std::cos(a) * r;
                            const double cz = oz + std::sin(a) * r;
                            if (!insideAny(cx, cz)) {
                                px = cx;
                                pz = cz;
                                moved = true;
                            }
                        }
                    }
                    if (moved) {
                        pj["position"][0] = px;
                        pj["position"][2] = pz;
                        LOG_WARN << "[spawn] authored spawn (" << ox << ","
                                 << oz << ") is INSIDE a building ("
                                 << hit->type << ", " << containing
                                 << " containing prisms) -> moved to (" << px
                                 << "," << pz
                                 << "); re-author player.position";
                    } else {
                        LOG_WARN << "[spawn] authored spawn (" << ox << ","
                                 << oz << ") is INSIDE a building ("
                                 << hit->type << ", " << containing
                                 << " containing prisms) and NO clear point "
                                    "within 24 m -- left as authored";
                    }
                }
                const double gy = entityGround(px, pz);
                if (py < gy + 1.2 || moved) pj["position"][1] = gy + 1.2;
            }
            (editorMode ? loadPlayerSpawn(pj, world, assets)
                        : loadPlayer(pj, world));
        }
        else if (!editorMode) {
            // Every playable level gets a player. With no authored spawn, drop one in from above so
            // the character settles onto the (collidable) ground rather than the level having no actor.
            json def; def["position"] = json::array({0.0, 200.0, 0.0});
            loadPlayer(def, world);
        }
    }

    if (root.contains("lighting"))
        loadLighting(root["lighting"], view);

    // Per-level instance-buffer capacities (8km-city plan P0.2). Values below
    // the backend defaults are clamped up by the renderer.
    if (root.contains("render") && root["render"].is_object()) {
        const auto& r = root["render"];
        renderer.setInstanceCapacities(r.value("maxInstances", 0u),
                                       r.value("maxShadowInstances", 0u),
                                       r.value("maxFoliageInstances", 0u));

        // "render.drawDistances": the level's draw-distance policy, by content
        // class (metres; omitted or 0 = unlimited). Stamped as a singleton that
        // RenderSystem resolves every Renderable/InstanceGroup through, so the
        // distance for e.g. every tree in the world lives HERE and not at the
        // dozen sites that create drawables. Absent block = no policy entity =
        // everything unlimited, which is what levels did before this existed.
        if (r.contains("drawDistances") && r["drawDistances"].is_object()) {
            const auto& d = r["drawDistances"];
            DrawPolicy p;
            for (int c = 0; c < static_cast<int>(DrawClass::Count); ++c)
                if (const char* key = drawClassName(static_cast<DrawClass>(c))) p.distance[c] = d.value(key, 0.0);
            world.add<DrawPolicy>(world.create(), p);
        }
    }
    // "render.gi": the light probes (ADR-0627): on with the block, off without it (a level loaded after one that had
    // them does not keep them). Each key optional; the defaults are Renderer::GiSettings'.
    {
        Renderer::GiSettings gi;
        if (root.contains("render") && root["render"].is_object() && root["render"].contains("gi") && root["render"]["gi"].is_object()) {
            const auto& j = root["render"]["gi"];
            gi.on = j.value("on", true);
            if (j.contains("spacing") && j["spacing"].is_array() && j["spacing"].size() == 2)
                for (int c = 0; c < 2; ++c) gi.spacing[c] = j["spacing"][c].get<Real>();
            if (j.contains("counts") && j["counts"].is_array() && j["counts"].size() == 2)
                for (int c = 0; c < 2; ++c)
                    if (j["counts"][c].is_array() && j["counts"][c].size() == 3)
                        for (int k = 0; k < 3; ++k) gi.counts[c][k] = std::clamp(j["counts"][c][k].get<int>(), 2, 64);
            gi.probesPerFrame = std::max(1, j.value("probesPerFrame", gi.probesPerFrame));
            gi.hysteresis = std::clamp(j.value("hysteresis", gi.hysteresis), 0.0, 0.995);
            gi.rayReach = j.value("rayReach", gi.rayReach);
            gi.normalBias = j.value("normalBias", gi.normalBias);
            gi.viewBias = j.value("viewBias", gi.viewBias);
            gi.fadeProbes = j.value("fadeProbes", gi.fadeProbes);
        }
        // (RT_GI=0: off, the A/B; RT_GI=1: on with the defaults where the level has no block -- shots before the data)
        if (const char* e = std::getenv("RT_GI")) gi.on = std::string(e) == "1" ? true : gi.on && std::string(e) != "0";
        renderer.setGlobalIllumination(gi);
    }

    // Report drawables that never declared a content class. They resolve to
    // unlimited (the old default), so this is not an error — it is the thing
    // that used to be invisible. A site added later without a DrawClass shows
    // up here instead of quietly drawing to the far plane forever.
    {
        size_t unsetR = 0, totalR = 0, unsetG = 0, totalG = 0;
        world.each<Renderable>([&](Entity, Renderable& r) {
            ++totalR;
            if (r.drawClass == DrawClass::Unset) ++unsetR;
        });
        world.each<InstanceGroup>([&](Entity, InstanceGroup& g) {
            ++totalG;
            if (g.drawClass == DrawClass::Unset) ++unsetG;
        });
        if (unsetR || unsetG)
            LOG_INFO << "[draw-policy] " << unsetR << "/" << totalR
                     << " renderables and " << unsetG << "/" << totalG
                     << " instance groups have no DrawClass (drawing unlimited)";
    }

    // Environment map (equirectangular .hdr) — bound before probes so the bake
    // captures it for IBL (ADR-0016). Lives under the "environment" object as
    // "hdr"; path is relative to the level file.
    //
    // Cinematic-sky opt-ins (reset first — the RenderView/renderer are reused
    // across loads, so a previous level's sky must not leak):
    //   "environment.sky"    {"model": "scattering", turbidity?, groundAlbedo?,
    //                         brightness?, mieG?, multiScatter?, aerial?,
    //                         sunAngularRadius?} -> LUT scattering sky + aerial
    //                         perspective (replaces exp fog while active).
    //   "environment.clouds" {coverage?, bottom?, top?, density?, noiseScale?,
    //                         wind?, steps?, lightSteps?, phaseG?, far?,
    //                         ambient?, detailStrength?, wisps?, cirrus?, veil?, ripples?, enabled?} -> volumetric
    //                         cloud slab (retires the 2D FBM overlay while
    //                         active).
    view.lighting.skyScattering = SkyScatteringParams{};
    view.lighting.volumetricClouds = VolumetricCloudParams{};
    // Fog too: it was the one environment block with no reset, so a level
    // without an "environment.fog" object inherited the previous level's haze
    // for the rest of the session.
    view.lighting.fog = FogParams{};
    if (root.contains("environment") && root["environment"].is_object()) {
        const auto& env = root["environment"];
        if (env.contains("sky") && env["sky"].is_object()) {
            const auto& s = env["sky"];
            if (s.value("model", std::string()) == "scattering") {
                auto& ss = view.lighting.skyScattering;
                ss.enabled = true;
                ss.turbidity        = s.value("turbidity", ss.turbidity);
                ss.brightness       = s.value("brightness", ss.brightness);
                ss.mieG             = s.value("mieG", ss.mieG);
                ss.multiScatter     = s.value("multiScatter", ss.multiScatter);
                ss.aerialDensity    = s.value("aerial", ss.aerialDensity);
                ss.sunAngularRadius = s.value("sunAngularRadius", ss.sunAngularRadius);
                if (s.contains("groundAlbedo"))
                    ss.groundAlbedo = parseVec3(s["groundAlbedo"], ss.groundAlbedo);
            }
        }
        if (env.contains("clouds") && env["clouds"].is_object()) {
            const auto& c = env["clouds"];
            auto& vc = view.lighting.volumetricClouds;
            vc.enabled     = c.value("enabled", true);
            vc.coverage    = c.value("coverage", vc.coverage);
            // (bottom / top: the slab only without clouds.lua -- with it, the cloud types set the deck's span)
            vc.bottom      = c.value("bottom", vc.bottom);
            vc.top         = c.value("top", vc.top);
            vc.density     = c.value("density", vc.density);
            vc.noiseScale  = c.value("noiseScale", vc.noiseScale);
            vc.wind        = c.value("wind", vc.wind);
            vc.steps       = c.value("steps", vc.steps);
            vc.lightSteps  = c.value("lightSteps", vc.lightSteps);
            vc.phaseG      = c.value("phaseG", vc.phaseG);
            vc.farDistance = c.value("far", vc.farDistance);
            vc.ambient     = c.value("ambient", vc.ambient);
            vc.detailStrength = c.value("detailStrength", vc.detailStrength);
            vc.wisps = c.value("wisps", vc.wisps);
            vc.cirrus = c.value("cirrus", vc.cirrus);   // (the high clouds with the weather off, ADR-0797)
            vc.veil = c.value("veil", vc.veil);
            vc.ripples = c.value("ripples", vc.ripples);
            // the type range when the weather is off (ADR-0336; the types themselves are clouds.lua's, ADR-0386)
            if (c.contains("typeRange") && c["typeRange"].is_array() && c["typeRange"].size() == 2) {
                vc.typeLo = c["typeRange"][0].get<float>();
                vc.typeHi = c["typeRange"][1].get<float>();
            }
        }
        // Aerial-perspective fog (matches the offline tracer's Scene::fog). Lives
        // under "environment" alongside the sky; pushed to the renderer via the
        // lighting block (setLights). density 0 = off.
        if (env.contains("fog") && env["fog"].is_object()) {
            const auto& f = env["fog"];
            view.lighting.fog.enabled = true;
            view.lighting.fog.density = f.value("density", 0.0f);
            view.lighting.fog.heightFalloff = f.value("heightFalloff", 0.0f);
            view.lighting.fog.color =
                parseVec3(f.value("color", json()), view.lighting.fog.color);
        }
        // Bloom, level-authored (device: "the bloom is really big"): the
        // scattering sky pushed far more radiance over the default threshold
        // than the analytic sky ever did, and until now the only dials were
        // the debug HUD's. Absent keys keep the renderer defaults.
        if (env.contains("bloom") && env["bloom"].is_object()) {
            const auto& b = env["bloom"];
            renderer.bloomEnabled = b.value("enabled", renderer.bloomEnabled);
            renderer.bloomParams.threshold =
                b.value("threshold", renderer.bloomParams.threshold);
            renderer.bloomParams.knee = b.value("knee", renderer.bloomParams.knee);
            renderer.bloomParams.intensity =
                b.value("intensity", renderer.bloomParams.intensity);
            renderer.bloomParams.flare = b.value("flare", renderer.bloomParams.flare);
        }
        // Reset FIRST: only a successful HDR load below may raise this. It is
        // the flag DayNightSystem uses to yield to a baked HDR sun — leaving a
        // previous level's value in the reused renderer silently disabled the
        // day/night cycle on every level loaded after an HDR one (device:
        // "the day/night cycle is broken in Metal" — really "after an HDR
        // level", which a fresh single-level web session never hits).
        renderer.environmentAvgLuminance = 0.0f;
        if (env.contains("hdr")) {
            std::string envPath = env["hdr"].get<std::string>();
            if (!envPath.empty() && envPath[0] != '/')
                envPath = levelDir + "/" + envPath;
            // The HDR's dominant light drives the shadow-casting sun (ADR-0017
            // Phase 2) so shadows match the sun baked into the image; set
            // "driveSun": false to keep the level's authored sun instead.
            bool driveSun = env.value("driveSun", true);
            renderer.setEnvironmentMap(EnvironmentLoader::loadEnvironmentMap(
                envPath, renderer, driveSun ? &view.lighting.sun : nullptr));
        } else {
            // No HDR in this level: clear any map a previously loaded level bound,
            // otherwise its cubemap/IBL persists (the renderer is reused across
            // loads) and you get a stale HDR sky you can't turn off.
            renderer.setEnvironmentMap(TextureHandle{});
        }
    } else {
        // No "environment" object at all — also clear any stale env map (and
        // the avg-luminance flag, or the day/night cycle stays disabled).
        renderer.environmentAvgLuminance = 0.0f;
        renderer.setEnvironmentMap(TextureHandle{});
    }

    // Scene gravity: a top-level "gravity" [x,y,z] (m/s²) singleton PhysicsSystem
    // applies to the world. A space level sets [0,0,0] so the player floats instead
    // of falling. Absent leaves the engine default (Earth).
    if (root.contains("gravity")) {
        Entity g = world.create();
        world.add<SceneGravity>(g, SceneGravity{parseVec3(root["gravity"], Vec3(0, -9.81, 0))});
    }

    // Opt in this scene to the live Planet Lab editor panel (PlanetLabSystem draws
    // its floating window only when this singleton is present).
    if (root.value("planetLab", false)) {
        Entity e = world.create();
        world.add<ScenePlanetLab>(e, ScenePlanetLab{});
    }

    // Planetary atmosphere glow (procedural-planet-plan P3): a top-level "atmosphere"
    // block { center:[x,y,z], radius, thickness?, density?, intensity?, enabled? }
    // drives the renderer's scattering pass (Metal today; other backends ignore it).
    // thickness = shell height as a fraction of radius, density scales the scattering,
    // intensity the glow strength — turn them up for an unmistakable limb halo. Absent
    // clears it.
    if (root.contains("atmosphere")) {
        const json& at = root["atmosphere"];
        AtmosphereRenderParams ap = atmosphereParamsFor(
            parseVec3(at.value("center", json())),
            at.value("radius", 20.0f),
            at.value("thickness", 0.08f),
            at.value("density", 1.0f),
            at.value("intensity", 32.0f));
        ap.enabled = at.value("enabled", true);
        renderer.setAtmosphere(ap);
    } else {
        AtmosphereRenderParams off;
        renderer.setAtmosphere(off);   // enabled=false by default
    }

    if (root.contains("reflectionProbes")) {
        std::vector<ReflectionProbe> probes;
        for (auto& rp : root["reflectionProbes"]) {
            ReflectionProbe probe;
            probe.position        = parseVec3(rp["position"]);
            probe.influenceRadius = rp.value("radius", 10.0f);
            probe.boxMin          = parseVec3(rp["boxMin"]);
            probe.boxMax          = parseVec3(rp["boxMax"]);
            probe.priority        = rp.value("priority", 0);
            probes.push_back(probe);
        }
        renderer.setReflectionProbes(probes);
    }

    loadStage("entities + spawn");
    LOG_INFO << "Loaded level: " << path << " (v" << version << ", "
             << world.entityCount() << " entities) in " << std::chrono::duration<double>(std::chrono::steady_clock::now() - tLoad0).count() << " s";
    if (!loadStages.empty()) LOG_INFO << "[load] " << loadStages;
    return true;
}

}  // namespace engine
