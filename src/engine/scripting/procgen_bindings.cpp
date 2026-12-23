#include "procgen_bindings.h"
#include "../procgen/model_file.h"
#include "../../log.h"
#include "../mesh_audit.h"
#include "furniture_library_lua.h"

#include "procgen_mesh.h"
#include "lua_state.h"
#include "lua_helpers.h"     // optField, checkVec3/pushVec3
#include "lua_json.h"        // pushJson: a recipe's args
#include "../procgen/sdf.h"
#include "../procgen/noise.h"
#include "../procgen/lsystem.h"
#include "../../proc_rng.h"
#include "../procgen/tree.h"
#include "../mesh_bake.h"
#include "../mesh_unwrap.h"
#include "../procgen/vehicle/car_interior.h"
#include "../procgen/vehicle/occupant.h"
#include "../procgen/person.h"
#include "../procgen/terrain.h"
#include "../procgen/scatter.h"
#include "../procgen/city/shape_grammar.h"
#include "../procgen/city/space_graph.h"
#include "../procgen/city/circulation.h"
#include "../procgen/city/mass_stack.h"
#include "../procgen/city/architect.h"
#include "../procgen/city/cells.h"
#include "../procgen/city/envelope.h"
#include "../procgen/city/section.h"
#include "../procgen/furniture_kit.h"
#include "../procgen/city/street_kit.h"
#include "../procgen/city/road_network.h"
#include "../procgen/city/road_mesh.h"
#include "../procgen/city/roads/road_entity.h"   // RoadEntity, the road builders
#include "../procgen/city/roads/road_builder.h"   // city.road_builders(): the registry, by name
#include "../procgen/city/polygon.h"
#include "../procgen/city/parcel.h"
#include "../procgen/proc_model.h"
#include "../procgen/texture_field.h"
#include "../procgen/stylized_tree.h"
#include "../procgen/real_tree.h"   // stylized.tree
#include "../procgen/stylized_rock.h"   // stylized.rock
#include "../procgen/grass.h"           // stylized.grass
#include "../procgen/terrain_field.h"
#include "../procgen/city/terrain_route.h"   // routeOnTerrain: terrain.route (the one router)
#include "../procgen/erosion.h"
#include "../procgen/planet.h"
#include "../mesh_builder.h"
#include "../../renderer/renderer.h"   // RenderMesh
#include "../../rt_math.h"

#include <mutex>
#include <nlohmann/json.hpp>

#include "../procgen/polymesh.h"

#include <cmath>
#include <memory>
#include <new>
#include <utility>
#include <vector>

namespace engine {
namespace {

// Wrapped C++ values cross the C boundary as full userdata, each with a
// metatable whose __gc destroys the held object. The names are unique registry
// keys (luaL_newmetatable / luaL_checkudata).
constexpr const char* kSdfMt = "engine.procgen.Sdf";
constexpr const char* kMeshMt = "engine.procgen.Mesh";
constexpr const char* kHeightMt = "engine.procgen.Height";   // hoisted: used by city.grow above its old defn

using MeshPtr = std::shared_ptr<RenderMesh>;

// --- Sdf userdata (a Field) ---

void pushSdf(lua_State* L, Sdf sdf) {
    void* mem = lua_newuserdatauv(L, sizeof(Sdf), 0);
    new (mem) Sdf(std::move(sdf));
    luaL_setmetatable(L, kSdfMt);
}

Sdf& checkSdf(lua_State* L, int idx) {
    return *static_cast<Sdf*>(luaL_checkudata(L, idx, kSdfMt));
}

int sdfGc(lua_State* L) {
    static_cast<Sdf*>(lua_touserdata(L, 1))->~Sdf();
    return 0;
}

// --- Mesh userdata ---

void pushMesh(lua_State* L, MeshPtr mesh) {
    void* mem = lua_newuserdatauv(L, sizeof(MeshPtr), 0);
    new (mem) MeshPtr(std::move(mesh));
    luaL_setmetatable(L, kMeshMt);
}

int meshGc(lua_State* L) {
    static_cast<MeshPtr*>(lua_touserdata(L, 1))->~MeshPtr();
    return 0;
}

RenderMesh& checkMesh(lua_State* L, int idx) {
    return **static_cast<MeshPtr*>(luaL_checkudata(L, idx, kMeshMt));
}

// --- LSystem userdata (the grammar; ADR-0021 Phase B.1) ---

constexpr const char* kLSystemMt = "engine.procgen.LSystem";

LSystem& checkLSystem(lua_State* L, int idx) {
    return *static_cast<LSystem*>(luaL_checkudata(L, idx, kLSystemMt));
}

int lsystemGc(lua_State* L) {
    static_cast<LSystem*>(lua_touserdata(L, 1))->~LSystem();
    return 0;
}

// --- ParametricLSystem + ModuleString userdata (grammar in Lua; ADR-0030) ---

constexpr const char* kPLSystemMt = "engine.procgen.ParametricLSystem";
constexpr const char* kModulesMt = "engine.procgen.ModuleString";

ParametricLSystem& checkPLSystem(lua_State* L, int idx) {
    return *static_cast<ParametricLSystem*>(luaL_checkudata(L, idx, kPLSystemMt));
}
int plsystemGc(lua_State* L) {
    static_cast<ParametricLSystem*>(lua_touserdata(L, 1))->~ParametricLSystem();
    return 0;
}

void pushModules(lua_State* L, ModuleString m) {
    void* mem = lua_newuserdatauv(L, sizeof(ModuleString), 0);
    new (mem) ModuleString(std::move(m));
    luaL_setmetatable(L, kModulesMt);
}
ModuleString& checkModules(lua_State* L, int idx) {
    return *static_cast<ModuleString*>(luaL_checkudata(L, idx, kModulesMt));
}
int modulesGc(lua_State* L) {
    static_cast<ModuleString*>(lua_touserdata(L, 1))->~ModuleString();
    return 0;
}

// --- argument helpers ---
// optField, checkVec3, and pushVec3 come from lua_helpers.h — one definition
// shared by every binding surface.

// --- sdf.* ---

int l_sdf_sphere(lua_State* L) {
    Vec3 c = checkVec3(L, 1);
    double r = luaL_checknumber(L, 2);
    pushSdf(L, sdfSphere(c, r));
    return 1;
}

int l_sdf_box(lua_State* L) {
    Vec3 c = checkVec3(L, 1);
    Vec3 h = checkVec3(L, 2);
    pushSdf(L, sdfBox(c, h));
    return 1;
}

int l_sdf_capsule(lua_State* L) {
    Vec3 a = checkVec3(L, 1);
    Vec3 b = checkVec3(L, 2);
    double r = luaL_checknumber(L, 3);
    pushSdf(L, sdfCapsule(a, b, r));
    return 1;
}

int l_sdf_union(lua_State* L) {
    pushSdf(L, sdfUnion(checkSdf(L, 1), checkSdf(L, 2)));
    return 1;
}

int l_sdf_intersect(lua_State* L) {
    pushSdf(L, sdfIntersect(checkSdf(L, 1), checkSdf(L, 2)));
    return 1;
}

int l_sdf_subtract(lua_State* L) {
    pushSdf(L, sdfSubtract(checkSdf(L, 1), checkSdf(L, 2)));
    return 1;
}

int l_sdf_smooth_union(lua_State* L) {
    Sdf a = checkSdf(L, 1);
    Sdf b = checkSdf(L, 2);
    double k = luaL_checknumber(L, 3);
    pushSdf(L, sdfSmoothUnion(a, b, k));
    return 1;
}
// smooth_union_all({f1, f2, ...}, k) — fold a list (avoids deep closure nesting).
int l_sdf_smooth_union_all(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    double k = luaL_checknumber(L, 2);
    std::vector<Sdf> parts;
    lua_Integer n = luaL_len(L, 1);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 1, i);
        parts.push_back(checkSdf(L, -1));
        lua_pop(L, 1);
    }
    luaL_argcheck(L, !parts.empty(), 1, "need at least one field");
    pushSdf(L, sdfSmoothUnion(parts, k));
    return 1;
}

// --- noise.* (seed-first so the surface stays a pure function) ---

int l_noise_value2(lua_State* L) {
    auto seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    double x = luaL_checknumber(L, 2);
    double y = luaL_checknumber(L, 3);
    lua_pushnumber(L, Noise(seed).noise2(x, y));
    return 1;
}

int l_noise_fbm2(lua_State* L) {
    auto seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    double x = luaL_checknumber(L, 2);
    double y = luaL_checknumber(L, 3);
    int octaves = static_cast<int>(luaL_optinteger(L, 4, 4));
    lua_pushnumber(L, Noise(seed).fbm2(x, y, octaves));
    return 1;
}

int l_noise_fbm3(lua_State* L) {
    auto seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    double x = luaL_checknumber(L, 2);
    double y = luaL_checknumber(L, 3);
    double z = luaL_checknumber(L, 4);
    int octaves = static_cast<int>(luaL_optinteger(L, 5, 4));
    lua_pushnumber(L, Noise(seed).fbm3(x, y, z, octaves));
    return 1;
}

// --- polygonize(field, {min=, max=}, resolution) -> Mesh ---

int l_polygonize(lua_State* L) {
    Sdf field = checkSdf(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    lua_getfield(L, 2, "min"); Vec3 mn = checkVec3(L, -1); lua_pop(L, 1);
    lua_getfield(L, 2, "max"); Vec3 mx = checkVec3(L, -1); lua_pop(L, 1);
    int res = static_cast<int>(luaL_checkinteger(L, 3));
    luaL_argcheck(L, res >= 2, 3, "resolution must be >= 2");

    RenderMesh mesh = polygonizeSdf(field, SdfBounds{mn, mx}, res);
    pushMesh(L, std::make_shared<RenderMesh>(std::move(mesh)));
    return 1;
}

// --- mesh.* : primitives + assembly (the Mesh value type; ROADMAP 3.3) ---

int l_mesh_box(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::box(checkVec3(L, 1))));
    return 1;
}
int l_mesh_sphere(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(
                    MeshBuilder::sphere(static_cast<float>(luaL_checknumber(L, 1)))));
    return 1;
}
// mesh.cylinder(radius, height [, sides = 32])
int l_mesh_cylinder(lua_State* L) {
    auto r = static_cast<float>(luaL_checknumber(L, 1));
    auto h = static_cast<float>(luaL_checknumber(L, 2));
    const int slices = std::max(3, static_cast<int>(luaL_optinteger(L, 3, 32)));   // (it used to be ignored: a bolt was 128 triangles)
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::cylinder(r, h, slices)));
    return 1;
}
int l_mesh_cone(lua_State* L) {
    auto r = static_cast<float>(luaL_checknumber(L, 1));
    auto h = static_cast<float>(luaL_checknumber(L, 2));
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::cone(r, h)));
    return 1;
}
int l_mesh_plane(lua_State* L) {
    auto w = static_cast<float>(luaL_checknumber(L, 1));
    auto d = static_cast<float>(luaL_checknumber(L, 2));
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::plane(w, d)));
    return 1;
}
int l_mesh_torus(lua_State* L) {
    auto bigR = static_cast<float>(luaL_checknumber(L, 1));
    auto smallR = static_cast<float>(luaL_checknumber(L, 2));
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::torus(bigR, smallR)));
    return 1;
}
int l_mesh_capsule(lua_State* L) {
    auto r = static_cast<float>(luaL_checknumber(L, 1));
    auto h = static_cast<float>(luaL_checknumber(L, 2));
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::capsule(r, h)));
    return 1;
}

// An optional {r, g, b} field into *out (absent: left as it is).
bool readColor(lua_State* L, int idx, const char* key, Vec3* out) {
    lua_getfield(L, idx, key);
    if (!lua_istable(L, -1)) { lua_pop(L, 1); return false; }
    *out = checkVec3(L, -1);
    lua_pop(L, 1);
    return true;
}



// mesh.occupant{ back_angle=, shirt={r,g,b}, trousers=, skin= } -> Mesh
// A seated figure whose ORIGIN IS ITS HIP, to be placed at a car's "driver_seat"
// marker. Same mesh VehicleSystem puts in the player's car, so the lab shows
// exactly what the game does.
int l_mesh_occupant(lua_State* L) {
    OccupantParams p;
    if (lua_istable(L, 1)) {
        p.backAngle = static_cast<Real>(optField(L, 1, "back_angle", p.backAngle));
        p.thighRise = static_cast<Real>(optField(L, 1, "thigh_rise", p.thighRise));
        p.armReach = static_cast<Real>(optField(L, 1, "arm_reach", p.armReach));
        readColor(L, 1, "shirt", &p.shirt);
        readColor(L, 1, "trousers", &p.trousers);
        readColor(L, 1, "skin", &p.skin);
    }
    pushMesh(L, std::make_shared<RenderMesh>(buildSeatedOccupant(p)));
    return 1;
}

// mesh.person{ swing = radians, outfit = n } -> Mesh
// A STANDING person (procgen/person.h: the city's walkers' body, 1.8 m), its ORIGIN AT ITS FEET (stand it on the
// ground), facing +Z -- a scale reference anywhere (scale_block.lua).
int l_mesh_person(lua_State* L) {
    Real swing = 0;
    int outfit = 0;
    if (lua_istable(L, 1)) {
        swing = static_cast<Real>(optField(L, 1, "swing", 0.0));
        outfit = static_cast<int>(optField(L, 1, "outfit", 0.0));
    }
    RenderMesh m = buildStandingPerson(swing, outfit);
    for (Vertex& v : m.vertices) v.position.y += 0.9;
    pushMesh(L, std::make_shared<RenderMesh>(std::move(m)));
    return 1;
}

// Assembly ops each return a NEW mesh (copy + apply), so scripts compose by
// dataflow — the same shape the node graph's Mesh wires have.
int l_mesh_merge(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<RenderMesh> parts;
    lua_Integer n = luaL_len(L, 1);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 1, i);
        parts.push_back(checkMesh(L, -1));
        lua_pop(L, 1);
    }
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::merged(parts)));
    return 1;
}
}  // namespace

BuildingParams readBuildingParamsOnto(lua_State* L, int idx, BuildingParams p);

std::function<void(const std::string&, BuildingParams&)>
makeStyleBook(ScriptVM& vm, const std::string& code, std::string* error) {
    if (!vm.doString(code, error)) return {};
    lua_State* L = luaState(vm);
    lua_getglobal(L, "style_book");
    if (!lua_istable(L, -1)) {
        lua_pop(L, 1);
        if (error) *error = "style_book.lua did not set a `style_book` table";
        return {};
    }
    const int ref = luaL_ref(L, LUA_REGISTRYINDEX);   // pops + pins the table
    ScriptVM* vmp = &vm;
    // ONE LOOK-UP AT A TIME: the lots grow on the shared pool (#317 step 5) and a Lua state is one thread's. Each look-up
    // only reads the book, so the order they take the lock in changes nothing.
    std::shared_ptr<std::mutex> mu = std::make_shared<std::mutex>();
    return [vmp, ref, mu](const std::string& recipe, BuildingParams& p) {
        std::lock_guard<std::mutex> lock(*mu);
        lua_State* L2 = luaState(*vmp);
        lua_rawgeti(L2, LUA_REGISTRYINDEX, ref);
        lua_getfield(L2, -1, recipe.c_str());
        if (lua_istable(L2, -1)) p = readBuildingParamsOnto(L2, -1, p);
        lua_pop(L2, 2);
    };
}

ArchetypeBook makeArchetypeBook(ScriptVM& vm, const std::string& code,
                                std::string* error) {
    ArchetypeBook book;
    if (!vm.doString(code, error)) return ArchetypeBook{};
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    auto fail = [&](const std::string& msg) {
        if (error) *error = msg;
        lua_settop(L, base);      // error paths sit at varying stack depths
        return ArchetypeBook{};   // all-or-nothing: never half a book
    };
    lua_getglobal(L, "archetype_book");
    if (!lua_istable(L, -1))
        return fail("archetype_book.lua did not set an `archetype_book` table");
    // Walk the book's keys; each must be a districtName() string. An unknown
    // key is a REJECTION, not a skip — "residental" must not silently no-op.
    lua_pushnil(L);
    while (lua_next(L, -2) != 0) {
        if (lua_type(L, -2) != LUA_TSTRING)
            return fail("archetype_book: district keys must be strings");
        const std::string dname = lua_tostring(L, -2);
        int tag = -1;
        for (int t = 0; t < 5; ++t)
            if (dname == districtName(static_cast<DistrictTag>(t))) tag = t;
        if (tag < 0)
            return fail("archetype_book: unknown district '" + dname +
                        "' (financial/commercial/residential/oldtown/industrial)");
        if (!lua_istable(L, -1))
            return fail("archetype_book." + dname + ": expected a list of "
                        "{\"recipe\", weight} pairs");
        // The district's entries: {name, weight} pairs, resolved to registry
        // indices; weights normalized into ascending cumulative thresholds.
        std::vector<std::pair<int, double>> entries;
        const lua_Integer n = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= n; ++i) {
            lua_geti(L, -1, i);
            if (!lua_istable(L, -1))
                return fail("archetype_book." + dname + "[" +
                            std::to_string(i) + "]: expected {\"recipe\", weight}");
            lua_geti(L, -1, 1);
            lua_geti(L, -2, 2);
            const char* rname = lua_tostring(L, -2);
            const bool isNum = lua_isnumber(L, -1) != 0;
            const double w = isNum ? lua_tonumber(L, -1) : 0.0;
            if (!rname || !isNum)
                return fail("archetype_book." + dname + "[" +
                            std::to_string(i) + "]: expected {\"recipe\", weight}");
            const int ri = architectRecipeIndex(rname);
            if (ri < 0)
                return fail("archetype_book." + dname + ": unknown recipe '" +
                            std::string(rname) +
                            "' — see architect.cpp kRecipeRegistry for "
                            "the vocabulary");
            if (!(w > 0.0))
                return fail("archetype_book." + dname + ": weight for '" +
                            std::string(rname) + "' must be > 0");
            entries.push_back({ri, w});
            lua_pop(L, 3);
        }
        if (entries.empty())
            return fail("archetype_book." + dname + ": empty table — omit the "
                        "district to keep its compiled ladder");
        // Cumulative thresholds as runningSum/total (archetypeThresholds): for k/100-style weights this reproduces the
        // compiled ladders' literals to the exact double, which is what makes a default-weight book bit-identical.
        archetypeThresholds(entries, book.tables[static_cast<std::size_t>(tag)]);
        lua_pop(L, 1);   // value; key stays for lua_next
    }
    lua_pop(L, 1);       // the book table
    if (book.empty())
        return fail("archetype_book: no districts — delete the file or add a "
                    "district table");
    return book;
}

namespace {

// mesh.lathe{profile={{r,y},...}, segments=16, smooth=false} -> mesh : revolve a 2D profile
// around +Y at the origin. Columns, domes, finials, vases — the op library's
// Lua face (the C++ grammar composes the same latheMesh).
int l_mesh_lathe(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<Vec2> prof;
    lua_getfield(L, 1, "profile");
    if (lua_istable(L, -1)) {
        lua_Integer n = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= n; ++i) {
            lua_geti(L, -1, i);
            if (lua_istable(L, -1)) {
                lua_geti(L, -1, 1);
                lua_geti(L, -2, 2);
                prof.push_back(Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1)));
                lua_pop(L, 2);
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    const int segs = static_cast<int>(optField(L, 1, "segments", 16.0));
    if (prof.size() < 2) return luaL_error(L, "mesh.lathe: profile needs >= 2 rows");
    // faceted (the shape grammar's look, the default) or smooth = true (normals through gentle bends, creased at
    // sharp corners): the one lathe, MeshBuilder::lathe
    lua_getfield(L, 1, "smooth");
    const bool smooth = lua_toboolean(L, -1);
    lua_pop(L, 1);
    std::vector<std::pair<double, double>> pr;
    for (const Vec2& q : prof) pr.push_back({q.x, q.y});
    LatheStyle st;
    st.faceted = !smooth;
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::lathe(pr, segs, st)));
    return 1;
}
int l_mesh_translate(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 t = checkVec3(L, 2);
    MeshBuilder::transform(*m, Mat4::translate(t.x, t.y, t.z));
    pushMesh(L, m);
    return 1;
}
// mesh.place(mesh, {x,y,z}, yaw) -> mesh : yaw (radians, about +Y) then translate,
// for seating an oriented part — e.g. a building turned to face its lot's street.
int l_mesh_place(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 t = checkVec3(L, 2);
    double yaw = luaL_optnumber(L, 3, 0.0);
    MeshBuilder::transform(*m, Mat4::translate(t.x, t.y, t.z) *
                                   Mat4::rotateY(static_cast<Real>(yaw)));
    pushMesh(L, m);
    return 1;
}
int l_mesh_scale(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 s;
    if (lua_isnumber(L, 2)) {           // scalar -> uniform scale
        double k = lua_tonumber(L, 2);
        s = Vec3(k, k, k);
    } else {
        s = checkVec3(L, 2);
    }
    MeshBuilder::transform(*m, Mat4::scale(s.x, s.y, s.z));
    pushMesh(L, m);
    return 1;
}
int l_mesh_rotate_y(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::transform(*m, Mat4::rotateY(luaL_checknumber(L, 2)));
    pushMesh(L, m);
    return 1;
}
int l_mesh_rotate_x(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::transform(*m, Mat4::rotateX(luaL_checknumber(L, 2)));
    pushMesh(L, m);
    return 1;
}
int l_mesh_rotate_z(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::transform(*m, Mat4::rotateZ(luaL_checknumber(L, 2)));
    pushMesh(L, m);
    return 1;
}
// Rotate a mesh so its local +Y aligns with `dir` (places oriented leaf cards,
// petals, grass blades along a heading).
int l_mesh_orient(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 y = normalize(checkVec3(L, 2));
    Vec3 ref = (std::fabs(y.y) > 0.99) ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    Vec3 x = normalize(cross(ref, y));
    Vec3 z = cross(x, y);
    Mat4 r;   // identity; basis as columns
    r.m[0][0] = x.x; r.m[1][0] = x.y; r.m[2][0] = x.z;
    r.m[0][1] = y.x; r.m[1][1] = y.y; r.m[2][1] = y.z;
    r.m[0][2] = z.x; r.m[1][2] = z.y; r.m[2][2] = z.z;
    MeshBuilder::transform(*m, r);
    pushMesh(L, m);
    return 1;
}
int l_mesh_recompute_normals(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::recomputeNormals(*m);
    pushMesh(L, m);
    return 1;
}
int l_mesh_bake_height_color(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 low = checkVec3(L, 2);
    Vec3 high = checkVec3(L, 3);
    MeshBuilder::bakeHeightColor(*m, low, high);
    pushMesh(L, m);
    return 1;
}

// mesh.set_uv(mesh, u, v) -> every vertex's texture coordinate set to (u, v): an untextured part's slot as a TAG
// (a vehicle's lamp lens carries its role there, engine/vehicle_lamps.h LensRole)
int l_mesh_set_uv(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    const float u = static_cast<float>(luaL_checknumber(L, 2)), v = static_cast<float>(luaL_optnumber(L, 3, 0.0));
    for (Vertex& x : m->vertices) { x.u = u; x.v = v; }
    pushMesh(L, m);
    return 1;
}
// mesh.uv_by(mesh, function(pos, normal, u, v) return u, v end) -> each vertex's texture coordinate from the function
// (given the one it has: a turned shape's own runs cleanly over its seam, where a position cannot)
int l_mesh_uv_by(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    luaL_checktype(L, 2, LUA_TFUNCTION);
    for (Vertex& x : m->vertices) {
        lua_pushvalue(L, 2);
        pushVec3(L, x.position);
        pushVec3(L, x.normal);
        lua_pushnumber(L, x.u);
        lua_pushnumber(L, x.v);
        lua_call(L, 4, 2);
        x.u = static_cast<float>(luaL_optnumber(L, -2, x.u));
        x.v = static_cast<float>(luaL_optnumber(L, -1, x.v));
        lua_pop(L, 2);
    }
    pushMesh(L, m);
    return 1;
}

// --- CURVES, PROFILES AND THE SURFACES FROM THEM (#191; mesh_surfaces.cpp) -----------------------------------------
bool optBoolField(lua_State* L, int idx, const char* key, bool fallback);   // (below, with the building params)
// A PROFILE in Lua is an array of {x, y} with `closed` (default true); a PATH an array of {x, y, z} with `closed`
// (default false). Plain tables: a script can build, edit or concatenate them itself.
MeshProfile checkProfile(lua_State* L, int idx) {
    idx = lua_absindex(L, idx);
    luaL_checktype(L, idx, LUA_TTABLE);
    MeshProfile p;
    const lua_Integer n = luaL_len(L, idx);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, idx, i);
        luaL_checktype(L, -1, LUA_TTABLE);
        lua_geti(L, -1, 1);
        const double x = luaL_checknumber(L, -1);
        lua_geti(L, -2, 2);
        const double y = luaL_checknumber(L, -1);
        lua_pop(L, 3);
        p.pts.push_back(Vec2(x, y));
    }
    lua_getfield(L, idx, "closed");
    if (lua_isboolean(L, -1)) p.closed = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    return p;
}
void pushProfile(lua_State* L, const MeshProfile& p) {
    lua_createtable(L, static_cast<int>(p.pts.size()), 1);
    for (std::size_t i = 0; i < p.pts.size(); ++i) {
        lua_createtable(L, 2, 0);
        lua_pushnumber(L, p.pts[i].x); lua_seti(L, -2, 1);
        lua_pushnumber(L, p.pts[i].y); lua_seti(L, -2, 2);
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_pushboolean(L, p.closed);
    lua_setfield(L, -2, "closed");
}
std::vector<Vec3> checkPoints(lua_State* L, int idx) {
    idx = lua_absindex(L, idx);
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<Vec3> out;
    const lua_Integer n = luaL_len(L, idx);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, idx, i);
        out.push_back(checkVec3(L, -1));
        lua_pop(L, 1);
    }
    return out;
}
MeshPath checkPath(lua_State* L, int idx) {
    MeshPath p;
    p.pts = checkPoints(L, idx);
    lua_getfield(L, lua_absindex(L, idx), "closed");
    p.closed = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    return p;
}
void pushPath(lua_State* L, const MeshPath& p) {
    lua_createtable(L, static_cast<int>(p.pts.size()), 1);
    for (std::size_t i = 0; i < p.pts.size(); ++i) {
        pushVec3(L, p.pts[i]);
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_pushboolean(L, p.closed);
    lua_setfield(L, -2, "closed");
}
Vec3 optVec3Field(lua_State* L, int idx, const char* key, Vec3 fallback);   // (below, with the building params)
int optIntField(lua_State* L, int idx, const char* key, int fallback) {
    return lua_istable(L, idx) ? static_cast<int>(optField(L, idx, key, fallback)) : fallback;
}
double optNumField(lua_State* L, int idx, const char* key, double fallback) {
    return lua_istable(L, idx) ? optField(L, idx, key, fallback) : fallback;
}

// mesh.profile.*
int l_profile_rect(lua_State* L) { pushProfile(L, MeshBuilder::profileRect(luaL_checknumber(L, 1), luaL_checknumber(L, 2))); return 1; }
int l_profile_rounded_rect(lua_State* L) {
    pushProfile(L, MeshBuilder::profileRoundedRect(luaL_checknumber(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3),
                                                   static_cast<int>(luaL_optinteger(L, 4, 4))));
    return 1;
}
int l_profile_circle(lua_State* L) {
    pushProfile(L, MeshBuilder::profileCircle(luaL_checknumber(L, 1), static_cast<int>(luaL_optinteger(L, 2, 24))));
    return 1;
}
int l_profile_ellipse(lua_State* L) {
    pushProfile(L, MeshBuilder::profileEllipse(luaL_checknumber(L, 1), luaL_checknumber(L, 2), static_cast<int>(luaL_optinteger(L, 3, 24))));
    return 1;
}
int l_profile_superellipse(lua_State* L) {
    pushProfile(L, MeshBuilder::profileSuperellipse(luaL_checknumber(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3),
                                                    static_cast<int>(luaL_optinteger(L, 4, 48))));
    return 1;
}
int l_profile_polygon(lua_State* L) {
    pushProfile(L, MeshBuilder::profilePolygon(static_cast<int>(luaL_checkinteger(L, 1)), luaL_checknumber(L, 2)));
    return 1;
}
int l_profile_star(lua_State* L) {
    pushProfile(L, MeshBuilder::profileStar(static_cast<int>(luaL_checkinteger(L, 1)), luaL_checknumber(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
int l_profile_fillet(lua_State* L) {
    pushProfile(L, MeshBuilder::profileFillet(checkProfile(L, 1), luaL_checknumber(L, 2), static_cast<int>(luaL_optinteger(L, 3, 4))));
    return 1;
}
int l_profile_offset(lua_State* L) { pushProfile(L, MeshBuilder::profileOffset(checkProfile(L, 1), luaL_checknumber(L, 2))); return 1; }
int l_profile_resample(lua_State* L) {
    pushProfile(L, MeshBuilder::profileResample(checkProfile(L, 1), static_cast<int>(luaL_checkinteger(L, 2))));
    return 1;
}
// mesh.profile.open(points): the same points as an OPEN profile (a moulding's edge, a lathe's outline)
int l_profile_open(lua_State* L) {
    MeshProfile p = checkProfile(L, 1);
    p.closed = false;
    pushProfile(L, p);
    return 1;
}

// mesh.path.*
int l_path_line(lua_State* L) {
    pushPath(L, MeshBuilder::pathLine(checkVec3(L, 1), checkVec3(L, 2), static_cast<int>(luaL_optinteger(L, 3, 1))));
    return 1;
}
int l_path_arc(lua_State* L) {   // (centre, from, normal, angle, segs)
    pushPath(L, MeshBuilder::pathArc(checkVec3(L, 1), checkVec3(L, 2), checkVec3(L, 3), luaL_checknumber(L, 4),
                                     static_cast<int>(luaL_optinteger(L, 5, 24))));
    return 1;
}
int l_path_circle(lua_State* L) {   // (centre, radius, normal = up, segs)
    const Vec3 n = lua_istable(L, 3) ? checkVec3(L, 3) : Vec3(0, 1, 0);
    pushPath(L, MeshBuilder::pathCircle(checkVec3(L, 1), luaL_checknumber(L, 2), n, static_cast<int>(luaL_optinteger(L, 4, 32))));
    return 1;
}
int l_path_helix(lua_State* L) {   // (centre, radius, pitch, turns, segs_per_turn)
    pushPath(L, MeshBuilder::pathHelix(checkVec3(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3), luaL_checknumber(L, 4),
                                       static_cast<int>(luaL_optinteger(L, 5, 32))));
    return 1;
}
int l_path_spline(lua_State* L) {   // (points, {closed, count})
    pushPath(L, MeshBuilder::pathSpline(checkPoints(L, 1), lua_istable(L, 2) && optBoolField(L, 2, "closed", false),
                                        optIntField(L, 2, "count", 64)));
    return 1;
}
// mesh.path.bspline(control, {closed = false, count = 64, degree = 3}) -> a smooth path pulled toward the control
// points without passing through them (MeshBuilder::pathBSpline)
int l_path_bspline(lua_State* L) {
    const int degree = optIntField(L, 2, "degree", 3);
    if (degree < 1 || degree > 5) return luaL_error(L, "path.bspline: degree is 1 to 5");
    pushPath(L, MeshBuilder::pathBSpline(checkPoints(L, 1), lua_istable(L, 2) && optBoolField(L, 2, "closed", false),
                                         optIntField(L, 2, "count", 64), degree));
    return 1;
}
int l_path_bezier(lua_State* L) {
    pushPath(L, MeshBuilder::pathBezier(checkVec3(L, 1), checkVec3(L, 2), checkVec3(L, 3), checkVec3(L, 4),
                                        static_cast<int>(luaL_optinteger(L, 5, 32))));
    return 1;
}
int l_path_resample(lua_State* L) { pushPath(L, MeshBuilder::pathResample(checkPath(L, 1), luaL_checknumber(L, 2))); return 1; }
int l_path_length(lua_State* L) { lua_pushnumber(L, MeshBuilder::pathLength(checkPath(L, 1))); return 1; }

// mesh.cabin_interior{ front_z, rear_z, half_width, floor_y, roof_y, rows = 2 (0: a city bus's saloon), seat_pitch,
//   back_angle, hip_height, steer_diameter, trim_color, seat_color, driver_on_left = true, standing = false (a bus's
//   standing-room layout: benches along the walls) }
//   -> { mesh =, driver_seat = {x,y,z}, seats = { {x,y,z}... }, seat_facing = { {x,y,z}... }, seat_rows = { {row, along}... }, doors = { ... },
//        rear_hip = {x,y,z} | nil }
// The cabin furniture (car_interior.h buildCarInterior) for a kit body's hollow: a car's seats, dash and wheel, or a
// bus's saloon -- the driver's cab, the seat pairs either side of the aisle, the doors, the stanchions -- and the hip
// and door points riders are posed from.
int l_mesh_cabin_interior(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    CabinSpace cabin;
    cabin.frontZ = optNumField(L, 1, "front_z", 1.0);
    cabin.rearZ = optNumField(L, 1, "rear_z", -1.0);
    cabin.halfWidth = optNumField(L, 1, "half_width", 0.7);
    cabin.floorY = optNumField(L, 1, "floor_y", 0.3);
    cabin.roofY = optNumField(L, 1, "roof_y", 1.4);
    InteriorParams ip;
    ip.rows = optIntField(L, 1, "rows", ip.rows);
    ip.seatPitch = optNumField(L, 1, "seat_pitch", ip.seatPitch);
    ip.backAngle = optNumField(L, 1, "back_angle", ip.backAngle);
    ip.cushionHeight = optNumField(L, 1, "hip_height", ip.cushionHeight);
    ip.steerDiameter = optNumField(L, 1, "steer_diameter", ip.steerDiameter);
    ip.trimColor = optVec3Field(L, 1, "trim_color", ip.trimColor);
    ip.seatColor = optVec3Field(L, 1, "seat_color", ip.seatColor);
    ip.driverOnLeft = optBoolField(L, 1, "driver_on_left", ip.driverOnLeft);
    ip.busStanding = optBoolField(L, 1, "standing", ip.busStanding);
    Vec3 sgrp(0, 0, 0);
    std::vector<Vec3> seats, doors, rearHip, facing;
    std::vector<std::array<int, 2>> rows;
    auto m = std::make_shared<RenderMesh>(buildCarInterior(cabin, ip, &sgrp, &seats, &doors, &rearHip, &facing, &rows));
    lua_createtable(L, 0, 5);
    pushMesh(L, m);
    lua_setfield(L, -2, "mesh");
    pushVec3(L, sgrp);
    lua_setfield(L, -2, "driver_seat");
    auto list = [&](const std::vector<Vec3>& pts, const char* key) {
        lua_createtable(L, static_cast<int>(pts.size()), 0);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            pushVec3(L, pts[i]);
            lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
        }
        lua_setfield(L, -2, key);
    };
    list(seats, "seats");
    list(facing, "seat_facing");   // (beside each seat: the way its rider faces, ADR-0485)
    list(doors, "doors");
    // (beside each seat: its row and place along it, { row, along }, ADR-0577)
    lua_createtable(L, static_cast<int>(rows.size()), 0);
    for (std::size_t i = 0; i < rows.size(); ++i) {
        lua_createtable(L, 2, 0);
        lua_pushinteger(L, rows[i][0]);
        lua_rawseti(L, -2, 1);
        lua_pushinteger(L, rows[i][1]);
        lua_rawseti(L, -2, 2);
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "seat_rows");
    if (!rearHip.empty()) {
        pushVec3(L, rearHip.front());
        lua_setfield(L, -2, "rear_hip");
    }
    return 1;
}

// mesh.paint(mesh, {r, g, b}) -> every vertex that colour (what bake_height_color(m, c, c) stood in for)
int l_mesh_paint(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::paint(*m, checkVec3(L, 2));
    pushMesh(L, m);
    return 1;
}
// mesh.warp(mesh, function(p) return {x, y, z} end): every vertex moved, normals following the shape
int l_mesh_warp(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    luaL_checktype(L, 2, LUA_TFUNCTION);
    MeshBuilder::warp(*m, [L](const Vec3& p) {
        lua_pushvalue(L, 2);
        pushVec3(L, p);
        lua_call(L, 1, 1);
        const Vec3 q = checkVec3(L, -1);
        lua_pop(L, 1);
        return q;
    });
    pushMesh(L, m);
    return 1;
}
int l_mesh_bend(lua_State* L) {   // (mesh, angle, length)
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::bend(*m, luaL_checknumber(L, 2), luaL_checknumber(L, 3));
    pushMesh(L, m);
    return 1;
}
int l_mesh_twist(lua_State* L) {   // (mesh, radians per metre)
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::twist(*m, luaL_checknumber(L, 2));
    pushMesh(L, m);
    return 1;
}
int l_mesh_taper(lua_State* L) {   // (mesh, top scale, height)
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::taper(*m, luaL_checknumber(L, 2), luaL_checknumber(L, 3));
    pushMesh(L, m);
    return 1;
}
int l_mesh_mirror(lua_State* L) {   // (mesh, normal, d = 0) -> the mirrored copy
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::mirrored(checkMesh(L, 1), checkVec3(L, 2), luaL_optnumber(L, 3, 0.0))));
    return 1;
}
// mesh.array(mesh, count, {offset = {x, y, z}, rotate_y = radians, scale = k}): each copy the last moved by that step
int l_mesh_array(lua_State* L) {
    const Vec3 off = optVec3Field(L, 3, "offset", Vec3(0, 0, 0));
    const double ry = optNumField(L, 3, "rotate_y", 0.0), sc = optNumField(L, 3, "scale", 1.0);
    const Mat4 step = Mat4::translate(off.x, off.y, off.z) * Mat4::rotateY(ry) * Mat4::scale(sc, sc, sc);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::array(checkMesh(L, 1), static_cast<int>(luaL_checkinteger(L, 2)), step)));
    return 1;
}
// mesh.array_along(mesh, path, count, {align = true, up = {0, 1, 0}})
int l_mesh_array_along(lua_State* L) {
    const bool align = !lua_istable(L, 4) || optBoolField(L, 4, "align", true);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::arrayAlong(checkMesh(L, 1), checkPath(L, 2), static_cast<int>(luaL_checkinteger(L, 3)),
                                                                     align, optVec3Field(L, 4, "up", Vec3(0, 1, 0)))));
    return 1;
}
// mesh.section(profile, {origin, right, up}) -> a ring of points: the profile stood in a plane (a loft's section)
int l_mesh_section(lua_State* L) {
    const MeshProfile p = checkProfile(L, 1);
    const Vec3 o = optVec3Field(L, 2, "origin", Vec3(0, 0, 0)), r = optVec3Field(L, 2, "right", Vec3(1, 0, 0)),
               u = optVec3Field(L, 2, "up", Vec3(0, 1, 0));
    MeshPath ring;
    ring.closed = p.closed;
    for (const Vec2& q : p.pts) ring.pts.push_back(o + r * q.x + u * q.y);
    pushPath(L, ring);
    return 1;
}

// A number, a {from, to} pair or a function(t) as a function of t in 0..1 (nil: `fallback`)
std::function<double(double)> optCurveField(lua_State* L, int idx, const char* key, bool linearFromZero,
                                            std::vector<int>& refs) {
    if (!lua_istable(L, idx)) return {};
    lua_getfield(L, idx, key);
    std::function<double(double)> f;
    if (lua_isnumber(L, -1)) {
        const double k = lua_tonumber(L, -1);
        if (linearFromZero) f = [k](double t) { return k * t; };
        else f = [k](double) { return k; };
    } else if (lua_istable(L, -1)) {
        lua_geti(L, -1, 1);
        const double a = luaL_checknumber(L, -1);
        lua_geti(L, -2, 2);
        const double b = luaL_checknumber(L, -1);
        lua_pop(L, 2);
        f = [a, b](double t) { return a + (b - a) * t; };
    } else if (lua_isfunction(L, -1)) {
        lua_pushvalue(L, -1);
        const int ref = luaL_ref(L, LUA_REGISTRYINDEX);
        refs.push_back(ref);   // (released once the mesh is built)
        f = [L, ref](double t) {
            lua_rawgeti(L, LUA_REGISTRYINDEX, ref);
            lua_pushnumber(L, t);
            lua_call(L, 1, 1);
            const double v = luaL_checknumber(L, -1);
            lua_pop(L, 1);
            return v;
        };
    }
    lua_pop(L, 1);
    return f;
}

// mesh.sweep(profile, path, {scale = k | {from, to} | fn(t), twist = radians | {from, to} | fn(t), caps = true,
//   crease = 40, up = {0, 1, 0}, color = {1, 1, 1}})
int l_mesh_sweep(lua_State* L) {
    const MeshProfile prof = checkProfile(L, 1);
    const MeshPath path = checkPath(L, 2);
    SweepStyle st;
    std::vector<int> refs;
    st.scaleAt = optCurveField(L, 3, "scale", false, refs);
    st.twistAt = optCurveField(L, 3, "twist", true, refs);
    st.caps = !lua_istable(L, 3) || optBoolField(L, 3, "caps", true);
    st.creaseDeg = optNumField(L, 3, "crease", st.creaseDeg);
    st.up = optVec3Field(L, 3, "up", st.up);
    st.color = optVec3Field(L, 3, "color", st.color);
    auto m = std::make_shared<RenderMesh>(MeshBuilder::sweep(prof, path, st));
    for (int r : refs) luaL_unref(L, LUA_REGISTRYINDEX, r);
    pushMesh(L, m);
    return 1;
}
// mesh.extrude(profile, height, {bevel = 0, bevel_segs = 3, segs = 1 (bands up the side), color})
int l_mesh_extrude(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::extrude(checkProfile(L, 1), luaL_checknumber(L, 2),
                                                                  optNumField(L, 3, "bevel", 0.0), optIntField(L, 3, "bevel_segs", 3),
                                                                  optVec3Field(L, 3, "color", Vec3(1, 1, 1)),
                                                                  optIntField(L, 3, "segs", 1))));
    return 1;
}
// mesh.revolve(profile of {r, y}, {segs = 32, from = 0, to = 2 pi, color, crease = 40})
int l_mesh_revolve(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::revolve(checkProfile(L, 1), optIntField(L, 2, "segs", 32),
                                                                  optNumField(L, 2, "from", 0.0), optNumField(L, 2, "to", TAU),
                                                                  optVec3Field(L, 2, "color", Vec3(1, 1, 1)),
                                                                  optNumField(L, 2, "crease", 40.0))));
    return 1;
}
// mesh.loft(sections, {closed = true, caps = true, color, crease = 40}): sections an array of point rings (mesh.section)
int l_mesh_loft(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<std::vector<Vec3>> secs;
    const lua_Integer n = luaL_len(L, 1);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 1, i);
        secs.push_back(checkPoints(L, -1));
        lua_pop(L, 1);
    }
    const bool closed = !lua_istable(L, 2) || optBoolField(L, 2, "closed", true);
    const bool caps = !lua_istable(L, 2) || optBoolField(L, 2, "caps", true);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::loft(secs, closed, caps, optVec3Field(L, 2, "color", Vec3(1, 1, 1)),
                                                               optNumField(L, 2, "crease", 40.0))));
    return 1;
}
// mesh.superquadric(radii, e1, e2, {stacks = 24, slices = 48, color})
int l_mesh_superquadric(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::superquadric(checkVec3(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3),
                                                                       optIntField(L, 4, "stacks", 24), optIntField(L, 4, "slices", 48),
                                                                       optVec3Field(L, 4, "color", Vec3(1, 1, 1)))));
    return 1;
}

// mesh.rounded_box({w, h, d}, radius, {segs = 2, uv = 1}): a box centred on the origin, every edge rounded (the
// furniture's cushions, tops and panels; a radius under 3 mm is sharp)
int l_mesh_rounded_box(lua_State* L) {
    double r = luaL_optnumber(L, 2, 0.0);
    if (r < 0.003) r = 0;
    const int segs = optIntField(L, 3, "segs", 2);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::roundedBox(checkVec3(L, 1), r, r > 0 ? segs : 1, optNumField(L, 3, "uv", 1.0))));
    return 1;
}
// mesh.move_by(mesh, fn(i, p, n) -> p): every vertex (i from 0) moved where fn says -- or left, when it returns nil;
// normals kept. A cactus's ribs, a dent; fn may also just read (a closure gathering positions).
int l_mesh_move_by(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    luaL_checktype(L, 2, LUA_TFUNCTION);
    for (std::size_t i = 0; i < m->vertices.size(); ++i) {
        Vertex& v = m->vertices[i];
        lua_pushvalue(L, 2);
        lua_pushinteger(L, static_cast<lua_Integer>(i));
        pushVec3(L, v.position);
        pushVec3(L, v.normal);
        lua_call(L, 3, 1);
        if (lua_istable(L, -1)) v.position = checkVec3(L, -1);
        lua_pop(L, 1);
    }
    pushMesh(L, m);
    return 1;
}

// mesh.transfer_normals(dst, src, {radius = 0.08}) -> dst with each vertex's normal taken from the best-matching src
// vertex (MeshBuilder::transferNormals): a faceted cage shaded like the smooth body subdivided from it.
int l_mesh_transfer_normals(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::transferNormals(*m, checkMesh(L, 2), optNumField(L, 3, "radius", 0.08));
    pushMesh(L, m);
    return 1;
}

// mesh.tangents(m) -> m with each vertex's tangent from its uvs (MeshBuilder::computeTangents)
int l_mesh_tangents(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::computeTangents(*m);
    pushMesh(L, m);
    return 1;
}
// mesh.unwrap(m, {texels_per_metre = 128, padding = 4, max_size = 4096, chart_angle = 50}) -> mesh, report
// A unique atlas layout for the mesh (engine/mesh_unwrap.h): its vertices split along the chart seams, u, v the atlas
// coordinates; tagged faces (a lens's role) keep theirs. report = { charts, planar, lscm, splits, size, fill,
// texels_per_metre, ok }.
int l_mesh_unwrap(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    UnwrapOptions o;
    o.texelsPerMetre = optNumField(L, 2, "texels_per_metre", o.texelsPerMetre);
    o.padding = optIntField(L, 2, "padding", o.padding);
    o.maxSize = optIntField(L, 2, "max_size", o.maxSize);
    o.chartAngleDeg = optNumField(L, 2, "chart_angle", o.chartAngleDeg);
    const UnwrapReport r = unwrapMesh(*m, o);
    pushMesh(L, m);
    lua_createtable(L, 0, 8);
    lua_pushinteger(L, r.charts); lua_setfield(L, -2, "charts");
    lua_pushinteger(L, r.planar); lua_setfield(L, -2, "planar");
    lua_pushinteger(L, r.lscm); lua_setfield(L, -2, "lscm");
    lua_pushinteger(L, r.splits); lua_setfield(L, -2, "splits");
    lua_pushinteger(L, r.size); lua_setfield(L, -2, "size");
    lua_pushnumber(L, r.fill); lua_setfield(L, -2, "fill");
    lua_pushnumber(L, r.texelsPerMetre); lua_setfield(L, -2, "texels_per_metre");
    lua_pushboolean(L, r.ok); lua_setfield(L, -2, "ok");
    return 2;
}

// --- rng.* : THE ENGINE'S ONE SEEDED STREAM (ProcRng, proc_rng.h) for Lua: the same seed draws the same numbers in a
// recipe as in C++ (a shelf's stock, a bookcase's spines) ---
constexpr const char* kRngMt = "engine.procgen.Rng";
// rng.new(seed) -> r; r:next() in [0, 1), r:range(a, b), r:below(n) in 0 .. n-1. Seeds wrap to 32 bits.
int l_rng_new(lua_State* L) {
    const uint32_t seed = static_cast<uint32_t>(static_cast<uint64_t>(luaL_checkinteger(L, 1)) & 0xffffffffull);
    void* mem = lua_newuserdatauv(L, sizeof(ProcRng), 0);
    new (mem) ProcRng(seed);
    luaL_setmetatable(L, kRngMt);
    return 1;
}
ProcRng& checkRng(lua_State* L, int idx) { return *static_cast<ProcRng*>(luaL_checkudata(L, idx, kRngMt)); }
int l_rng_next(lua_State* L) { lua_pushnumber(L, checkRng(L, 1).next()); return 1; }
int l_rng_range(lua_State* L) {
    ProcRng& r = checkRng(L, 1);
    const double a = luaL_checknumber(L, 2), b = luaL_checknumber(L, 3);
    lua_pushnumber(L, r.in(a, b));
    return 1;
}
int l_rng_below(lua_State* L) {
    ProcRng& r = checkRng(L, 1);
    lua_pushinteger(L, r.below(static_cast<int>(luaL_checkinteger(L, 2))));
    return 1;
}

// FLAT SHAPES (#191) lie in the plan at `at` (the frame's origin: x, y, z) facing up, or down when `down`; a profile's
// (x, y) are plan x and z.
MeshFrame optLevelFrame(lua_State* L, int idx) {
    const Vec3 at = optVec3Field(L, idx, "at", Vec3(0, 0, 0));
    const bool down = lua_istable(L, idx) && optBoolField(L, idx, "down", false);
    return MeshFrame::level(at.y, !down, Vec2(at.x, at.z));
}
// mesh.annulus(r_in, r_out, {sides = 32, from = 0, to = 2 pi, rings = 1, at, down, color}): r_in 0 a disc
int l_mesh_annulus(lua_State* L) {
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitAnnulus(*m, optLevelFrame(L, 3), luaL_checknumber(L, 1), luaL_checknumber(L, 2),
                             optVec3Field(L, 3, "color", Vec3(1, 1, 1)), optIntField(L, 3, "sides", 32), optNumField(L, 3, "from", 0.0),
                             optNumField(L, 3, "to", TAU), optIntField(L, 3, "rings", 1));
    pushMesh(L, m);
    return 1;
}
// mesh.band(outer, inner, {at, down, color}): the strip between two profiles paired point for point
int l_mesh_band(lua_State* L) {
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitBand(*m, optLevelFrame(L, 3), checkProfile(L, 1), checkProfile(L, 2), optVec3Field(L, 3, "color", Vec3(1, 1, 1)));
    pushMesh(L, m);
    return 1;
}
// mesh.fill(profile, {holes = {profile, ...}, at, down, color}): the profile laid flat and filled
int l_mesh_fill(lua_State* L) {
    std::vector<MeshProfile> holes;
    if (lua_istable(L, 2) && lua_getfield(L, 2, "holes") == LUA_TTABLE) {
        const lua_Integer n = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= n; ++i) {
            lua_geti(L, -1, i);
            holes.push_back(checkProfile(L, lua_gettop(L)));
            lua_pop(L, 1);
        }
    }
    if (lua_istable(L, 2)) lua_pop(L, 1);
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitFill(*m, optLevelFrame(L, 2), checkProfile(L, 1), optVec3Field(L, 2, "color", Vec3(1, 1, 1)), holes);
    pushMesh(L, m);
    return 1;
}
// mesh.skirt(profile, top, bottom, {inward = false, color}): a wall hung round a plan outline from y = top to bottom
int l_mesh_skirt(lua_State* L) {
    const double bottom = luaL_checknumber(L, 3);
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitSkirt(*m, checkProfile(L, 1).pts, luaL_checknumber(L, 2), [bottom](const Vec2&, const Vec2&) { return Vec2(bottom, bottom); },
                           optVec3Field(L, 4, "color", Vec3(1, 1, 1)), lua_istable(L, 4) && optBoolField(L, 4, "inward", false));
    pushMesh(L, m);
    return 1;
}

// --- the SHAPE KIT (MeshBuilder, the flora plan): organic and mineral forms from Lua ---
// mesh.icosphere(subdiv) -> unit icosphere
int l_mesh_icosphere(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::icosphere(static_cast<int>(luaL_optinteger(L, 1, 1)))));
    return 1;
}
// mesh.displace(mesh, {amp=0.2, freq=1.7, seed=0, center={0,0,0}}) -> lumps along the radius
int l_mesh_displace(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    Vec3 c(0, 0, 0);
    if (lua_istable(L, 2)) { lua_getfield(L, 2, "center"); if (lua_istable(L, -1)) c = checkVec3(L, -1); lua_pop(L, 1); }
    MeshBuilder::displaceNoise(*m, c, optField(L, 2, "amp", 0.2), optField(L, 2, "freq", 1.7), static_cast<uint32_t>(optField(L, 2, "seed", 0)));
    pushMesh(L, m);
    return 1;
}
// mesh.cut(mesh, normal, d, center={0,0,0}) -> clamped onto the plane: a crisp flat break
int l_mesh_cut(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    const Vec3 n = checkVec3(L, 2);
    const double d = luaL_checknumber(L, 3);
    const Vec3 c = lua_istable(L, 4) ? checkVec3(L, 4) : Vec3(0, 0, 0);
    MeshBuilder::cutByPlane(*m, c, n, d);
    pushMesh(L, m);
    return 1;
}
// mesh.facet(mesh, center={0,0,0}) -> flat faces wound outward (the low-poly look)
int l_mesh_facet(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::facet(*m, lua_istable(L, 2) ? checkVec3(L, 2) : Vec3(0, 0, 0));
    pushMesh(L, m);
    return 1;
}
// mesh.lean_normals(mesh, center, radii, t) -> normals leaned toward the ellipsoid's (a soft volume)
int l_mesh_lean_normals(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::leanNormals(*m, checkVec3(L, 2), checkVec3(L, 3), luaL_checknumber(L, 4));
    pushMesh(L, m);
    return 1;
}
// mesh.color_by(mesh, function(pos, normal) return {r,g,b} end) -> recoloured per vertex
int l_mesh_color_by(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    luaL_checktype(L, 2, LUA_TFUNCTION);
    for (Vertex& v : m->vertices) {
        lua_pushvalue(L, 2);
        pushVec3(L, v.position);
        pushVec3(L, v.normal);
        lua_call(L, 2, 1);
        v.color = checkVec3(L, -1);
        lua_pop(L, 1);
    }
    pushMesh(L, m);
    return 1;
}
// mesh.tube({points...}, {radii...}, sides=6, {colours...}?) -> a tapered generalized cylinder
int l_mesh_tube(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    luaL_checktype(L, 2, LUA_TTABLE);
    std::vector<Vec3> pts, cols;
    std::vector<double> radii;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 1)); i <= n; ++i) {
        lua_rawgeti(L, 1, i); pts.push_back(checkVec3(L, -1)); lua_pop(L, 1);
    }
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 2)); i <= n; ++i) {
        lua_rawgeti(L, 2, i); radii.push_back(luaL_checknumber(L, -1)); lua_pop(L, 1);
    }
    if (lua_istable(L, 4))
        for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 4)); i <= n; ++i) {
            lua_rawgeti(L, 4, i); cols.push_back(checkVec3(L, -1)); lua_pop(L, 1);
        }
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::tube(pts, radii, static_cast<int>(luaL_optinteger(L, 3, 6)), cols)));
    return 1;
}

// --- stylized.* : the flora recipes, callable from Lua (procgen/stylized_tree.h, stylized_rock.h,
// grass.h) -- so a species script, a level script or flora.lua composes with them.
// stylized.tree(seed, {shape="oak", height=8, crown_radius, clumps}) -> bark, canopy
int l_stylized_tree(lua_State* L) {
    StylizedTreeParams p;
    const uint32_t seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    if (lua_istable(L, 2)) {
        lua_getfield(L, 2, "shape");
        if (lua_isstring(L, -1) && !stylizedShapeFromName(lua_tostring(L, -1), p.shape)) luaL_error(L, "stylized.tree: unknown shape");
        lua_pop(L, 1);
        p.height = optField(L, 2, "height", p.height);
        p.crownRadius = optField(L, 2, "crown_radius", 0.0);
        p.clumps = static_cast<int>(optField(L, 2, "clumps", 0));
    }
    StylizedTree t = stylizedTree(seed, p);
    pushMesh(L, std::make_shared<RenderMesh>(std::move(t.bark)));
    pushMesh(L, std::make_shared<RenderMesh>(std::move(t.canopy)));
    return 2;
}
// real.tree(seed, {species="spruce", height}) -> bark, foliage (ADR-0129/0135): the real-tree generator
// (procgen/real_tree.h) from Lua; the foliage's uv run into the species' spray atlas (the loader's texture)
int l_real_tree(lua_State* L) {
    const uint32_t seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    RealSpecies sp = RealSpecies::Spruce;
    double height = 0.0;
    if (lua_istable(L, 2)) {
        lua_getfield(L, 2, "species");
        if (lua_isstring(L, -1) && !realSpeciesFromName(lua_tostring(L, -1), sp)) luaL_error(L, "real.tree: unknown species");
        lua_pop(L, 1);
        height = optField(L, 2, "height", 0.0);
    }
    RealTree t = realTree(sp, seed, height);
    pushMesh(L, std::make_shared<RenderMesh>(std::move(t.bark)));
    pushMesh(L, std::make_shared<RenderMesh>(std::move(t.foliage)));
    return 2;
}
// stylized.rock(seed, {family="boulder", stone="granite", size=1.5, moss}) -> mesh
int l_stylized_rock(lua_State* L) {
    StylizedRockParams p;
    const uint32_t seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    if (lua_istable(L, 2)) {
        lua_getfield(L, 2, "family");
        if (lua_isstring(L, -1) && !rockFamilyFromName(lua_tostring(L, -1), p.family)) luaL_error(L, "stylized.rock: unknown family");
        lua_pop(L, 1);
        lua_getfield(L, 2, "stone");
        if (lua_isstring(L, -1) && !rockMaterialFromName(lua_tostring(L, -1), p.material)) luaL_error(L, "stylized.rock: unknown stone");
        lua_pop(L, 1);
        p.size = optField(L, 2, "size", p.size);
        p.moss = optField(L, 2, "moss", p.moss);
    }
    pushMesh(L, std::make_shared<RenderMesh>(stylizedRock(seed, p)));
    return 1;
}
// stylized.grass(seed, {blades, height, width, radius, lean}) -> one clump
int l_stylized_grass(lua_State* L) {
    GrassClumpParams p;
    const uint32_t seed = static_cast<uint32_t>(luaL_checkinteger(L, 1));
    p.blades = static_cast<int>(optField(L, 2, "blades", p.blades));
    p.flowers = static_cast<int>(optField(L, 2, "flowers", p.flowers));   // ADR-0133: stems with heads
    p.petals = static_cast<int>(optField(L, 2, "petals", p.petals));
    p.flowerSize = optField(L, 2, "flower_size", p.flowerSize);
    p.height = optField(L, 2, "height", p.height);
    p.width = optField(L, 2, "width", p.width);
    p.radius = optField(L, 2, "radius", p.radius);
    p.lean = optField(L, 2, "lean", p.lean);
    pushMesh(L, std::make_shared<RenderMesh>(grassClump(seed, p)));
    return 1;
}

// --- lsystem.* : the grammar generator (ADR-0021 Phase B.1) ---

int l_lsystem_create(lua_State* L) {
    void* mem = lua_newuserdatauv(L, sizeof(LSystem), 0);
    new (mem) LSystem();
    luaL_setmetatable(L, kLSystemMt);
    return 1;
}
int l_lsystem_rule(lua_State* L) {              // sys:rule("F", "FF", weight?)
    LSystem& sys = checkLSystem(L, 1);
    const char* symbol = luaL_checkstring(L, 2);
    const char* replacement = luaL_checkstring(L, 3);
    double weight = luaL_optnumber(L, 4, 1.0);
    luaL_argcheck(L, symbol[0] != '\0', 2, "symbol must be a non-empty string");
    sys.rule(symbol[0], replacement, weight);
    lua_settop(L, 1);                           // return self, for chaining
    return 1;
}
int l_lsystem_expand(lua_State* L) {            // sys:expand(axiom, iters, seed?)
    LSystem& sys = checkLSystem(L, 1);
    const char* axiom = luaL_checkstring(L, 2);
    int iterations = static_cast<int>(luaL_checkinteger(L, 3));
    auto seed = static_cast<uint32_t>(luaL_optinteger(L, 4, 0));
    std::string out = sys.expand(axiom, iterations, seed);
    lua_pushlstring(L, out.data(), out.size());
    return 1;
}

// --- parametric L-system: scripts author the grammar (ADR-0030) ---

int l_lsystem_parametric(lua_State* L) {        // lsystem.parametric()
    void* mem = lua_newuserdatauv(L, sizeof(ParametricLSystem), 0);
    new (mem) ParametricLSystem();
    luaL_setmetatable(L, kPLSystemMt);
    return 1;
}
// sys:rule("A(l,w)", "F(l,w)[+(30)A(l*0.7,w*0.6)]", weight?) — successor params
// are arithmetic expressions over the predecessor's formals (+ - * /, parens).
int l_plsystem_rule(lua_State* L) {
    ParametricLSystem& sys = checkPLSystem(L, 1);
    const char* pred = luaL_checkstring(L, 2);
    const char* succ = luaL_checkstring(L, 3);
    double weight = luaL_optnumber(L, 4, 1.0);
    sys.rule(pred, succ, weight);
    lua_settop(L, 1);                           // return self, for chaining
    return 1;
}
// sys:expand("A(1.0,0.1)", iterations, seed?) -> module string (feeds tree.skin).
int l_plsystem_expand(lua_State* L) {
    ParametricLSystem& sys = checkPLSystem(L, 1);
    const char* axiom = luaL_checkstring(L, 2);
    int iters = static_cast<int>(luaL_checkinteger(L, 3));
    auto seed = static_cast<uint32_t>(luaL_optinteger(L, 4, 0));
    pushModules(L, sys.expand(axiom, iters, seed));
    return 1;
}

bool optBoolField(lua_State* L, int idx, const char* key, bool fallback) {
    idx = lua_absindex(L, idx);
    lua_getfield(L, idx, key);
    bool v = lua_isnil(L, -1) ? fallback : (lua_toboolean(L, -1) != 0);
    lua_pop(L, 1);
    return v;
}

// --- building.* : the split/shape grammar (ADR-0038 §2, ADR-0028 L1 grammar) ---

// Defined further down; needed here for the building style/colour fields.
Vec3 optVec3Field(lua_State* L, int idx, const char* key, Vec3 fallback);
std::string optStrField(lua_State* L, int idx, const char* key, const char* def);

}  // namespace

// top = "screen" | "sloped" | ... (buildings M2): the tower's top, emitTowerTop. Read for a plain building and
// again over a recipe's params, so a script can try every top on one tower.
// ATTACHED buildings: party = {{nx, nz, at}, ...} -- each a party line, its outward normal and offset
// dot(normal, point); back_door / fire_escape the rear's service door and steel stair.
static void readAttachedFields(lua_State* L, int idx, BuildingParams& p) {
    lua_getfield(L, idx, "party");
    if (lua_istable(L, -1)) {
        p.partyWalls = 0;
        const int n = static_cast<int>(lua_rawlen(L, -1));
        for (int i = 1; i <= n && p.partyWalls < 4; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) {
                Real v[5] = {0, 0, 0, 0, 0};   // nx, nz, at [, top storey [, door 1/0]] (cells.h)
                for (int j = 0; j < 5; ++j) {
                    lua_rawgeti(L, -1, j + 1);
                    v[j] = lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : (lua_isboolean(L, -1) && lua_toboolean(L, -1) ? Real(1) : Real(0));
                    lua_pop(L, 1);
                }
                const Vec2 nn(v[0], v[1]);
                if (nn.length() > 1e-6) {
                    p.partyN[p.partyWalls] = normalize(nn);
                    p.partyAt[p.partyWalls] = v[2];
                    p.partyTop[p.partyWalls] = static_cast<int16_t>(std::max(Real(0), v[3]));
                    if (v[4] != 0) p.partyDoors = static_cast<uint8_t>(p.partyDoors | (1u << p.partyWalls));
                    ++p.partyWalls;
                }
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    // big_box = 1..4 picks a big-box store's chain (warehouse club, electronics, home improvement, discount)
    if (p.bigBox) {
        const int chain = static_cast<int>(optField(L, idx, "big_box", 0.0));
        if (chain >= 1 && chain <= 4) dressBigBox(p, chain, p.seed);
    }
    // campus = 1 teaching hall, 2 library, 3 residence hall (the university's room plans)
    p.campus = static_cast<uint8_t>(std::clamp(static_cast<int>(optField(L, idx, "campus", p.campus)), 0, 3));
    // store_floors = n: the first n storeys over the ground are a department store (a mall's anchor: all of them);
    p.storeFloors = static_cast<uint8_t>(std::clamp(static_cast<int>(optField(L, idx, "store_floors", p.storeFloors)), 0, 255));
    // dine_floors = n: the top n storeys of its main tier are restaurant floors (a four-sided tower's: storeyUseOf)
    p.dineFloors = static_cast<uint8_t>(std::clamp(static_cast<int>(optField(L, idx, "dine_floors", p.dineFloors)), 0, 255));
    p.backDoor = optBoolField(L, idx, "back_door", p.backDoor);
    p.fireEscape = optBoolField(L, idx, "fire_escape", p.fireEscape);
}

// Where its stairs and lifts stand (circulation.h): stairs = "core" | "ends", lifts = "bank" | "facing".
static void readCirculationFields(lua_State* L, int idx, BuildingParams& p) {
    lua_getfield(L, idx, "stairs");
    if (lua_isstring(L, -1)) p.stairPlace = stairPlaceOf(lua_tostring(L, -1));
    lua_pop(L, 1);
    lua_getfield(L, idx, "lifts");
    if (lua_isstring(L, -1)) p.liftBanks = liftBanksOf(lua_tostring(L, -1));
    lua_pop(L, 1);
}

static void readTopField(lua_State* L, int idx, BuildingParams& p) {
    lua_getfield(L, idx, "top");
    if (lua_isstring(L, -1)) {
        static const char* names[15] = {"auto", "penthouse", "screen", "sloped", "faceted", "lantern", "frame",
                                        "antennas", "mast", "none", "dome", "spire", "vault", "aperture", "flared"};
        const std::string t = lua_tostring(L, -1);
        for (int i = 0; i < 15; ++i) if (t == names[i]) p.top = static_cast<uint8_t>(i);
    }
    lua_pop(L, 1);
    lua_getfield(L, idx, "helipad");   // true: a pad on the roof; false: never; unset: the tall-tower rule
    if (lua_isboolean(L, -1)) p.helipad = lua_toboolean(L, -1) ? 2 : 1;
    lua_pop(L, 1);
}


// Overlay variant: reads the table's fields ONTO `p`, leaving everything the
// table doesn't mention untouched — the style book applies recipe overrides
// through this, so a book entry of { roof = "hip" } changes only the roof.
BuildingParams readBuildingParamsOnto(lua_State* L, int idx, BuildingParams p) {
    if (lua_isnoneornil(L, idx)) return p;
    luaL_checktype(L, idx, LUA_TTABLE);
    p.floors        = static_cast<int>(optField(L, idx, "floors", p.floors));
    p.groundRetail  = optBoolField(L, idx, "ground_retail", p.groundRetail);
    p.floorHeight   = static_cast<Real>(optField(L, idx, "floor_height", p.floorHeight));
    p.groundHeight  = static_cast<Real>(optField(L, idx, "ground_height", p.groundHeight));
    p.bayWidth      = static_cast<Real>(optField(L, idx, "bay_width", p.bayWidth));
    p.windowInset   = static_cast<Real>(optField(L, idx, "window_inset", p.windowInset));
    p.walkableGround= optBoolField(L, idx, "walkable_ground", p.walkableGround);
    p.setbackEvery  = static_cast<Real>(optField(L, idx, "setback_every", p.setbackEvery));
    p.setbackFloors = static_cast<int>(optField(L, idx, "setback_floors", p.setbackFloors));
    p.parapet       = static_cast<Real>(optField(L, idx, "parapet", p.parapet));
    uint32_t seed   = static_cast<uint32_t>(optField(L, idx, "seed", 0));
    p.seed          = seed;

    // Massing: box | cylinder (round tower) | pagoda (tiered) — the "not every
    // building is a box" axis. A cylinder is its plan (luaBuildingPlan); a
    // pagoda's tiers are its floors (ADR-0270): `tiers` is another name for `floors`.
    std::string shp = optStrField(L, idx, "shape", "box");
    if (shp == "pagoda") {
        p.shape = BuildingShape::Pagoda;
        p.floors = static_cast<int>(optField(L, idx, "tiers", p.floors));
    }
    p.sides     = static_cast<int>(optField(L, idx, "sides", p.sides));
    p.pilasters = optBoolField(L, idx, "pilasters", p.pilasters);
    p.solidFacade = optBoolField(L, idx, "solid_facade", p.solidFacade);
    p.groundRetail = optBoolField(L, idx, "ground_retail", p.groundRetail);

    // Facade style: a named look picks the wall material + a seeded colour
    // (brick reds, concrete greys, glass curtain, ...). Fine knobs override it.
    std::string style = optStrField(L, idx, "style", "");
    if (style == "glass")          p.curtainWall = true;
    else if (style == "brick")    { p.wallPart = PartId::Brick;    p.wallColor = facadeColor(FacadeStyle::Brick, seed); }
    else if (style == "concrete") { p.wallPart = PartId::Concrete; p.wallColor = facadeColor(FacadeStyle::Concrete, seed); }
    else if (style == "stucco")   { p.wallPart = PartId::Stucco;   p.wallColor = facadeColor(FacadeStyle::Stucco, seed); }
    else if (style == "metal")    { p.wallPart = PartId::Metal;    p.wallColor = facadeColor(FacadeStyle::Metal, seed); }
    else if (style == "wood")     { p.wallPart = PartId::Siding;   p.wallColor = facadeColor(FacadeStyle::Wood, seed); }
    else if (style == "darkbrick"){ p.wallPart = PartId::Brick;    p.wallColor = facadeColor(FacadeStyle::DarkBrick, seed); }
    else if (style == "sandstone"){ p.wallPart = PartId::Stucco;   p.wallColor = facadeColor(FacadeStyle::Sandstone, seed); }
    else if (style == "painted")    p.wallColor = facadeColor(FacadeStyle::Painted, seed);
    p.curtainWall = optBoolField(L, idx, "curtain_wall", p.curtainWall);
    p.wallColor = optVec3Field(L, idx, "wall_color", p.wallColor);

    // Window ELEMENT knobs (building-grammar-plan.md P2) — the lab's dials:
    //   window_head = "flat" | "segmental" | "round"
    //   window_hood = "none" | "band" | "arch"
    //   lights_x / lights_y = pane grid; arch_rise; frame_width; quoins; sill
    // Defaults follow the style table (brick -> segmental arch + voussoirs...).
    if (style == "brick") {
        p.window.head = OpeningStyle::Head::Segmental;
        p.window.hood = OpeningStyle::Hood::Arch;
        p.window.lightsX = 2; p.window.lightsY = 2;
        p.quoins = true;
    } else if (style == "stucco") {
        p.window.head = OpeningStyle::Head::Round;
        p.window.hood = OpeningStyle::Hood::Arch;
        p.window.lightsX = 2; p.window.lightsY = 1;
        p.quoins = true;
    } else if (style == "concrete") {
        p.window.lightsX = 1; p.window.lightsY = 2;
    }
    std::string head = optStrField(L, idx, "window_head", "");
    if (head == "flat")           p.window.head = OpeningStyle::Head::Flat;
    else if (head == "segmental") p.window.head = OpeningStyle::Head::Segmental;
    else if (head == "round")     p.window.head = OpeningStyle::Head::Round;
    std::string hood = optStrField(L, idx, "window_hood", "");
    if (hood == "none")      p.window.hood = OpeningStyle::Hood::None;
    else if (hood == "band") p.window.hood = OpeningStyle::Hood::Band;
    else if (hood == "arch") p.window.hood = OpeningStyle::Hood::Arch;
    p.window.lightsX = static_cast<int>(optField(L, idx, "lights_x", p.window.lightsX));
    p.window.lightsY = static_cast<int>(optField(L, idx, "lights_y", p.window.lightsY));
    p.window.archRise = static_cast<Real>(optField(L, idx, "arch_rise", p.window.archRise));
    p.window.frameWidth = static_cast<Real>(optField(L, idx, "frame_width", p.window.frameWidth));
    p.quoins = optBoolField(L, idx, "quoins", p.quoins);
    p.window.sill = optBoolField(L, idx, "sill", p.window.sill);
    // Vehicle bays on the street face (fire stations, loading docks).
    p.groundBays = static_cast<int>(optField(L, idx, "ground_bays", p.groundBays));
    // Classical entrance elements + the dome rotunda (mesh-op vocabulary).
    p.portico = static_cast<int>(optField(L, idx, "portico", p.portico));
    p.entranceSteps = optBoolField(L, idx, "entrance_steps", p.entranceSteps);
    p.dome = optBoolField(L, idx, "dome", p.dome);
    // Roof form + street-aware retail (P3.c).
    std::string roof = optStrField(L, idx, "roof", "");
    if (roof == "flat")       p.roofStyle = BuildingParams::RoofStyle::Flat;
    else if (roof == "gable") p.roofStyle = BuildingParams::RoofStyle::Gable;
    else if (roof == "hip")   p.roofStyle = BuildingParams::RoofStyle::Hip;
    else if (roof == "sawtooth") p.roofStyle = BuildingParams::RoofStyle::Sawtooth;
    p.roofPitch = static_cast<Real>(optField(L, idx, "roof_pitch", p.roofPitch));
    p.retailStreetOnly = optBoolField(L, idx, "retail_street_only", p.retailStreetOnly);
    // The new element knobs: balconies / porch / chimney / spire / steeple /
    // parking decks / side vehicle bays (attached garages, loading docks).
    p.balconies = optBoolField(L, idx, "balconies", p.balconies);
    p.porch = optBoolField(L, idx, "porch", p.porch);
    p.chimney = optBoolField(L, idx, "chimney", p.chimney);
    p.spire = optBoolField(L, idx, "spire", p.spire);
    // The massing envelope (ADR-0086 point 5): envelope = "none" | "street_wall_setback",
    // base_floors, setback1, step_floors, step_depth, tower_frac, tower_floor.
    lua_getfield(L, idx, "envelope");
    if (lua_isstring(L, -1)) {
        const std::string e = lua_tostring(L, -1);
        using E = BuildingParams::Envelope;
        p.envelope = e == "street_wall_setback" ? E::StreetWallSetback
                   : e == "sky_exposure" ? E::SkyExposure
                   : e == "taper" ? E::Taper
                   : e == "slab" ? E::Slab
                   : e == "feathered" ? E::Feathered
                   : e == "twist" ? E::Twist
                   : e == "stack" ? E::Stack
                   : e == "bulge" ? E::Bulge
                   : e == "curves" ? E::Curves
                   : e == "wave" ? E::Wave
                   : e == "mesh" ? E::Mesh
                                  : E::None;
    }
    lua_pop(L, 1);
    p.baseFloors = static_cast<int>(optField(L, idx, "base_floors", p.baseFloors));
    p.setback1   = static_cast<Real>(optField(L, idx, "setback1", p.setback1));
    p.stepFloors = static_cast<int>(optField(L, idx, "step_floors", p.stepFloors));
    p.stepDepth  = static_cast<Real>(optField(L, idx, "step_depth", p.stepDepth));
    p.towerFrac  = static_cast<Real>(optField(L, idx, "tower_frac", p.towerFrac));
    p.towerFloor = static_cast<int>(optField(L, idx, "tower_floor", p.towerFloor));
    // NYC variety: sky_ratio (the plane's slope), taper_top, chamfer_top, feather_from, twist_deg, stack_shift;
    // the curtain style: glass = "auto"|"blue"|"green"|"bronze"|"smoke"|"silver"|"clear"|"gold"|"teal"|"copper",
    // mullions = "steel"|"bronze"|"black"|"silver"|"white", fins (every N bays, 0 none), curtain_bay (m),
    // spandrel (0 = floor-to-ceiling glass .. ~0.45 ribbon windows).
    p.skyRatio    = static_cast<Real>(optField(L, idx, "sky_ratio", p.skyRatio));
    p.taperTop    = static_cast<Real>(optField(L, idx, "taper_top", p.taperTop));
    p.chamferTop  = static_cast<Real>(optField(L, idx, "chamfer_top", p.chamferTop));
    p.featherFrom = static_cast<Real>(optField(L, idx, "feather_from", p.featherFrom));
    p.twistDeg    = static_cast<Real>(optField(L, idx, "twist_deg", p.twistDeg));
    p.stackShift  = static_cast<Real>(optField(L, idx, "stack_shift", p.stackShift));
    p.bulge       = static_cast<Real>(optField(L, idx, "bulge", p.bulge));
    p.lean        = static_cast<Real>(optField(L, idx, "lean", p.lean));
    p.wave        = static_cast<Real>(optField(L, idx, "wave", p.wave));
    p.waveLen     = static_cast<Real>(optField(L, idx, "wave_len", p.waveLen));
    p.massMesh    = static_cast<uint8_t>(optField(L, idx, "mass_mesh", p.massMesh));
    // THE SKIN (envelope.h, ADR-0178): skin = "floors" | "double" | "plates" | "both", skin_gap = metres
    lua_getfield(L, idx, "skin");
    if (lua_isstring(L, -1)) {
        const std::string sk = lua_tostring(L, -1);
        p.skin = sk == "double" ? 1 : sk == "plates" ? 2 : sk == "both" ? 3 : 0;
    } else if (lua_isnumber(L, -1)) {
        p.skin = static_cast<uint8_t>(lua_tointeger(L, -1));
    }
    lua_pop(L, 1);
    p.skinGap     = optField(L, idx, "skin_gap", p.skinGap);
    p.fins        = static_cast<uint8_t>(optField(L, idx, "fins", p.fins));
    p.diagrid     = static_cast<uint8_t>(optField(L, idx, "diagrid", p.diagrid));
    p.curtainBay  = static_cast<Real>(optField(L, idx, "curtain_bay", p.curtainBay));
    p.spandrelFrac = static_cast<Real>(optField(L, idx, "spandrel", p.spandrelFrac));
    lua_getfield(L, idx, "glass");
    if (lua_isstring(L, -1)) {
        static const char* names[10] = {"auto", "blue", "green", "bronze", "smoke", "silver", "clear", "gold",
                                        "teal", "copper"};
        const std::string g = lua_tostring(L, -1);
        for (int i = 0; i < 10; ++i) if (g == names[i]) p.glassTint = static_cast<uint8_t>(i);
    }
    lua_pop(L, 1);
    readTopField(L, idx, p);
    p.windowGroup = static_cast<uint8_t>(std::clamp(static_cast<int>(optField(L, idx, "window_group", p.windowGroup)), 1, 3));
    p.verticals = optBoolField(L, idx, "verticals", p.verticals);
    p.residential = optBoolField(L, idx, "residential", p.residential);   // apartments inside (buildings B)
    readAttachedFields(L, idx, p);
    lua_getfield(L, idx, "mullions");
    if (lua_isstring(L, -1)) {
        static const char* names[5] = {"steel", "bronze", "black", "silver", "white"};
        const std::string m = lua_tostring(L, -1);
        for (int i = 0; i < 5; ++i) if (m == names[i]) p.mullionTone = static_cast<uint8_t>(i);
    }
    lua_pop(L, 1);
    // The core (M5): core = "auto" | "never" | "always".
    lua_getfield(L, idx, "core");
    if (lua_isstring(L, -1)) {
        const std::string c = lua_tostring(L, -1);
        p.core = c == "never" ? 1 : c == "always" ? 2 : 0;
    }
    lua_pop(L, 1);
    readCirculationFields(L, idx, p);
    // The lighting spec (M4): crown = "auto"|"none"|"white"|"amber"|"blue"|"red"|"green"|"purple",
    // signage = true|false, uplights = true|false (absent = auto, the hash decides).
    lua_getfield(L, idx, "crown");
    if (lua_isstring(L, -1)) {
        const std::string c = lua_tostring(L, -1);
        static const char* names[8] = {"auto", "none", "white", "amber", "blue", "red", "green", "purple"};
        for (int i = 0; i < 8; ++i)
            if (c == names[i]) p.crown = static_cast<uint8_t>(i);
    }
    lua_pop(L, 1);
    lua_getfield(L, idx, "signage");
    if (lua_isboolean(L, -1)) p.signage = lua_toboolean(L, -1) ? 2 : 1;
    lua_pop(L, 1);
    lua_getfield(L, idx, "uplights");
    if (lua_isboolean(L, -1)) p.uplights = lua_toboolean(L, -1) ? 2 : 1;
    lua_pop(L, 1);
    p.steeple = optBoolField(L, idx, "steeple", p.steeple);
    p.parkingDecks = optBoolField(L, idx, "parking_decks", p.parkingDecks);
    p.sideBays = static_cast<int>(optField(L, idx, "side_bays", p.sideBays));
    return p;
}

BuildingParams readBuildingParams(lua_State* L, int idx) {
    return readBuildingParamsOnto(L, idx, BuildingParams{});
}

namespace {

// building.grow{ floors=, width=, depth=, seed=, ... } -> mesh
// Grows the split/shape-grammar building over a rectangular footprint and returns
// the merged mesh (per-vertex colours baked, so wall/glass/roof read on a single
// material). Lua authors the grammar params; the rewrite/emit loop stays in C++.
// The plan a Lua building grows on (ADR-0270: one massing path, growPlanBuilding): the width x depth rectangle
// centred on the origin, a cylinder's `sides`-gon inscribed in it, or a pagoda's square.
static Poly2 luaBuildingPlan(lua_State* L, int idx, const BuildingParams& p, Real width, Real depth) {
    const Poly2 rect = {{-width * 0.5, -depth * 0.5}, {width * 0.5, -depth * 0.5},
                        {width * 0.5, depth * 0.5}, {-width * 0.5, depth * 0.5}};
    if (p.shape == BuildingShape::Pagoda) {
        const Poly2 sq = pagodaPlan(rect, p.floors);
        if (sq.empty())
            luaL_error(L, "building: a %.1f x %.1f m footprint is too small for a pagoda of %d tiers (its top tier keeps a "
                       "stair: 18.8 m across for 3, 19.5 m for 5)", static_cast<double>(width), static_cast<double>(depth), p.floors);
        return sq;
    }
    if (lua_istable(L, idx) && optStrField(L, idx, "shape", "box") == "cylinder")
        return Section::ngon(std::max(6, p.sides), std::min(width, depth) * 0.5).tessellate();
    return rect;
}

int l_building_grow(lua_State* L) {
    BuildingParams p = readBuildingParams(L, 1);
    Real width = (lua_istable(L, 1)) ? static_cast<Real>(optField(L, 1, "width", 18.0)) : 18.0;
    Real depth = (lua_istable(L, 1)) ? static_cast<Real>(optField(L, 1, "depth", 14.0)) : 14.0;
    BuildingMesh bm = growPlanBuilding(luaBuildingPlan(L, 1, p, width, depth), p, 0.0);
    pushMesh(L, std::make_shared<RenderMesh>(bm.merged()));
    return 1;
}

// building.grow_parts{ ... } -> { {mesh=, part="brick"|"glass"|...}, ... }
// Like building.grow, but the parts keep their shape-grammar identity instead of
// being flattened into one vertex-coloured mesh — so a recipe can bind REAL
// materials per class (brick/concrete/stucco surfaces, reflective glass), the
// same way the city pipeline does (building-grammar-plan.md P2, lab feedback:
// "don't see materials on the surface of the building").
int l_building_grow_parts(lua_State* L) {
    BuildingParams p = readBuildingParams(L, 1);
    Real width = (lua_istable(L, 1)) ? static_cast<Real>(optField(L, 1, "width", 18.0)) : 18.0;
    Real depth = (lua_istable(L, 1)) ? static_cast<Real>(optField(L, 1, "depth", 14.0)) : 14.0;
    BuildingMesh bm = growPlanBuilding(luaBuildingPlan(L, 1, p, width, depth), p, 0.0);
    static const char* kPartNames[] = {"wall", "glass", "trim", "roof", "door",
                                       "ground", "detail", "brick", "concrete",
                                       "stucco", "metal", "wood",
                                       "siding", "path", "foliage"};
    lua_newtable(L);
    int n = 0;
    for (const RenderMesh& part : bm.parts) {
        if (part.vertices.empty()) continue;
        lua_newtable(L);
        pushMesh(L, std::make_shared<RenderMesh>(part));
        lua_setfield(L, -2, "mesh");
        const int mi = part.materialIndex;
        const char* name = (mi >= 0 && mi < static_cast<int>(sizeof(kPartNames)/sizeof(kPartNames[0])))
                               ? kPartNames[mi] : "wall";
        lua_pushstring(L, name);
        lua_setfield(L, -2, "part");
        lua_rawseti(L, -2, ++n);
    }
    return 1;
}

// building.grow_plan_parts{ plan = {{x,z}, ...}, setback = m, ... } -> parts
// The FLOORPLAN grammar (building-grammar-plan.md P3): the massing is the given
// closed polygon — the lot's own shape — optionally inset by `setback`, grown
// with the same elements as grow_parts and returned as named parts. Tiers via
// setback_floors/setback_every give the base/shaft/capital stack.
// Push a building's parts to Lua as { {part = "glass", mesh = ...}, ... } (named by PartId).
static int pushNamedParts(lua_State* L, const std::vector<RenderMesh>& partsIn) {
    // Every part by name, in PartId order (materialIndexFor is the ordinal); a draped slot keeps its base name.
    static const char* kPartNames[] = {"wall", "glass", "trim", "roof", "door",
                                       "ground", "detail", "brick", "concrete",
                                       "stucco", "metal", "wood",
                                       "siding", "path", "foliage", "vent", "utility", "fan", "shingle",
                                       "glass_lit", "interior", "interior_floor", "interior_tile",
                                       "interior_marble", "interior_carpet", "beacon", "beacon_glow",
                                       "beacon_haze", "lit_band", "glass_clear", "furniture",
                                       "furniture_wood", "furniture_fabric", "furniture_metal", "furniture_ceramic"};
    lua_newtable(L);
    int cnt = 0;
    for (const RenderMesh& part : partsIn) {
        if (part.vertices.empty()) continue;
        lua_newtable(L);
        pushMesh(L, std::make_shared<RenderMesh>(part));
        lua_setfield(L, -2, "mesh");
        const int mi = part.materialIndex;
        const char* name = (mi >= 0 && mi < static_cast<int>(sizeof(kPartNames) /
                                                             sizeof(kPartNames[0])))
                               ? kPartNames[mi] : "wall";
        lua_pushstring(L, name);
        lua_setfield(L, -2, "part");
        lua_rawseti(L, -2, ++cnt);
    }
    return 1;
}

// The arguments grow_plan_parts and grow_floor share: the params, the `plan` polygon (optionally inset by
// `setback`), and -- with recipe = "name" -- the architect's own recipe on that plan (seed, coreness), which sets
// `grown_floors` on the argument table.
static void readPlanAndRecipe(lua_State* L, BuildingParams& p, Poly2& plan) {
    p = readBuildingParams(L, 1);
    // recipe = "name": the architect's own recipe (seed, coreness 0..1), grown as a lot at the city would grow
    // it on this plan -- a lineup shows exactly what the city builds (NYC variety, 2026-09-30).
    lua_getfield(L, 1, "recipe");
    const std::string recipeName = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
    lua_pop(L, 1);
    lua_getfield(L, 1, "plan");
    if (lua_istable(L, -1)) {
        const int n = static_cast<int>(lua_rawlen(L, -1));
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) {
                lua_rawgeti(L, -1, 1);
                lua_rawgeti(L, -2, 2);
                plan.push_back(Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1)));
                lua_pop(L, 2);
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    const Real setback = static_cast<Real>(optField(L, 1, "setback", 0.0));
    if (setback > 0 && plan.size() >= 3) plan = inset(plan, setback);
    if (!recipeName.empty() && plan.size() >= 3) {
        const OBB2 ob = orientedBoundingBox(plan);
        BuildingRecipe rc;
        if (!architectRecipeByName(recipeName, static_cast<uint32_t>(optField(L, 1, "seed", 1.0)),
                                   static_cast<Real>(optField(L, 1, "coreness", 1.0)),
                                   2 * std::min(ob.half[0], ob.half[1]), area(plan), rc))
        {
            luaL_error(L, "building: unknown recipe '%s'", recipeName.c_str());   // raises; never returns
            return;
        }
        p = rc.params;
        p.openDoorway = true;
        readTopField(L, 1, p);   // a script may try another top on the recipe's tower
        readAttachedFields(L, 1, p);   // ...or stand it against its neighbours
        readCirculationFields(L, 1, p);   // ...or place its stairs and lifts apart
        lua_pushinteger(L, p.floors);   // the floors it grew (the slender cap applied), for the caller's label
        lua_setfield(L, 1, "grown_floors");
    }
}

// building.space_graph{ plan = {{x,z}, ...}, <params> | recipe = "name", seed = n, coreness = c, base_y = y, svg = true }
//   -> { storeys, modelled, entrance, roof, cells = { {kind, use, storey, top, x0, z0, x1, z1, free} ... },
//        portals = { {a, b (0 = the street), kind, storey, x, z} ... }, unreachable = { cell indices }, svg = "..." }
// THE SPACE GRAPH of a building (space_graph.h, issue #105) and its gate, from Lua: the same adapter the tests and the
// blueprint sheets use, so a recipe script can ask whether what it grew is walkable base to top. Cell and portal
// indices are 1-based; `svg = true` adds the blueprint sheet.
// A flag field: `name = true` or a non-zero number.
static bool flagField(lua_State* L, int idx, const char* name) {
    lua_getfield(L, idx, name);
    const bool on = lua_isboolean(L, -1) ? lua_toboolean(L, -1) != 0 : (lua_isnumber(L, -1) && lua_tonumber(L, -1) != 0);
    lua_pop(L, 1);
    return on;
}

int l_building_space_graph(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    if (plan.size() < 3) return luaL_error(L, "building.space_graph: `plan` needs three or more points");
    const SpaceGraph g = spaceGraphOf(plan, p, static_cast<Real>(optField(L, 1, "base_y", 0.0)));
    const std::vector<int> bad = unreachableCells(g);
    lua_newtable(L);
    lua_pushinteger(L, g.storeys); lua_setfield(L, -2, "storeys");
    lua_pushboolean(L, g.modelled); lua_setfield(L, -2, "modelled");
    lua_pushinteger(L, g.entrance + 1); lua_setfield(L, -2, "entrance");
    lua_pushinteger(L, g.roof + 1); lua_setfield(L, -2, "roof");
    lua_newtable(L);
    for (std::size_t i = 0; i < g.cells.size(); ++i) {
        const Cell& c = g.cells[i];
        Vec2 lo, hi;
        bounds(c.plan, lo, hi);
        lua_newtable(L);
        lua_pushstring(L, cellKindName(c.kind)); lua_setfield(L, -2, "kind");
        lua_pushstring(L, cellUseName(c.use)); lua_setfield(L, -2, "use");
        lua_pushinteger(L, c.k0); lua_setfield(L, -2, "storey");
        lua_pushinteger(L, c.k1); lua_setfield(L, -2, "top");
        lua_pushnumber(L, lo.x); lua_setfield(L, -2, "x0");
        lua_pushnumber(L, lo.y); lua_setfield(L, -2, "z0");
        lua_pushnumber(L, hi.x); lua_setfield(L, -2, "x1");
        lua_pushnumber(L, hi.y); lua_setfield(L, -2, "z1");
        lua_pushnumber(L, c.freeArea); lua_setfield(L, -2, "free");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "cells");
    lua_newtable(L);
    for (std::size_t i = 0; i < g.portals.size(); ++i) {
        const Portal& po = g.portals[i];
        lua_newtable(L);
        lua_pushinteger(L, po.a + 1); lua_setfield(L, -2, "a");
        lua_pushinteger(L, po.b < 0 ? 0 : po.b + 1); lua_setfield(L, -2, "b");
        lua_pushstring(L, portalKindName(po.kind)); lua_setfield(L, -2, "kind");
        lua_pushinteger(L, po.storey); lua_setfield(L, -2, "storey");
        lua_pushnumber(L, (po.p0.x + po.p1.x) * 0.5); lua_setfield(L, -2, "x");
        lua_pushnumber(L, (po.p0.y + po.p1.y) * 0.5); lua_setfield(L, -2, "z");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "portals");
    lua_newtable(L);
    for (std::size_t i = 0; i < bad.size(); ++i) { lua_pushinteger(L, bad[i] + 1); lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1)); }
    lua_setfield(L, -2, "unreachable");
    if (flagField(L, 1, "svg")) {
        const std::string svg = blueprintSvg(g, "building", bad);
        lua_pushlstring(L, svg.data(), svg.size());
        lua_setfield(L, -2, "svg");
    }
    return 1;
}

// building.mass{ plan = {{x,z}, ...}, <params> | recipe = "name", seed = n, coreness = c, slices = true }
//   -> { height, storeys, entries = { {storey, top, relation, varies, x0, z0, x1, z1} ... },
//        slices = { {storey, tier, plan = {{x,z}, ...}} ... } (with slices = true) }
// THE MASS (mass.h, mass_stack.h, issue #105 step 4): a building's stack -- its sections over storey ranges under
// their transforms (the envelopes: setbacks, the taper, a twist, slid modules) -- and the storey outlines it slices
// to, the same ones every grower reads. Indices are 1-based, storeys 0-based (0 = the ground).
int l_building_mass(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    if (plan.size() < 3) return luaL_error(L, "building.mass: `plan` needs three or more points");
    const Stack st = stackOf(plan, p);
    lua_newtable(L);
    lua_pushnumber(L, st.height()); lua_setfield(L, -2, "height");
    lua_pushinteger(L, st.floors + 1); lua_setfield(L, -2, "storeys");
    lua_newtable(L);
    for (std::size_t i = 0; i < st.entries.size(); ++i) {
        const StackEntry& e = st.entries[i];
        static const char* const kRel[] = {"nest", "flush", "support"};
        lua_newtable(L);
        lua_pushinteger(L, e.k0); lua_setfield(L, -2, "storey");
        lua_pushinteger(L, e.k1); lua_setfield(L, -2, "top");
        lua_pushstring(L, kRel[static_cast<int>(e.rel)]); lua_setfield(L, -2, "relation");
        lua_pushboolean(L, e.varies()); lua_setfield(L, -2, "varies");
        Vec2 lo(0, 0), hi(0, 0);
        const Poly2 outline = e.section.tessellate();
        if (outline.size() >= 3) bounds(outline, lo, hi);
        lua_pushnumber(L, lo.x); lua_setfield(L, -2, "x0");
        lua_pushnumber(L, lo.y); lua_setfield(L, -2, "z0");
        lua_pushnumber(L, hi.x); lua_setfield(L, -2, "x1");
        lua_pushnumber(L, hi.y); lua_setfield(L, -2, "z1");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "entries");
    if (flagField(L, 1, "slices")) {
        const std::vector<StoreyPlan> storeys = sliceStoreys(st, p);
        lua_newtable(L);
        for (std::size_t k = 0; k < storeys.size(); ++k) {
            lua_newtable(L);
            lua_pushinteger(L, static_cast<lua_Integer>(k)); lua_setfield(L, -2, "storey");
            lua_pushinteger(L, storeys[k].tier); lua_setfield(L, -2, "tier");
            lua_newtable(L);
            for (std::size_t i = 0; i < storeys[k].plan.size(); ++i) {
                lua_newtable(L);
                lua_pushnumber(L, storeys[k].plan[i].x); lua_rawseti(L, -2, 1);
                lua_pushnumber(L, storeys[k].plan[i].y); lua_rawseti(L, -2, 2);
                lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
            }
            lua_setfield(L, -2, "plan");
            lua_rawseti(L, -2, static_cast<lua_Integer>(k + 1));
        }
        lua_setfield(L, -2, "slices");
    }
    return 1;
}

// building.envelope{ plan = {...}, <params> | recipe = "name", skin = "double" | "plates" | "both", ... }
//   -> { skin = 0..3, floors = {{x,z}...} | nil, veil = { [storey] = {{x,z}...} }, plates = { [storey] = {{x,z}...} } }
// THE ENVELOPE (envelope.h, ADR-0178): the form as a skin round straight floors -- the floors inside it, the veil's
// outline per storey, the plates' per storey; `floors` nil when the form is the floors.
int l_building_envelope(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    if (plan.size() < 3) return luaL_error(L, "building.envelope: `plan` needs three or more points");
    auto pushPoly = [&](const Poly2& poly) {
        lua_newtable(L);
        for (std::size_t i = 0; i < poly.size(); ++i) {
            lua_newtable(L);
            lua_pushnumber(L, poly[i].x); lua_rawseti(L, -2, 1);
            lua_pushnumber(L, poly[i].y); lua_rawseti(L, -2, 2);
            lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
        }
    };
    auto pushPerStorey = [&](const std::vector<Poly2>& per) {
        lua_newtable(L);
        for (std::size_t k = 0; k < per.size(); ++k) {
            if (per[k].size() < 3) continue;
            pushPoly(per[k]);
            lua_rawseti(L, -2, static_cast<lua_Integer>(k));
        }
    };
    lua_newtable(L);
    lua_pushinteger(L, skinOf(p)); lua_setfield(L, -2, "skin");
    const Poly2 floors = skinFloorsPlan(plan, p);
    if (floors.size() >= 3) { pushPoly(floors); lua_setfield(L, -2, "floors"); }
    pushPerStorey(skinSlices(plan, p)); lua_setfield(L, -2, "veil");
    pushPerStorey(skinPlates(plan, p)); lua_setfield(L, -2, "plates");
    return 1;
}

// building.cells{ box = {{x,z}, {x,z}, {x,z}, {x,z}}, tubes = {nx, ny} | court = depth | ring = sides, depth = d, floors = {n, ...}, <params> | recipe = "name", ... }
//   -> { cells = { {x0, z0, x1, z1, floors, outer, connected, face_x, face_z, party, doors} ... },
//        adjacencies = { {a, b, top, openings} ... } }
// THE COMPLEX (cells.h, issue #105 step 5): a bundle of tubes on a box, their shared faces and the way into each.
int l_building_cells(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    Poly2 box;
    lua_getfield(L, 1, "box");
    if (lua_istable(L, -1)) {
        const int n = static_cast<int>(lua_rawlen(L, -1));
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); box.push_back(Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1))); lua_pop(L, 2); }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    if (box.size() != 4) {
        if (plan.size() < 3) return luaL_error(L, "building.cells: `box` needs four corners (or a `plan` to box)");
        const OBB2 ob = orientedBoundingBox(plan);
        box = {ob.center - ob.axis[0] * ob.half[0] - ob.axis[1] * ob.half[1], ob.center + ob.axis[0] * ob.half[0] - ob.axis[1] * ob.half[1],
               ob.center + ob.axis[0] * ob.half[0] + ob.axis[1] * ob.half[1], ob.center - ob.axis[0] * ob.half[0] + ob.axis[1] * ob.half[1]};
    }
    int nx = 2, ny = 2;
    lua_getfield(L, 1, "tubes");
    if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); nx = static_cast<int>(lua_tointeger(L, -2)); ny = static_cast<int>(lua_tointeger(L, -1)); lua_pop(L, 2); }
    lua_pop(L, 1);
    std::vector<int> floors;
    lua_getfield(L, 1, "floors");
    if (lua_istable(L, -1)) {
        const int n = static_cast<int>(lua_rawlen(L, -1));
        for (int i = 1; i <= n; ++i) { lua_rawgeti(L, -1, i); floors.push_back(static_cast<int>(lua_tointeger(L, -1))); lua_pop(L, 1); }
    }
    lua_pop(L, 1);
    const double court = optField(L, 1, "court", 0.0);   // court = <wing depth>: a courtyard block instead of tubes
    const double ringN = optField(L, 1, "ring", 0.0);    // ring = <sides> (with depth = d): a ring of cells on the box's inscribed polygon
    const double twins = optField(L, 1, "twins", 0.0);   // twins = <gap>: two towers along the box with a sky bridge (bridge = storey, bridge_w = width)
    const bool mallK = flagField(L, 1, "mall");           // mall = true: the American mall as the spine, big-box anchors, a garage (ADR-0180)
    Complex cx;
    if (mallK) {
        lua_getfield(L, 1, "garage");
        const bool withGarage = lua_isnil(L, -1) ? true : lua_toboolean(L, -1) != 0;
        lua_pop(L, 1);
        cx = mallComplex(box, Vec2(p.faceDir.x, p.faceDir.z), architectMallWings(p.seed).params, withGarage,
                         static_cast<Real>(optField(L, 1, "depth", 30.0)), p.seed);
    } else if (twins > 0) {
        cx = twinTowers(box, p, static_cast<Real>(twins), floors, static_cast<int>(optField(L, 1, "bridge", 0.0)), static_cast<Real>(optField(L, 1, "bridge_w", 4.5)));
    } else if (ringN >= 3) {
        const OBB2 ob = orientedBoundingBox(box);
        const Real R = std::min(ob.half[0], ob.half[1]);
        Poly2 ngon;
        for (int k = 0; k < static_cast<int>(ringN); ++k) {
            const Real a2 = 2.0 * 3.14159265358979323846 * (k + 0.5) / ringN;
            ngon.push_back(ob.center + ob.axis[0] * (std::cos(a2) * R) + ob.axis[1] * (std::sin(a2) * R));
        }
        cx = ringCells(ngon, p, static_cast<Real>(optField(L, 1, "depth", 12.0)), floors);
    } else {
        cx = court > 0 ? courtyardWings(box, p, static_cast<Real>(court), floors) : bundledTubes(box, p, nx, ny, floors);
    }
    lua_newtable(L);
    lua_newtable(L);
    for (std::size_t i = 0; i < cx.cells.size(); ++i) {
        const CellFrame& c = cx.cells[i];
        Vec2 lo(0, 0), hi(0, 0);
        if (c.plan.size() >= 3) bounds(c.plan, lo, hi);
        lua_newtable(L);
        lua_pushnumber(L, lo.x); lua_setfield(L, -2, "x0");
        lua_pushnumber(L, lo.y); lua_setfield(L, -2, "z0");
        lua_pushnumber(L, hi.x); lua_setfield(L, -2, "x1");
        lua_pushnumber(L, hi.y); lua_setfield(L, -2, "z1");
        lua_pushinteger(L, c.params.floors); lua_setfield(L, -2, "floors");
        lua_pushboolean(L, c.outerFace); lua_setfield(L, -2, "outer");
        lua_pushboolean(L, c.connected); lua_setfield(L, -2, "connected");
        lua_pushnumber(L, c.params.faceDir.x); lua_setfield(L, -2, "face_x");
        lua_pushnumber(L, c.params.faceDir.z); lua_setfield(L, -2, "face_z");
        lua_pushinteger(L, c.params.partyWalls); lua_setfield(L, -2, "party");
        lua_pushinteger(L, c.params.partyDoors); lua_setfield(L, -2, "doors");
        lua_pushinteger(L, c.params.links); lua_setfield(L, -2, "links");
        lua_pushstring(L, c.role.c_str()); lua_setfield(L, -2, "role");
        int openWalls = 0;
        for (int k = 0; k < c.params.partyWalls; ++k) if (c.params.partyOpenK1[k] >= c.params.partyOpenK0[k]) ++openWalls;
        lua_pushinteger(L, openWalls); lua_setfield(L, -2, "open_walls");
        if (c.params.links > 0) {
            lua_pushinteger(L, c.params.linkStorey[0]); lua_setfield(L, -2, "link_storey");
            lua_pushnumber(L, c.params.linkLen[0]); lua_setfield(L, -2, "link_len");
        }
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "cells");
    lua_newtable(L);
    for (std::size_t i = 0; i < cx.bridges.size(); ++i) {
        const Bridge& br = cx.bridges[i];
        lua_newtable(L);
        lua_pushinteger(L, br.a + 1); lua_setfield(L, -2, "a");
        lua_pushinteger(L, br.b + 1); lua_setfield(L, -2, "b");
        lua_pushinteger(L, br.storey); lua_setfield(L, -2, "storey");
        lua_pushnumber(L, br.width); lua_setfield(L, -2, "width");
        lua_pushnumber(L, br.span); lua_setfield(L, -2, "span");
        lua_pushboolean(L, br.placed); lua_setfield(L, -2, "placed");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "bridges");
    lua_newtable(L);
    for (std::size_t i = 0; i < cx.adj.size(); ++i) {
        const Adjacency& ad = cx.adj[i];
        lua_newtable(L);
        lua_pushinteger(L, ad.a + 1); lua_setfield(L, -2, "a");
        lua_pushinteger(L, ad.b + 1); lua_setfield(L, -2, "b");
        lua_pushinteger(L, ad.k1); lua_setfield(L, -2, "top");
        lua_pushinteger(L, static_cast<lua_Integer>(ad.openings.size())); lua_setfield(L, -2, "openings");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "adjacencies");
    return 1;
}

// building.circulation{ plan = {{x,z}, ...}, <params> | recipe = "name", seed = n, coreness = c }
//   -> { valid, x0, z0, x1, z1 (the block), sky_lobby (0 = none),
//        shafts = { {kind, x0, z0, x1, z1, storey, top, door_x, door_z, door_w, bank (0 = none)} ... },
//        banks = { {shafts = {indices}, lobby_edge} ... }, zones = { {bank, storey, top} ... } }
// THE CIRCULATION of a building (circulation.h, issue #105 step 3): its shafts, banks and zones as the preset lays
// them out -- the same plan the core emitters, the elevator and the space graph read. Indices are 1-based.
int l_building_circulation(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    if (plan.size() < 3) return luaL_error(L, "building.circulation: `plan` needs three or more points");
    const CirculationPlan c = circulationFor(plan, p, entranceEdgeFor(plan, p));
    lua_newtable(L);
    lua_pushboolean(L, c.valid); lua_setfield(L, -2, "valid");
    auto box = [&](const Poly2& poly) {
        Vec2 lo(0, 0), hi(0, 0);
        if (poly.size() >= 3) bounds(poly, lo, hi);
        lua_pushnumber(L, lo.x); lua_setfield(L, -2, "x0");
        lua_pushnumber(L, lo.y); lua_setfield(L, -2, "z0");
        lua_pushnumber(L, hi.x); lua_setfield(L, -2, "x1");
        lua_pushnumber(L, hi.y); lua_setfield(L, -2, "z1");
    };
    if (c.valid) box(c.rect());
    lua_pushinteger(L, c.skyLobby + 1); lua_setfield(L, -2, "sky_lobby");
    lua_newtable(L);
    for (std::size_t i = 0; i < c.shafts.size(); ++i) {
        const Shaft& s = c.shafts[i];
        static const char* const kKind[] = {"hoistway", "stair", "service", "scenic", "escalator", "ramp", "vomitory"};
        lua_newtable(L);
        lua_pushstring(L, kKind[static_cast<int>(s.kind)]); lua_setfield(L, -2, "kind");
        box(s.rect());
        lua_pushinteger(L, s.k0); lua_setfield(L, -2, "storey");
        lua_pushinteger(L, s.k1); lua_setfield(L, -2, "top");
        const Vec2 df = s.doorFoot();
        lua_pushnumber(L, df.x); lua_setfield(L, -2, "door_x");
        lua_pushnumber(L, df.y); lua_setfield(L, -2, "door_z");
        lua_pushnumber(L, s.doorW); lua_setfield(L, -2, "door_w");
        lua_pushinteger(L, s.bank + 1); lua_setfield(L, -2, "bank");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "shafts");
    lua_newtable(L);
    for (std::size_t i = 0; i < c.banks.size(); ++i) {
        const Bank& b = c.banks[i];
        lua_newtable(L);
        lua_newtable(L);
        for (std::size_t j = 0; j < b.shafts.size(); ++j) { lua_pushinteger(L, b.shafts[j] + 1); lua_rawseti(L, -2, static_cast<lua_Integer>(j + 1)); }
        lua_setfield(L, -2, "shafts");
        lua_pushinteger(L, static_cast<lua_Integer>(b.lobbyEdge) + 1); lua_setfield(L, -2, "lobby_edge");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "banks");
    lua_newtable(L);
    for (std::size_t i = 0; i < c.zones.size(); ++i) {
        const Zone& z = c.zones[i];
        lua_newtable(L);
        lua_pushinteger(L, z.bank + 1); lua_setfield(L, -2, "bank");
        lua_pushinteger(L, z.k0); lua_setfield(L, -2, "storey");
        lua_pushinteger(L, z.k1); lua_setfield(L, -2, "top");
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "zones");
    return 1;
}

// building.section{ rect = {w, d} | ngon = {n, r} | lot = {{x,z}, ...}, centre = {x, z}, inset = d,
//                   chamfer = {corner, c}, notch = {edge, a0, a1, depth}, subtract = { rect = {w, d} | ngon = {n, r}, centre = {x, z} },
//                   rounded = r, tol = t }
//   -> { plan = {{x,z}, ...}, edges = n }   (rounded: every corner a quarter arc of radius r, tessellated within tol)
// THE SECTION (section.h, issue #105 step 2a): a building outline as edges -- the rectangle, the drum's n-gon, a
// lot's plan -- offset by `inset`, tessellated to the plan every other building word takes.
int l_building_section(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    Vec2 centre(0, 0);
    lua_getfield(L, 1, "centre");
    if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); centre = Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1)); lua_pop(L, 2); }
    lua_pop(L, 1);
    Section s;
    lua_getfield(L, 1, "rect");
    if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); s = Section::rect(lua_tonumber(L, -2), lua_tonumber(L, -1), centre); lua_pop(L, 2); }
    lua_pop(L, 1);
    lua_getfield(L, 1, "ngon");
    if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); s = Section::ngon(static_cast<int>(lua_tointeger(L, -2)), lua_tonumber(L, -1), centre); lua_pop(L, 2); }
    lua_pop(L, 1);
    lua_getfield(L, 1, "lot");
    if (lua_istable(L, -1)) {
        Poly2 plan;
        const int n = static_cast<int>(lua_rawlen(L, -1));
        for (int i = 1; i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); plan.push_back(Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1))); lua_pop(L, 2); }
            lua_pop(L, 1);
        }
        s = Section::fromLot(plan);
    }
    lua_pop(L, 1);
    if (s.empty()) return luaL_error(L, "building.section: give rect = {w, d}, ngon = {n, r} or lot = {{x,z}, ...}");
    const Real inset = static_cast<Real>(optField(L, 1, "inset", 0.0));
    if (inset != 0.0) s = s.offset(inset);
    // the surgery, in this order: a chamfer, a notch, a subtraction (each a table), then the rounding
    lua_getfield(L, 1, "chamfer");
    if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); s = s.chamfer(static_cast<std::size_t>(lua_tointeger(L, -2)), lua_tonumber(L, -1)); lua_pop(L, 2); }
    lua_pop(L, 1);
    lua_getfield(L, 1, "notch");
    if (lua_istable(L, -1)) {
        lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); lua_rawgeti(L, -3, 3); lua_rawgeti(L, -4, 4);
        s = s.notch(static_cast<std::size_t>(lua_tointeger(L, -4)), lua_tonumber(L, -3), lua_tonumber(L, -2), lua_tonumber(L, -1));
        lua_pop(L, 4);
    }
    lua_pop(L, 1);
    lua_getfield(L, 1, "subtract");   // { rect = {w, d}, centre = {x, z} } or { ngon = {n, r}, centre = {x, z} }
    if (lua_istable(L, -1)) {
        Vec2 c2(0, 0);
        lua_getfield(L, -1, "centre");
        if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); c2 = Vec2(lua_tonumber(L, -2), lua_tonumber(L, -1)); lua_pop(L, 2); }
        lua_pop(L, 1);
        Section cut;
        lua_getfield(L, -1, "rect");
        if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); cut = Section::rect(lua_tonumber(L, -2), lua_tonumber(L, -1), c2); lua_pop(L, 2); }
        lua_pop(L, 1);
        lua_getfield(L, -1, "ngon");
        if (lua_istable(L, -1)) { lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2); cut = Section::ngon(static_cast<int>(lua_tointeger(L, -2)), lua_tonumber(L, -1), c2); lua_pop(L, 2); }
        lua_pop(L, 1);
        if (!cut.empty()) s = s.subtract(cut);
    }
    lua_pop(L, 1);
    const Real roundedR = static_cast<Real>(optField(L, 1, "rounded", 0.0));   // corner radius: arcs
    if (roundedR > 0.0) s = s.rounded(roundedR);
    const Poly2 plan = s.tessellate(static_cast<Real>(optField(L, 1, "tol", 0.25)));
    lua_newtable(L);
    lua_newtable(L);
    for (std::size_t i = 0; i < plan.size(); ++i) {
        lua_newtable(L);
        lua_pushnumber(L, plan[i].x); lua_rawseti(L, -2, 1);
        lua_pushnumber(L, plan[i].y); lua_rawseti(L, -2, 2);
        lua_rawseti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "plan");
    lua_pushinteger(L, static_cast<lua_Integer>(s.outer.size())); lua_setfield(L, -2, "edges");
    return 1;
}

int l_building_grow_plan_parts(lua_State* L) {
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    BuildingMesh bm = growPlanBuilding(plan, p);
    return pushNamedParts(L, bm.parts);
}

// building.grow_floor{ plan = ..., recipe = "condo_tower" | params..., storey = k, cutaway = 2.6 } -> parts
// ONE STOREY'S INTERIOR (buildings B, the floor lab): the rooms, walls, floors and the furniture (expanded from its
// placements into the finish parts), the storey's floor at y = 0, everything above `cutaway` metres dropped so a
// camera sees the plan from above. The review tool for the apartment and office plans.
int l_building_grow_floor(lua_State* L) {
    BuildingParams p;
    Poly2 plan;
    readPlanAndRecipe(L, p, plan);
    if (plan.size() < 3) return luaL_error(L, "building.grow_floor: needs a plan");
    const std::vector<StoreyPlan> sps = storeyPlans(plan, p);
    const int k = std::clamp(static_cast<int>(optField(L, 1, "storey", 1.0)), 0, static_cast<int>(sps.size()) - 1);
    const Real cut = static_cast<Real>(optField(L, 1, "cutaway", 2.6));
    p.openDoorway = true;
    ensureFurnitureLibraryLoaded();   // the rooms are furnished from furniture_rooms.lua (M3b)
    BuildingMesh bm = growInterior(plan, p, 0.0, nullptr, k, k + 1);
    const Real y0 = sps[static_cast<std::size_t>(k)].y0;
    // The furniture, into its finish parts.
    static const PartId kFinish[kFurnMatCount] = {PartId::FurnitureWood, PartId::FurnitureFabric, PartId::Furniture,
                                                  PartId::FurnitureMetal, PartId::FurnitureCeramic, PartId::LitBand};
    std::vector<RenderMesh> parts = bm.parts;
    auto partFor = [&](PartId id) -> RenderMesh& {
        for (RenderMesh& m : parts) if (m.materialIndex == static_cast<int>(id)) return m;
        parts.emplace_back();
        parts.back().materialIndex = static_cast<int>(id);
        return parts.back();
    };
    for (const PlacedPiece& pp : bm.furniture) {
        const FurniturePiece& kit = furniturePiece(static_cast<Piece>(pp.piece), pp.variant);
        for (int f = 0; f < kFurnMatCount; ++f) {
            const RenderMesh& m = kit.mesh[static_cast<std::size_t>(f)];
            if (m.vertices.empty()) continue;
            RenderMesh t = m;
            MeshBuilder::transform(t, pp.xform);
            MeshBuilder::append(partFor(kFinish[f]), t);
        }
    }
    // Down to the storey's floor; drop what is above the cut.
    for (RenderMesh& m : parts) {
        for (Vertex& v : m.vertices) v.position.y -= y0;
        std::vector<uint32_t> keep;
        for (std::size_t i = 0; i + 2 < m.indices.size(); i += 3) {
            const Real lo = std::min({m.vertices[m.indices[i]].position.y, m.vertices[m.indices[i + 1]].position.y,
                                      m.vertices[m.indices[i + 2]].position.y});
            if (lo > cut) continue;
            keep.insert(keep.end(), {m.indices[i], m.indices[i + 1], m.indices[i + 2]});
        }
        m.indices.swap(keep);
    }
    return pushNamedParts(L, parts);
}

// building.height{...} -> number : the grown height in metres (no mesh). Cheap
// query for layout code that places a building before committing geometry.
int l_building_height(lua_State* L) {
    BuildingParams p = readBuildingParams(L, 1);
    lua_pushnumber(L, growPlanBuilding(luaBuildingPlan(L, 1, p, 18.0, 14.0), p, 0.0).height);
    return 1;
}

// Read an optional {x,y,z} field; fall back if absent/not a table.
Vec3 optVec3Field(lua_State* L, int idx, const char* key, Vec3 fallback) {
    idx = lua_absindex(L, idx);
    if (!lua_istable(L, idx)) return fallback;   // (no options table at all)
    lua_getfield(L, idx, key);
    Vec3 v = lua_istable(L, -1) ? checkVec3(L, -1) : fallback;
    lua_pop(L, 1);
    return v;
}

// --- streetfurniture.* : the street-kit props as tunable Lua recipes (ADR-0042).
// Each wraps the SAME C++ builder the city uses, so exposing a part never forks
// its geometry — Lua only sets the params; the build stays in C++.

// streetfurniture.lamp{ height=, pole_radius=, head_size={x,y,z},
//   pole_color={r,g,b}, head_color={r,g,b} } -> mesh (built at the origin).
// furniture.piece{ name = "office_chair", variant = 0 } -> { {part = "furniture_fabric", mesh = ...}, ...,
// size = {w, h, d} }. THE FURNITURE KIT (buildings M4b, procgen/furniture_kit.h): a modelled piece by name, one
// mesh per finish -- the part names a script maps to its materials. Piece space: x across, z out from the wall,
// y up. furniture.pieces() lists the names.
int l_furniture_piece(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    const std::string name = optStrField(L, 1, "name", "desk");
    Piece pc;
    if (!furniturePieceByName(name, pc)) return luaL_error(L, "furniture.piece: unknown piece '%s'", name.c_str());
    const uint32_t variant = static_cast<uint32_t>(optField(L, 1, "variant", 0.0));
    const FurniturePiece& fp = furniturePiece(pc, variant);
    static const char* kMatParts[kFurnMatCount] = {"furniture_wood", "furniture_fabric", "furniture",
                                                   "furniture_metal", "furniture_ceramic", "lit_band"};
    lua_newtable(L);
    int n = 0;
    for (int k = 0; k < kFurnMatCount; ++k) {
        if (fp.mesh[static_cast<std::size_t>(k)].vertices.empty()) continue;
        lua_newtable(L);
        pushMesh(L, std::make_shared<RenderMesh>(fp.mesh[static_cast<std::size_t>(k)]));
        lua_setfield(L, -2, "mesh");
        lua_pushstring(L, kMatParts[k]);
        lua_setfield(L, -2, "part");
        lua_rawseti(L, -2, ++n);
    }
    lua_newtable(L);
    lua_pushnumber(L, fp.size.x); lua_rawseti(L, -2, 1);
    lua_pushnumber(L, fp.size.y); lua_rawseti(L, -2, 2);
    lua_pushnumber(L, fp.size.z); lua_rawseti(L, -2, 3);
    lua_setfield(L, -2, "size");
    return 1;
}
// furniture.uses{ name = "sofa", variant = 0 } -> { { verb = "sit", label = "", eye = {x, y, z}, look = {x, y, z},
// exit = {x, y, z} }, ... }: how a body uses a kit piece, as the furniture library describes it
// (assets/scripts/furniture_library.lua: its verbs, those this build of the piece has), in PIECE space. Empty for a
// piece with no description. What prop_models.lua turns into a model's seat markers, so a kit piece stamped as a
// prefab is sat on from the one description (#191, "One catalog").
int l_furniture_uses(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    const std::string name = optStrField(L, 1, "name", "desk");
    Piece pc;
    if (!furniturePieceByName(name, pc)) return luaL_error(L, "furniture.uses: unknown piece '%s'", name.c_str());
    const uint32_t variant = static_cast<uint32_t>(optField(L, 1, "variant", 0.0));
    ensureFurnitureLibraryLoaded();
    lua_newtable(L);
    const FurnitureAsset* asset = FurnitureLibrary::global().find(pc);
    if (asset == nullptr) return 1;
    auto pushVec = [&](const Vec3& v, const char* key) {
        lua_newtable(L);
        lua_pushnumber(L, v.x); lua_rawseti(L, -2, 1);
        lua_pushnumber(L, v.y); lua_rawseti(L, -2, 2);
        lua_pushnumber(L, v.z); lua_rawseti(L, -2, 3);
        lua_setfield(L, -2, key);
    };
    int n = 0;
    for (const FurnVerb& v : asset->verbs) {
        if (!verbOnPiece(*asset, v, variant)) continue;
        lua_newtable(L);
        lua_pushstring(L, verbName(v.verb)); lua_setfield(L, -2, "verb");
        lua_pushstring(L, v.label.c_str()); lua_setfield(L, -2, "label");
        pushVec(v.eye, "eye");
        pushVec(v.look, "look");
        pushVec(v.exit, "exit");
        lua_rawseti(L, -2, ++n);
    }
    return 1;
}

// furniture.anchors{ name = "nightstand", variant = 0 } -> { { id = "top", at = {x, y, z}, w = 0.3, d = 0.3 }, ... }: the
// surfaces of a kit piece that take small things, as the furniture library describes them, in PIECE space. What
// prop_models.lua turns into a model's SLOT markers, so a kit piece stamped as a prefab holds things where the city's
// own planner stands them (#191, "One catalog").
int l_furniture_anchors(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    const std::string name = optStrField(L, 1, "name", "desk");
    Piece pc;
    if (!furniturePieceByName(name, pc)) return luaL_error(L, "furniture.anchors: unknown piece '%s'", name.c_str());
    ensureFurnitureLibraryLoaded();
    lua_newtable(L);
    const FurnitureAsset* asset = FurnitureLibrary::global().find(pc);
    if (asset == nullptr) return 1;
    int n = 0;
    for (const FurnAnchor& a : asset->anchors) {
        lua_newtable(L);
        lua_pushstring(L, a.id.c_str()); lua_setfield(L, -2, "id");
        lua_newtable(L);
        lua_pushnumber(L, a.at.x); lua_rawseti(L, -2, 1);
        lua_pushnumber(L, a.at.y); lua_rawseti(L, -2, 2);
        lua_pushnumber(L, a.at.z); lua_rawseti(L, -2, 3);
        lua_setfield(L, -2, "at");
        lua_pushnumber(L, a.w); lua_setfield(L, -2, "w");
        lua_pushnumber(L, a.d); lua_setfield(L, -2, "d");
        lua_rawseti(L, -2, ++n);
    }
    return 1;
}

int l_furniture_pieces(lua_State* L) {
    lua_newtable(L);
    for (int i = 0; i < kPieceCount; ++i) {
        lua_pushstring(L, furniturePieceName(static_cast<Piece>(i)));
        lua_rawseti(L, -2, i + 1);
    }
    return 1;
}

int l_furniture_lamp(lua_State* L) {
    LampParams p;
    if (lua_istable(L, 1)) {
        p.height     = static_cast<Real>(optField(L, 1, "height", p.height));
        p.poleRadius = static_cast<Real>(optField(L, 1, "pole_radius", p.poleRadius));
        p.headSize   = optVec3Field(L, 1, "head_size", p.headSize);
        p.poleColor  = optVec3Field(L, 1, "pole_color", p.poleColor);
        p.headColor  = optVec3Field(L, 1, "head_color", p.headColor);
    }
    pushMesh(L, std::make_shared<RenderMesh>(streetLamp(p)));
    return 1;
}

// streetfurniture.traffic_signal{ pole_height=, arm_length=, arm_height=,
//   pole_color={r,g,b}, housing_color={r,g,b} } -> mesh (origin, facing +Z).
int l_furniture_traffic_signal(lua_State* L) {
    SignalParams p;
    if (lua_istable(L, 1)) {
        p.poleHeight   = static_cast<Real>(optField(L, 1, "pole_height", p.poleHeight));
        p.armLength    = static_cast<Real>(optField(L, 1, "arm_length", p.armLength));
        p.armHeight    = static_cast<Real>(optField(L, 1, "arm_height", p.armHeight));
        p.poleColor    = optVec3Field(L, 1, "pole_color", p.poleColor);
        p.housingColor = optVec3Field(L, 1, "housing_color", p.housingColor);
    }
    pushMesh(L, std::make_shared<RenderMesh>(trafficSignalProto(p)));
    return 1;
}

// --- scope.* : the split/shape-grammar op-vocabulary (ADR-0042 Phase 2) -------
// A Scope is an oriented box; split/divide/inset subdivide it and box/shell emit
// geometry. This is the spatial-subdivision core of the grammar (shape_grammar.h)
// exposed so Lua can author arbitrary props and facade details, not just whole
// buildings. The ops wrap the same C++ the building grammar uses.
constexpr const char* kScopeMt = "engine.procgen.Scope";

void pushScope(lua_State* L, const Scope& s) {
    void* mem = lua_newuserdatauv(L, sizeof(Scope), 0);
    new (mem) Scope(s);
    luaL_setmetatable(L, kScopeMt);
}
Scope& checkScope(lua_State* L, int idx) {
    return *static_cast<Scope*>(luaL_checkudata(L, idx, kScopeMt));
}
int scopeGc(lua_State* L) {
    static_cast<Scope*>(lua_touserdata(L, 1))->~Scope();
    return 0;
}

// An axis argument: a number 0/1/2, or "x"/"y"/"z" (== right/up/forward, also
// spelled "right"/"up"/"forward"). Matches the C++ scope frame.
int checkAxis(lua_State* L, int idx) {
    if (lua_type(L, idx) == LUA_TSTRING) {
        const char* s = lua_tostring(L, idx);
        switch (s[0]) {
            case 'x': case 'r': return 0;
            case 'y': case 'u': return 1;
            case 'z': case 'f': return 2;
            default: return luaL_error(L, "axis must be x/y/z (right/up/forward)");
        }
    }
    int a = static_cast<int>(luaL_checkinteger(L, idx));
    luaL_argcheck(L, a >= 0 && a <= 2, idx, "axis must be 0..2");
    return a;
}

// Push a vector of scopes as a 1-based Lua array.
void pushScopeArray(lua_State* L, const std::vector<Scope>& parts) {
    lua_createtable(L, static_cast<int>(parts.size()), 0);
    for (std::size_t i = 0; i < parts.size(); ++i) {
        pushScope(L, parts[i]);
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
}

Vec3 optColor(lua_State* L, int idx) {
    return lua_istable(L, idx) ? checkVec3(L, idx) : Vec3(0.8, 0.8, 0.8);
}

// scope{ origin = {x,y,z}, size = {x,y,z} } -> Scope (axis-aligned; the axes
// default to world right/up/forward, origin is the box's min corner).
int l_scope(lua_State* L) {
    Scope s;
    if (lua_istable(L, 1)) {
        s.origin = optVec3Field(L, 1, "origin", s.origin);
        s.size   = optVec3Field(L, 1, "size", s.size);
    }
    pushScope(L, s);
    return 1;
}

int l_scope_corner(lua_State* L) {
    Scope& s = checkScope(L, 1);
    pushVec3(L, s.corner(luaL_checknumber(L, 2), luaL_checknumber(L, 3),
                         luaL_checknumber(L, 4)));
    return 1;
}
int l_scope_center(lua_State* L) {
    pushVec3(L, checkScope(L, 1).center());
    return 1;
}
int l_scope_size(lua_State* L) {
    pushVec3(L, checkScope(L, 1).size);
    return 1;
}
// s:split(axis, {a, b, ...}) -> {Scope}. A negative size means "repeat |size| to
// fill" (the grammar's repeat-divide), matching splitScope.
int l_scope_split(lua_State* L) {
    Scope& s = checkScope(L, 1);
    int axis = checkAxis(L, 2);
    luaL_checktype(L, 3, LUA_TTABLE);
    std::vector<Real> sizes;
    lua_Integer n = luaL_len(L, 3);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 3, i);
        sizes.push_back(static_cast<Real>(luaL_checknumber(L, -1)));
        lua_pop(L, 1);
    }
    pushScopeArray(L, splitScope(s, axis, sizes));
    return 1;
}
// s:divide(axis, target) -> {Scope}: N≈(extent/target) equal cells (repeatScope).
int l_scope_divide(lua_State* L) {
    Scope& s = checkScope(L, 1);
    int axis = checkAxis(L, 2);
    Real target = static_cast<Real>(luaL_checknumber(L, 3));
    pushScopeArray(L, repeatScope(s, axis, target));
    return 1;
}
int l_scope_inset(lua_State* L) {
    Scope& s = checkScope(L, 1);
    pushScope(L, insetScope(s, static_cast<Real>(luaL_checknumber(L, 2))));
    return 1;
}
// s:box(color) -> mesh : the six faces of the scope as a solid box.
int l_scope_box(lua_State* L) {
    Scope& s = checkScope(L, 1);
    BuildingMesh bm;
    emitBox(bm, s, PartId::Wall, optColor(L, 2));
    pushMesh(L, std::make_shared<RenderMesh>(bm.merged()));
    return 1;
}
// s:shell(color [, floor, ceiling]) -> mesh : the four walls (a hollow storey).
int l_scope_shell(lua_State* L) {
    Scope& s = checkScope(L, 1);
    bool floor = lua_toboolean(L, 3);
    bool ceiling = lua_toboolean(L, 4);
    BuildingMesh bm;
    emitShell(bm, s, PartId::Wall, optColor(L, 2), floor, ceiling);
    pushMesh(L, std::make_shared<RenderMesh>(bm.merged()));
    return 1;
}

// mesh.quad(a, b, c, d, normal, color, {uv_a, uv_b, uv_c, uv_d}?) -> mesh : one panel from four corners; with the
// seventh argument, each corner's own {u, v} (MeshBuilder::emitQuadUV) instead of the 0..1 square.
int l_mesh_quad(lua_State* L) {
    Vec3 a = checkVec3(L, 1), b = checkVec3(L, 2), c = checkVec3(L, 3),
         d = checkVec3(L, 4), nrm = checkVec3(L, 5);
    auto m = std::make_shared<RenderMesh>();
    if (lua_istable(L, 7)) {
        float uv[4][2];
        for (int i = 0; i < 4; ++i) {
            lua_rawgeti(L, 7, i + 1);
            luaL_checktype(L, -1, LUA_TTABLE);
            lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2);
            uv[i][0] = static_cast<float>(luaL_checknumber(L, -2));
            uv[i][1] = static_cast<float>(luaL_checknumber(L, -1));
            lua_pop(L, 3);
        }
        MeshBuilder::emitQuadUV(*m, a, b, c, d, nrm, optColor(L, 6), uv[0][0], uv[0][1], uv[1][0], uv[1][1], uv[2][0],
                                uv[2][1], uv[3][0], uv[3][1]);
        pushMesh(L, std::move(m));
        return 1;
    }
    MeshBuilder::emitQuad(*m, a, b, c, d, nrm, optColor(L, 6));
    pushMesh(L, std::move(m));
    return 1;
}

// --- THE MESH LIBRARY's solids and fills (mesh_builder.h), the same words as C++: every face wound by the library,
// solids closed. Points are {x, y, z}; plan points {x, z}.
std::vector<Vec3> checkVec3List(lua_State* L, int idx) {
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<Vec3> out;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, idx)); i <= n; ++i) {
        lua_rawgeti(L, idx, i); out.push_back(checkVec3(L, -1)); lua_pop(L, 1);
    }
    return out;
}
std::vector<Vec2> checkPlanList(lua_State* L, int idx) {
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<Vec2> out;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, idx)); i <= n; ++i) {
        lua_rawgeti(L, idx, i);
        lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2);
        out.push_back(Vec2(luaL_checknumber(L, -2), luaL_checknumber(L, -1)));
        lua_pop(L, 3);
    }
    return out;
}

// mesh.block({foot a, b, c, d}, {head a, b, c, d}, color) -> mesh : any six-sided solid, closed, faces out
int l_mesh_block(lua_State* L) {
    const std::vector<Vec3> f = checkVec3List(L, 1), h = checkVec3List(L, 2);
    if (f.size() != 4 || h.size() != 4) return luaL_error(L, "mesh.block: foot and head take four corners each");
    const Vec3 foot[4] = {f[0], f[1], f[2], f[3]}, head[4] = {h[0], h[1], h[2], h[3]};
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitBlock(*m, foot, head, optColor(L, 3));
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.box_frame{origin=, x=, y=, z=, color=, open_bottom=} -> mesh : a box spanning origin + [0,1] of each axis vector
int l_mesh_box_frame(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    MeshFrame f;
    f.o = optVec3Field(L, 1, "origin", f.o);
    f.x = optVec3Field(L, 1, "x", f.x);
    f.y = optVec3Field(L, 1, "y", f.y);
    f.z = optVec3Field(L, 1, "z", f.z);
    const Vec3 col = optVec3Field(L, 1, "color", Vec3(0.8, 0.8, 0.8));
    lua_getfield(L, 1, "open_bottom");
    const bool open = lua_toboolean(L, -1);
    lua_pop(L, 1);
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitBox(*m, f, col, open ? static_cast<uint8_t>(kFacesAll & ~kFaceBottom) : kFacesAll);
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.polygon({points}, {holes...}, normal, color) -> mesh : a planar polygon with holes, any plane
int l_mesh_polygon(lua_State* L) {
    const std::vector<Vec3> ring = checkVec3List(L, 1);
    std::vector<std::vector<Vec3>> holes;
    if (lua_istable(L, 2))
        for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 2)); i <= n; ++i) {
            lua_rawgeti(L, 2, i); holes.push_back(checkVec3List(L, lua_gettop(L))); lua_pop(L, 1);
        }
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitPolygon(*m, ring, holes, checkVec3(L, 3), optColor(L, 4));
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.prism({{x, z}...}, {holes...}, y0, y1, color) -> mesh : a plan outline extruded, walls round every ring
int l_mesh_prism(lua_State* L) {
    const std::vector<Vec2> outline = checkPlanList(L, 1);
    std::vector<std::vector<Vec2>> holes;
    if (lua_istable(L, 2))
        for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 2)); i <= n; ++i) {
            lua_rawgeti(L, 2, i); holes.push_back(checkPlanList(L, lua_gettop(L))); lua_pop(L, 1);
        }
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitPlanPrism(*m, outline, holes, luaL_checknumber(L, 3), luaL_checknumber(L, 4), optColor(L, 5));
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.column(base, radius, height, sides, color, smooth) -> mesh : a capped cylinder standing on `base`
int l_mesh_column(lua_State* L) {
    auto m = std::make_shared<RenderMesh>();
    MeshBuilder::emitCylinder(*m, checkVec3(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3),
                              static_cast<int>(luaL_optinteger(L, 4, 12)), optColor(L, 5), !lua_toboolean(L, 6));
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.flat_shade(m) / mesh.autosmooth(m, crease_deg) -> mesh : normals from the faces, flat or creased
int l_mesh_flat_shade(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::flatShade(*m);
    pushMesh(L, std::move(m));
    return 1;
}
int l_mesh_autosmooth(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::autosmooth(*m, luaL_optnumber(L, 2, 50.0));
    pushMesh(L, std::move(m));
    return 1;
}

// mesh.audit(m) -> {tris, inward, flipped, degenerate, open_edges} : the engine's mesh audit (engine/mesh_audit.h), so
// a script can check what it built
int l_mesh_audit(lua_State* L) {
    const RenderMesh& m = checkMesh(L, 1);
    const MeshAudit a = auditMesh(m);
    lua_newtable(L);
    lua_pushinteger(L, a.tris); lua_setfield(L, -2, "tris");
    lua_pushinteger(L, a.inward); lua_setfield(L, -2, "inward");
    lua_pushinteger(L, a.flipped); lua_setfield(L, -2, "flipped");
    lua_pushinteger(L, a.degenerate); lua_setfield(L, -2, "degenerate");
    lua_pushinteger(L, static_cast<lua_Integer>(openEdges(m))); lua_setfield(L, -2, "open_edges");
    return 1;
}

// --- THE CLEAN-UP AND RESHAPING WORDS (#191 step 2): the toolkit's weld, simplify, remesh, hole filling and hull, and
// the primitives and raw emitters Lua could not reach. Each wraps the MeshBuilder function of the same name.

std::vector<double> checkNumberList(lua_State* L, int idx) {
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<double> out;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, idx)); i <= n; ++i) {
        lua_rawgeti(L, idx, i); out.push_back(luaL_checknumber(L, -1)); lua_pop(L, 1);
    }
    return out;
}

// mesh.weld(m, {position = 1e-4, direction = 1e-3, uv = 1e-4, color = 1/512, sliver = 1e-8, position_only = false})
// -> mesh : vertices that are the same vertex become one; triangles with no area go (MeshBuilder::weld). With
// position_only, vertices at one place become one whatever their normals and uvs (hard edges smooth away).
int l_mesh_weld(lua_State* L) {
    const RenderMesh& in = checkMesh(L, 1);
    MeshBuilder::WeldTolerance tol;
    if (lua_istable(L, 2)) {
        tol.position = optNumField(L, 2, "position", tol.position);
        tol.direction = optNumField(L, 2, "direction", tol.direction);
        tol.uv = optNumField(L, 2, "uv", tol.uv);
        tol.color = optNumField(L, 2, "color", tol.color);
        tol.sliver = optNumField(L, 2, "sliver", tol.sliver);
        tol.positionOnly = optBoolField(L, 2, "position_only", tol.positionOnly);
    }
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::weld(in, tol)));
    return 1;
}

// What simplify, remesh and fill_holes share: they work on a surface whose faces share vertices, and they move
// positions only. So each welds by position first (unless {weld = false}) and gives the result creased normals after
// (unless {crease = false}; a number is the crease angle in degrees). Colours ride on the vertices that are kept;
// uvs do not survive and want `mesh.unwrap` or a projection afterwards.
std::shared_ptr<RenderMesh> surfaceForReshaping(lua_State* L, int meshIdx, int optsIdx) {
    const RenderMesh& in = checkMesh(L, meshIdx);
    if (lua_istable(L, optsIdx) && !optBoolField(L, optsIdx, "weld", true)) return std::make_shared<RenderMesh>(in);
    MeshBuilder::WeldTolerance tol;
    tol.positionOnly = true;
    return std::make_shared<RenderMesh>(MeshBuilder::weld(in, tol));
}
void normalsAfterReshaping(lua_State* L, int optsIdx, RenderMesh& m) {
    double crease = 50.0;
    if (lua_istable(L, optsIdx)) {
        lua_getfield(L, optsIdx, "crease");
        const bool off = lua_isboolean(L, -1) && !lua_toboolean(L, -1);
        if (lua_isnumber(L, -1)) crease = lua_tonumber(L, -1);
        lua_pop(L, 1);
        if (off) return;
    }
    MeshBuilder::autosmooth(m, crease);
}

// mesh.simplify(m, {tris = n | ratio = 0.5, max_error = metres, weld =, crease =}) -> mesh, triangles_left : fewer
// triangles, the surface moved as little as possible (MeshBuilder::simplify). `max_error` is how far the surface may
// move, in metres; without it only the count stops it.
int l_mesh_simplify(lua_State* L) {
    const RenderMesh& in = checkMesh(L, 1);
    const bool opts = lua_istable(L, 2);
    const bool weldFirst = !opts || optBoolField(L, 2, "weld", true);
    // the triangles a ratio is taken of are the welded surface's, as they always were
    MeshBuilder::WeldTolerance tol;
    tol.positionOnly = true;
    const std::size_t have = (weldFirst ? MeshBuilder::weld(in, tol) : in).indices.size() / 3;
    std::size_t target = have / 2;
    double maxError = 1e30;
    double crease = 50.0;
    if (opts) {
        const double ratio = optNumField(L, 2, "ratio", 0.5);
        target = static_cast<std::size_t>(std::max(0.0, optNumField(L, 2, "tris", std::floor(static_cast<double>(have) * ratio))));
        const double metres = optNumField(L, 2, "max_error", -1.0);
        if (metres >= 0.0) maxError = metres * metres;   // the C++ takes the squared distance
        lua_getfield(L, 2, "crease");
        if (lua_isboolean(L, -1) && !lua_toboolean(L, -1)) crease = -1.0;   // crease = false: leave the normals
        else if (lua_isnumber(L, -1)) crease = lua_tonumber(L, -1);
        lua_pop(L, 1);
    }
    std::size_t left = 0;
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::simplifiedSurface(in, target, maxError, weldFirst, crease, &left)));
    lua_pushinteger(L, static_cast<lua_Integer>(left));
    return 2;
}

// mesh.split_non_manifold(m) -> mesh, vertices_added : where two sheets touch at a vertex, the vertex is split so
// every edge sits on at most two faces (MeshBuilder::splitNonManifold). Remeshing needs it.
int l_mesh_split_non_manifold(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    const std::size_t added = MeshBuilder::splitNonManifold(*m);
    pushMesh(L, m);
    lua_pushinteger(L, static_cast<lua_Integer>(added));
    return 2;
}

// mesh.fill_holes(m, {max_edges = 16, weld =, crease =}) -> mesh, holes_filled : every small open loop is closed by a
// fan round a new vertex at its middle (MeshBuilder::fillHoles).
int l_mesh_fill_holes(lua_State* L) {
    auto m = surfaceForReshaping(L, 1, 2);
    const int maxEdges = std::max(3, optIntField(L, 2, "max_edges", 16));
    const std::size_t filled = MeshBuilder::fillHoles(*m, static_cast<std::size_t>(maxEdges), [](const Vec3& p) { return p; });
    normalsAfterReshaping(L, 2, *m);
    pushMesh(L, m);
    lua_pushinteger(L, static_cast<lua_Integer>(filled));
    return 2;
}

// mesh.remesh(m, {edge = metres, iterations = 6, weld =, crease =}) -> mesh : even, near-equilateral triangles of about
// `edge` metres (MeshBuilder::remesh). New vertices stay where the old flat faces put them: there is no surface to
// project onto, so a coarse curved mesh is not made rounder by this.
int l_mesh_remesh(lua_State* L) {
    auto m = surfaceForReshaping(L, 1, 2);
    const double edge = optNumField(L, 2, "edge", 0.0);
    luaL_argcheck(L, edge > 0.0, 2, "mesh.remesh wants {edge = metres}");
    MeshBuilder::splitNonManifold(*m);
    MeshBuilder::remesh(*m, [edge](const Vec3&) { return edge; }, [](const Vec3& p) { return p; },
                        std::max(1, optIntField(L, 2, "iterations", 6)));
    *m = MeshBuilder::weld(*m);
    normalsAfterReshaping(L, 2, *m);
    pushMesh(L, m);
    return 1;
}

// mesh.hull(mesh | {points...}, color?) -> mesh : the convex hull, flat shaded, faces wound outward
// (MeshBuilder::convexHull). Empty when the points are fewer than four or all in one plane. A collider's shape, a
// rock's first form.
int l_mesh_hull(lua_State* L) {
    std::vector<Vec3> pts;
    if (lua_istable(L, 1)) pts = checkVec3List(L, 1);
    else for (const Vertex& v : checkMesh(L, 1).vertices) pts.push_back(v.position);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::hullMesh(pts, optColor(L, 2))));
    return 1;
}

// mesh.tri(a, b, c, normal, color) -> mesh : one triangle, wound to face `normal` (MeshBuilder::emitTri); or, with
// {uv_a, uv_b, uv_c} as a sixth argument, with its own uvs (emitTriUV).
int l_mesh_tri(lua_State* L) {
    const Vec3 a = checkVec3(L, 1), b = checkVec3(L, 2), c = checkVec3(L, 3), n = checkVec3(L, 4);
    auto m = std::make_shared<RenderMesh>();
    if (lua_istable(L, 6)) {
        Vec2 uv[3];
        for (int i = 0; i < 3; ++i) {
            lua_rawgeti(L, 6, i + 1);
            luaL_checktype(L, -1, LUA_TTABLE);
            lua_rawgeti(L, -1, 1); lua_rawgeti(L, -2, 2);
            uv[i] = Vec2(luaL_checknumber(L, -2), luaL_checknumber(L, -1));
            lua_pop(L, 3);
        }
        MeshBuilder::emitTriUV(*m, a, b, c, n, optColor(L, 5), static_cast<float>(uv[0].x), static_cast<float>(uv[0].y),
                               static_cast<float>(uv[1].x), static_cast<float>(uv[1].y), static_cast<float>(uv[2].x),
                               static_cast<float>(uv[2].y));
    } else {
        MeshBuilder::emitTri(*m, a, b, c, n, optColor(L, 5));
    }
    pushMesh(L, m);
    return 1;
}

// mesh.wedge{x, y, z} -> a ramp: a box cut corner to corner (MeshBuilder::wedge)
int l_mesh_wedge(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::wedge(checkVec3(L, 1))));
    return 1;
}

// mesh.cube_sphere(radius, face_res = 32, warp = true) -> a sphere of six evenly gridded faces, no pole pinch
// (MeshBuilder::cubeSphere)
int l_mesh_cube_sphere(lua_State* L) {
    const bool warp = lua_isnoneornil(L, 3) ? true : lua_toboolean(L, 3) != 0;
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::cubeSphere(static_cast<float>(luaL_checknumber(L, 1)),
                                                                     static_cast<int>(luaL_optinteger(L, 2, 32)), warp)));
    return 1;
}

// mesh.cross_cards(width, height, planes, normal = {0,1,0}) -> upright crossed quads through the origin: grass,
// flowers, a far tree (MeshBuilder::crossCards)
int l_mesh_cross_cards(lua_State* L) {
    const Vec3 normal = lua_istable(L, 4) ? checkVec3(L, 4) : Vec3(0, 1, 0);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::crossCards(luaL_checknumber(L, 1), luaL_checknumber(L, 2),
                                                                     static_cast<int>(luaL_optinteger(L, 3, 2)), normal)));
    return 1;
}

// mesh.ribbon({points...}, {half_widths...}, {up = {0,1,0}, colours = {...}}) -> a flat strip along a curve, u across
// it and v the metres along it (MeshBuilder::ribbon): a path, a strap, a frond
int l_mesh_ribbon(lua_State* L) {
    const std::vector<Vec3> pts = checkVec3List(L, 1);
    const std::vector<double> half = checkNumberList(L, 2);
    Vec3 up(0, 1, 0);
    std::vector<Vec3> colours;
    if (lua_istable(L, 3)) {
        up = optVec3Field(L, 3, "up", up);
        lua_getfield(L, 3, "colours");
        if (lua_istable(L, -1)) colours = checkVec3List(L, lua_gettop(L));
        lua_pop(L, 1);
    }
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::ribbon(pts, half, up, colours)));
    return 1;
}

// mesh.project_uv(m, origin, u_axis, v_axis) -> mesh : flat uvs along any two axes, u = dot(p - origin, u_axis) and
// the same for v; the axes carry the scale (a direction over a tile size) (MeshBuilder::projectUV)
int l_mesh_project_uv(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    MeshBuilder::projectUV(*m, 0, checkVec3(L, 2), checkVec3(L, 3), checkVec3(L, 4));
    pushMesh(L, m);
    return 1;
}

// mesh.union(a, b) / mesh.subtract(a, b) / mesh.intersect(a, b) -> whole, from_a, from_b : join two closed solids, cut
// the second out of the first, or keep only where they overlap (MeshBuilder::boolean). `whole` is the result as one
// mesh; `from_a` and `from_b` are the same faces split by which input they came from (a hole's walls are `from_b`), for
// giving each its own material. Both inputs must be closed solids; one that is not is a script error saying which.
int booleanWord(lua_State* L, MeshBuilder::BooleanOp op) {
    const MeshBuilder::BooleanResult r = MeshBuilder::boolean(checkMesh(L, 1), checkMesh(L, 2), op);
    if (!r.ok()) return luaL_error(L, "mesh boolean: %s", r.error.c_str());
    pushMesh(L, std::make_shared<RenderMesh>(r.whole()));
    pushMesh(L, std::make_shared<RenderMesh>(r.fromA));
    pushMesh(L, std::make_shared<RenderMesh>(r.fromB));
    return 3;
}
int l_mesh_union(lua_State* L) { return booleanWord(L, MeshBuilder::BooleanOp::Union); }
int l_mesh_subtract(lua_State* L) { return booleanWord(L, MeshBuilder::BooleanOp::Subtract); }
int l_mesh_intersect(lua_State* L) { return booleanWord(L, MeshBuilder::BooleanOp::Intersect); }

// The sheets (one face thick, drawn on one side). Each takes a last table {toward = {x,y,z}, color = {r,g,b},
// crease = degrees}: `toward` is the side the sheet faces; without it, the side from which its rows run left to right
// going away.
struct SheetLook { Vec3 toward{0, 0, 0}; Vec3 color{1, 1, 1}; double crease = 40.0; };
SheetLook checkSheetLook(lua_State* L, int idx) {
    SheetLook look;
    if (!lua_istable(L, idx)) return look;
    look.toward = optVec3Field(L, idx, "toward", look.toward);
    look.color = optVec3Field(L, idx, "color", look.color);
    look.crease = optNumField(L, idx, "crease", look.crease);
    return look;
}
// mesh.sheet({row1, row2, ...}, look?) -> a sheet through a grid of points, each row a list of {x,y,z}, the same count
// each (MeshBuilder::sheet)
int l_mesh_sheet(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<std::vector<Vec3>> rows;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 1)); i <= n; ++i) {
        lua_rawgeti(L, 1, i);
        rows.push_back(checkVec3List(L, lua_gettop(L)));
        lua_pop(L, 1);
    }
    const SheetLook look = checkSheetLook(L, 2);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::sheet(rows, look.toward, look.color, look.crease)));
    return 1;
}
// mesh.bspline_surface({row1, row2, ...}, {across = 16, up = 16, degree = 3, ...look}) -> a smooth sheet pulled
// toward a grid of control points, each row a list of {x,y,z}, the same count each (MeshBuilder::bsplineSurface)
int l_mesh_bspline_surface(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<std::vector<Vec3>> rows;
    for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, 1)); i <= n; ++i) {
        lua_rawgeti(L, 1, i);
        rows.push_back(checkVec3List(L, lua_gettop(L)));
        lua_pop(L, 1);
    }
    if (rows.size() < 2 || rows[0].size() < 2) return luaL_error(L, "bspline_surface: give two rows or more of two points or more");
    for (const std::vector<Vec3>& row : rows)
        if (row.size() != rows[0].size()) return luaL_error(L, "bspline_surface: every row has the same number of points");
    const int degree = optIntField(L, 2, "degree", 3);
    if (degree < 1 || degree > 5) return luaL_error(L, "bspline_surface: degree is 1 to 5");
    const SheetLook look = checkSheetLook(L, 2);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::bsplineSurface(rows, optIntField(L, 2, "across", 16), optIntField(L, 2, "up", 16), degree,
                                                                         look.toward, look.color, look.crease)));
    return 1;
}
// mesh.ruled(path_a, path_b, {steps = 1, count = 0, ...look}) -> the sheet of straight lines joining two curves
// (MeshBuilder::ruled)
int l_mesh_ruled(lua_State* L) {
    const MeshPath a = checkPath(L, 1), b = checkPath(L, 2);
    const SheetLook look = checkSheetLook(L, 3);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::ruled(a, b, optIntField(L, 3, "steps", 1), optIntField(L, 3, "count", 0),
                                                                look.toward, look.color, look.crease)));
    return 1;
}
// mesh.patch(bottom, top, left, right, {across = 12, up = 12, ...look}) -> the sheet filling four boundary curves:
// bottom and top run the same way, left joins their starts and right their ends (MeshBuilder::patch)
int l_mesh_patch(lua_State* L) {
    const MeshPath bottom = checkPath(L, 1), top = checkPath(L, 2), left = checkPath(L, 3), right = checkPath(L, 4);
    const SheetLook look = checkSheetLook(L, 5);
    pushMesh(L, std::make_shared<RenderMesh>(MeshBuilder::patch(bottom, top, left, right, optIntField(L, 5, "across", 12),
                                                                optIntField(L, 5, "up", 12), look.toward, look.color, look.crease)));
    return 1;
}

// mesh.planar_uv(m, axis = "y", scale = 1) -> mesh : flat uvs looking along x, y or z; the other two position
// components, times `scale`, become (u, v) (MeshBuilder::generatePlanarUVs)
int l_mesh_planar_uv(lua_State* L) {
    auto m = std::make_shared<RenderMesh>(checkMesh(L, 1));
    const char* axis = luaL_optstring(L, 2, "y");
    const int index = axis[0] == 'x' ? 0 : axis[0] == 'z' ? 2 : 1;
    MeshBuilder::generatePlanarUVs(*m, index, static_cast<float>(luaL_optnumber(L, 3, 1.0)));
    pushMesh(L, m);
    return 1;
}

// --- city.* : lots on a block, exposed for decoration (ADR-0042 Phase 3). (city.layout, the grid / radial /
// tensor street generators, retired with ADR-0267: the city planner is the one street generator.)

// Read an optional string field (default if absent / not a string).
std::string optStrField(lua_State* L, int idx, const char* key, const char* def) {
    idx = lua_absindex(L, idx);
    lua_getfield(L, idx, key);
    const char* s = lua_tostring(L, -1);
    std::string r = s ? s : def;
    lua_pop(L, 1);
    return r;
}

// Borrow an optional HeightField stored in field `key` of the table at `tableIdx`
// (returns nullptr if absent). The pointer is valid for the call: the table on the
// stack keeps the userdata alive. Defined with the HeightField machinery below.
const HeightField* optHeightField(lua_State* L, int tableIdx, const char* key);

// city.lots(block, { inset=, target_area=, min_area=, min_edge=, jitter=, seed= })
// -> array of lots. `inset` first pulls the block in off the road centrelines (so
// lots clear the carriageway + sidewalk) — if that collapses a small block, no
// lots come back, so the recipe simply leaves it. Then it partitions the buildable
// interior into parcels (parcel.h) and returns each oriented to ITS street:
// { cx, cz, w (along the street = facade width), d (toward the street = depth),
//   yaw (turn a building's +Z to face the street), area }.
int l_city_lots(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    Poly2 block;
    lua_Integer n = luaL_len(L, 1);
    block.reserve(static_cast<std::size_t>(n));
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 1, i);
        block.push_back(Vec2(optField(L, -1, "x", 0.0), optField(L, -1, "z", 0.0)));
        lua_pop(L, 1);
    }
    ParcelParams pp;
    double insetD = 0.0;
    if (lua_istable(L, 2)) {
        pp.targetArea = static_cast<Real>(optField(L, 2, "target_area", pp.targetArea));
        pp.minArea    = static_cast<Real>(optField(L, 2, "min_area", pp.minArea));
        pp.minEdge    = static_cast<Real>(optField(L, 2, "min_edge", pp.minEdge));
        pp.jitter     = static_cast<Real>(optField(L, 2, "jitter", pp.jitter));
        pp.seed       = static_cast<uint32_t>(optField(L, 2, "seed", 0));
        insetD        = optField(L, 2, "inset", 0.0);
    }
    if (insetD > 0.0) block = inset(block, static_cast<Real>(insetD));

    std::vector<Lot> lots;
    if (block.size() >= 3) lots = subdivideBlock(block, pp);
    lua_createtable(L, static_cast<int>(lots.size()), 0);
    for (std::size_t i = 0; i < lots.size(); ++i) {
        const Lot& lot = lots[i];
        OBB2 obb = orientedBoundingBox(lot.footprint);
        const Vec2& f = lot.frontage;                 // outward, toward the street
        // The OBB axis most aligned with the frontage runs toward the street
        // (depth); the other runs along it (the facade width).
        int depthAxis = std::abs(dot(obb.axis[0], f)) >= std::abs(dot(obb.axis[1], f)) ? 0 : 1;
        // Square the building to the lot box (so a grid building fronts the road
        // perpendicular) — the yaw is the depth axis turned to point outward, NOT
        // the raw radial frontage (which sent corner lots off at 45°).
        Vec2 sd = obb.axis[depthAxis];
        if (dot(sd, f) < 0) sd = sd * -1.0;
        // Fit the rectangle INSIDE the lot: a non-rectangular piece (wedge /
        // trapezoid / corner lot — common in radial + tensor blocks) has an OBB that
        // bulges past the polygon, which would seat the building proud of its block.
        // Shrink the box about an interior anchor until all four corners sit inside
        // the lot, so grid lots keep their full size and skew lots pull in to fit.
        Vec2 anchor = pointInPolygon(lot.footprint, obb.center) ? obb.center
                                                                : centroid(lot.footprint);
        auto cornersInside = [&](double s) {
            for (int sx = -1; sx <= 1; sx += 2)
                for (int sy = -1; sy <= 1; sy += 2) {
                    Vec2 c = anchor + obb.axis[0] * (obb.half[0] * s * sx)
                                    + obb.axis[1] * (obb.half[1] * s * sy);
                    if (!pointInPolygon(lot.footprint, c)) return false;
                }
            return true;
        };
        double fit = 1.0;
        if (!cornersInside(1.0)) {
            double lo = 0.0, hi = 1.0;
            for (int it = 0; it < 16; ++it) {
                double mid = (lo + hi) * 0.5;
                (cornersInside(mid) ? lo : hi) = mid;
            }
            fit = lo;
        }
        lua_createtable(L, 0, 5);
        lua_pushnumber(L, anchor.x);                           lua_setfield(L, -2, "cx");
        lua_pushnumber(L, anchor.y);                           lua_setfield(L, -2, "cz");
        lua_pushnumber(L, obb.half[1 - depthAxis] * 2.0 * fit); lua_setfield(L, -2, "w");
        lua_pushnumber(L, obb.half[depthAxis] * 2.0 * fit);    lua_setfield(L, -2, "d");
        lua_pushnumber(L, std::atan2(sd.x, sd.y));             lua_setfield(L, -2, "yaw");
        lua_pushnumber(L, lot.area);                           lua_setfield(L, -2, "area");
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    return 1;
}

// --- texture.* : compose procedural textures from primitives (ADR-0043) -------
// A Field is a 2D scalar field over (u,v) — the same closure substrate as Sdf.
// Build a brick texture from a brick lattice × noise, then bake two colours by
// the mask — rather than asking for a baked preset. Bake -> an Image (RGB).
constexpr const char* kFieldMt = "engine.procgen.Field";
constexpr const char* kImageMt = "engine.procgen.Image";
using ImagePtr = std::shared_ptr<TextureData>;

void pushField(lua_State* L, Field2 f) {
    void* mem = lua_newuserdatauv(L, sizeof(Field2), 0);
    new (mem) Field2(std::move(f));
    luaL_setmetatable(L, kFieldMt);
}
Field2& checkField(lua_State* L, int idx) {
    return *static_cast<Field2*>(luaL_checkudata(L, idx, kFieldMt));
}
int fieldGc(lua_State* L) {
    static_cast<Field2*>(lua_touserdata(L, 1))->~Field2();
    return 0;
}
void pushImage(lua_State* L, ImagePtr img) {
    void* mem = lua_newuserdatauv(L, sizeof(ImagePtr), 0);
    new (mem) ImagePtr(std::move(img));
    luaL_setmetatable(L, kImageMt);
}
int imageGc(lua_State* L) {
    static_cast<ImagePtr*>(lua_touserdata(L, 1))->~ImagePtr();
    return 0;
}

int l_tex_constant(lua_State* L) {
    pushField(L, fieldConstant(luaL_checknumber(L, 1)));
    return 1;
}
int l_tex_noise(lua_State* L) {
    auto seed = static_cast<uint32_t>(optField(L, 1, "seed", 0));
    double scale = optField(L, 1, "scale", 8.0);
    pushField(L, fieldNoise(seed, scale));
    return 1;
}
int l_tex_fbm(lua_State* L) {
    auto seed = static_cast<uint32_t>(optField(L, 1, "seed", 0));
    double scale = optField(L, 1, "scale", 8.0);
    int oct = static_cast<int>(optField(L, 1, "octaves", 4));
    pushField(L, fieldFbm(seed, scale, oct));
    return 1;
}
int l_tex_checker(lua_State* L) {
    pushField(L, fieldChecker(optField(L, 1, "cols", 4), optField(L, 1, "rows", 4)));
    return 1;
}
int l_tex_brick(lua_State* L) {
    pushField(L, fieldBrick(optField(L, 1, "cols", 6), optField(L, 1, "rows", 12),
                            optField(L, 1, "mortar", 0.1),
                            optField(L, 1, "variation", 0.35),
                            static_cast<uint32_t>(optField(L, 1, "seed", 0))));
    return 1;
}
int l_tex_gradient_y(lua_State* L) {
    pushField(L, fieldGradientY());
    return 1;
}
// Tileable primitives (exactly periodic over the unit square): texture.tile_noise{seed, period},
// tile_fbm{seed, period, octaves}, cells / cell_edges / cell_id{seed, period}, bands(count).
int l_tex_tile_noise(lua_State* L) {
    pushField(L, fieldTileNoise(static_cast<uint32_t>(optField(L, 1, "seed", 0)), static_cast<int>(optField(L, 1, "period", 4))));
    return 1;
}
int l_tex_tile_fbm(lua_State* L) {
    pushField(L, fieldTileFbm(static_cast<uint32_t>(optField(L, 1, "seed", 0)), static_cast<int>(optField(L, 1, "period", 4)),
                              static_cast<int>(optField(L, 1, "octaves", 4))));
    return 1;
}
int l_tex_cells(lua_State* L) {
    pushField(L, fieldCells(static_cast<uint32_t>(optField(L, 1, "seed", 0)), static_cast<int>(optField(L, 1, "period", 8))));
    return 1;
}
int l_tex_cell_edges(lua_State* L) {
    pushField(L, fieldCellEdges(static_cast<uint32_t>(optField(L, 1, "seed", 0)), static_cast<int>(optField(L, 1, "period", 8))));
    return 1;
}
int l_tex_cell_id(lua_State* L) {
    pushField(L, fieldCellId(static_cast<uint32_t>(optField(L, 1, "seed", 0)), static_cast<int>(optField(L, 1, "period", 8))));
    return 1;
}
int l_tex_bands(lua_State* L) {
    pushField(L, fieldBands(luaL_checknumber(L, 1)));
    return 1;
}
// Field methods (return new fields — immutable composition).
int l_field_add(lua_State* L) { pushField(L, fieldAdd(checkField(L, 1), checkField(L, 2))); return 1; }
int l_field_mul(lua_State* L) { pushField(L, fieldMul(checkField(L, 1), checkField(L, 2))); return 1; }
int l_field_mix(lua_State* L) {
    pushField(L, fieldMix(checkField(L, 1), checkField(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
int l_field_scale_bias(lua_State* L) {
    pushField(L, fieldScaleBias(checkField(L, 1), luaL_checknumber(L, 2),
                                luaL_checknumber(L, 3)));
    return 1;
}
int l_field_smoothstep(lua_State* L) {
    pushField(L, fieldSmoothstep(checkField(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
int l_field_invert(lua_State* L) { pushField(L, fieldInvert(checkField(L, 1))); return 1; }
int l_field_min(lua_State* L) { pushField(L, fieldMin(checkField(L, 1), checkField(L, 2))); return 1; }
int l_field_max(lua_State* L) { pushField(L, fieldMax(checkField(L, 1), checkField(L, 2))); return 1; }
int l_field_mix_by(lua_State* L) {
    pushField(L, fieldMixBy(checkField(L, 1), checkField(L, 2), checkField(L, 3)));
    return 1;
}
int l_field_pow(lua_State* L) { pushField(L, fieldPow(checkField(L, 1), luaL_checknumber(L, 2))); return 1; }
// field:warp(du, dv, amount): sample displaced by two fields (tile-preserving when they tile).
int l_field_warp(lua_State* L) {
    pushField(L, fieldWarp(checkField(L, 1), checkField(L, 2), checkField(L, 3), luaL_optnumber(L, 4, 0.05)));
    return 1;
}
int l_field_clamp(lua_State* L) {
    pushField(L, fieldClamp(checkField(L, 1), luaL_optnumber(L, 2, 0.0),
                            luaL_optnumber(L, 3, 1.0)));
    return 1;
}
// Colour fields (linear RGB over u, v): texture.color(rgb) -> ColorField; methods
// color:mix_by(other, t_field), color:mul(field), color:tint(rgb). Baked by texture.bake_rgba.
constexpr const char* kColorFieldMt = "engine.procgen.ColorField";
void pushColorField(lua_State* L, ColorField2 f) {
    void* mem = lua_newuserdatauv(L, sizeof(ColorField2), 0);
    new (mem) ColorField2(std::move(f));
    luaL_setmetatable(L, kColorFieldMt);
}
ColorField2& checkColorField(lua_State* L, int idx) {
    return *static_cast<ColorField2*>(luaL_checkudata(L, idx, kColorFieldMt));
}
int colorFieldGc(lua_State* L) {
    static_cast<ColorField2*>(lua_touserdata(L, 1))->~ColorField2();
    return 0;
}
int l_tex_color(lua_State* L) { pushColorField(L, colorConstant(checkVec3(L, 1))); return 1; }
int l_color_mix_by(lua_State* L) {
    pushColorField(L, colorMixBy(checkColorField(L, 1), checkColorField(L, 2), checkField(L, 3)));
    return 1;
}
int l_color_mul(lua_State* L) { pushColorField(L, colorMul(checkColorField(L, 1), checkField(L, 2))); return 1; }
int l_color_tint(lua_State* L) { pushColorField(L, colorTint(checkColorField(L, 1), checkVec3(L, 2))); return 1; }
// texture.bake_rgba(color, alpha_field, size, gamma=true) -> Image (albedo + height/mask in alpha).
int l_tex_bake_rgba(lua_State* L) {
    ColorField2& c = checkColorField(L, 1);
    Field2& a = checkField(L, 2);
    const int size = static_cast<int>(luaL_optinteger(L, 3, 256));
    const bool gamma = lua_isnoneornil(L, 4) ? true : lua_toboolean(L, 4) != 0;
    pushImage(L, std::make_shared<TextureData>(bakeFieldRGBA(c, a, size, gamma)));
    return 1;
}

// texture.bake_gray(field, size) -> Image (roughness/height/AO map).
int l_tex_bake_gray(lua_State* L) {
    int size = static_cast<int>(luaL_optinteger(L, 2, 256));
    pushImage(L, std::make_shared<TextureData>(bakeFieldGray(checkField(L, 1), size)));
    return 1;
}
// texture.bake_color(mask, colorA, colorB, size) -> Image (albedo map).
int l_tex_bake_color(lua_State* L) {
    Field2& mask = checkField(L, 1);
    Vec3 a = checkVec3(L, 2), b = checkVec3(L, 3);
    int size = static_cast<int>(luaL_optinteger(L, 4, 256));
    pushImage(L, std::make_shared<TextureData>(bakeFieldColor(mask, a, b, size)));
    return 1;
}
// texture.bake_normal(height, strength, size) -> Image (tangent-space normal).
int l_tex_bake_normal(lua_State* L) {
    Field2& h = checkField(L, 1);
    double strength = luaL_optnumber(L, 2, 1.0);
    int size = static_cast<int>(luaL_optinteger(L, 3, 256));
    pushImage(L, std::make_shared<TextureData>(bakeFieldNormal(h, strength, size)));
    return 1;
}

// BAKE OPTIONS from a Lua table at `idx`: size, cage, samples, color, curvature, height, thickness, ao_rays,
// ao_distance, thickness_max, dilate (engine/mesh_bake.h)
BakeOptions readBakeOptions(lua_State* L, int idx) {
    BakeOptions o;
    o.size = optIntField(L, idx, "size", o.size);
    o.cage = optNumField(L, idx, "cage", o.cage);
    o.samples = optIntField(L, idx, "samples", o.samples);
    o.color = optBoolField(L, idx, "color", o.color);
    o.curvature = optBoolField(L, idx, "curvature", o.curvature);
    o.height = optBoolField(L, idx, "height", o.height);
    o.thickness = optBoolField(L, idx, "thickness", o.thickness);
    o.aoRays = optIntField(L, idx, "ao_rays", o.aoRays);
    o.aoDistance = optNumField(L, idx, "ao_distance", o.aoDistance);
    o.thicknessMax = optNumField(L, idx, "thickness_max", o.thicknessMax);
    o.dilate = optIntField(L, idx, "dilate", o.dilate);
    return o;
}
// The maps a bake asked for, as Images in a table (normal and world always; the rest when asked)
void pushBakedMaps(lua_State* L, const BakedMaps& m, const BakeOptions& o) {
    auto image = [&](std::vector<uint8_t> px, int channels, const char* key) {
        auto t = std::make_shared<TextureData>();
        t->width = t->height = m.size;
        t->channels = channels;
        t->pixels = std::move(px);
        pushImage(L, t);
        lua_setfield(L, -2, key);
    };
    lua_createtable(L, 0, 10);
    image(normalMapBytes(m), 3, "normal");
    image(worldNormalMapBytes(m), 3, "world");
    if (o.color) image(colorMapBytes(m), 3, "color");
    if (o.aoRays > 0) image(aoMapBytes(m), 1, "ao");
    if (o.curvature) image(curvatureMapBytes(m), 1, "curvature");
    if (o.height) image(heightMapBytes(m, o.cage), 1, "height");
    if (o.thickness) image(thicknessMapBytes(m, o.thicknessMax), 1, "thickness");
    lua_pushinteger(L, m.texels); lua_setfield(L, -2, "texels");
    lua_pushinteger(L, m.hits); lua_setfield(L, -2, "hits");
    lua_pushinteger(L, m.size); lua_setfield(L, -2, "size");
}
// mesh.bake(low, high, {size = 512, cage = 0.05, samples = 1, color, curvature, height, thickness, ao_rays = 0,
//   ao_distance = 0.5, thickness_max = 0.5, dilate = 4}) -> { normal = Image, world = Image, color, ao, curvature,
//   height, thickness (those asked for), texels =, hits =, size = }
// The detailed mesh `high` baked into the atlas of `low` (unwrapped by mesh.unwrap; engine/mesh_bake.h).
int l_mesh_bake(lua_State* L) {
    const RenderMesh& low = checkMesh(L, 1);
    const RenderMesh& high = checkMesh(L, 2);
    const BakeOptions o = readBakeOptions(L, 3);
    pushBakedMaps(L, bakeMaps(low, high, o), o);
    return 1;
}
// mesh.bake_parts({ { low =, high =, bake = true }, ... }, { texels_per_metre, padding, max_size, chart_angle },
//   { bake options as mesh.bake }) -> mesh, maps, report, part_meshes (each part's slice of `mesh`, in order)
// A MODEL baked part by part into one atlas (engine/mesh_bake.h bakeParts): each part's low unwrapped with the
// others (no chart crossing parts) and baked from its own high only; a part with bake = false (glass, a lens) takes
// no atlas space and keeps its uvs. `mesh` is the parts' lows merged in order.
int l_mesh_bake_parts(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<BakePart> parts;
    const lua_Integer n = luaL_len(L, 1);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, 1, i);
        const int t = lua_gettop(L);
        BakePart p;
        lua_getfield(L, t, "low");
        p.low = checkMesh(L, -1);
        lua_pop(L, 1);
        lua_getfield(L, t, "high");
        if (!lua_isnil(L, -1)) p.high = checkMesh(L, -1);
        lua_pop(L, 1);
        p.bake = optBoolField(L, t, "bake", true) && !p.high.indices.empty();
        parts.push_back(std::move(p));
        lua_pop(L, 1);
    }
    UnwrapOptions uo;
    uo.texelsPerMetre = optNumField(L, 2, "texels_per_metre", uo.texelsPerMetre);
    uo.padding = optIntField(L, 2, "padding", uo.padding);
    uo.maxSize = optIntField(L, 2, "max_size", uo.maxSize);
    uo.chartAngleDeg = optNumField(L, 2, "chart_angle", uo.chartAngleDeg);
    const BakeOptions bo = readBakeOptions(L, 3);
    BakedModel bm = bakeParts(parts, uo, bo);
    // each part's own mesh (its slice of the merged one), so each is drawn with its own material: the body with its
    // baked maps, the glass smooth
    std::vector<RenderMesh> slices(parts.size());
    for (std::size_t p = 0; p < parts.size(); ++p) {
        const std::size_t i0 = bm.firstIndex[p], i1 = p + 1 < parts.size() ? bm.firstIndex[p + 1] : bm.mesh.indices.size();
        std::unordered_map<uint32_t, uint32_t> remap;
        for (std::size_t c = i0; c < i1; ++c) {
            const uint32_t v = bm.mesh.indices[c];
            auto it = remap.find(v);
            if (it == remap.end()) {
                it = remap.emplace(v, static_cast<uint32_t>(slices[p].vertices.size())).first;
                slices[p].vertices.push_back(bm.mesh.vertices[v]);
            }
            slices[p].indices.push_back(it->second);
        }
    }
    pushMesh(L, std::make_shared<RenderMesh>(std::move(bm.mesh)));
    BakeOptions shown = bo;
    shown.size = bm.unwrap.size;
    pushBakedMaps(L, bm.maps, shown);
    lua_createtable(L, 0, 4);
    lua_pushinteger(L, bm.unwrap.charts); lua_setfield(L, -2, "charts");
    lua_pushinteger(L, bm.unwrap.size); lua_setfield(L, -2, "size");
    lua_pushnumber(L, bm.unwrap.fill); lua_setfield(L, -2, "fill");
    lua_pushboolean(L, bm.unwrap.ok); lua_setfield(L, -2, "ok");
    lua_createtable(L, static_cast<int>(slices.size()), 0);
    for (std::size_t p = 0; p < slices.size(); ++p) {
        pushMesh(L, std::make_shared<RenderMesh>(std::move(slices[p])));
        lua_rawseti(L, -2, static_cast<lua_Integer>(p + 1));
    }
    return 4;
}

// --- terrain.* : compose a heightfield from primitives (ADR-0043) -------------
// A HeightField is a world-space function (x,z)->height — the 2.5D sibling of the
// texture Field. Build terrain from fbm + ridged ridges + domain warp + terraces,
// then bake to a mesh. `terrain` is a callable table: terrain(params, seed) still
// runs the C++ preset (generateTerrain); terrain.fbm{...} etc. compose.

void pushHeight(lua_State* L, HeightField f) {
    void* mem = lua_newuserdatauv(L, sizeof(HeightField), 0);
    new (mem) HeightField(std::move(f));
    luaL_setmetatable(L, kHeightMt);
}
HeightField& checkHeight(lua_State* L, int idx) {
    return *static_cast<HeightField*>(luaL_checkudata(L, idx, kHeightMt));
}
const HeightField* optHeightField(lua_State* L, int tableIdx, const char* key) {
    if (!lua_istable(L, tableIdx)) return nullptr;
    lua_getfield(L, tableIdx, key);
    const HeightField* h = static_cast<const HeightField*>(luaL_testudata(L, -1, kHeightMt));
    lua_pop(L, 1);                  // the table still references the userdata: stays alive
    return h;
}
int heightGc(lua_State* L) {
    static_cast<HeightField*>(lua_touserdata(L, 1))->~HeightField();
    return 0;
}

// An opaque handle to the cut/fill footprints a conform produced. terrain.conform
// returns it alongside the conformed field so a recipe can hand the *same*
// footprints to the engine (m:conform) to grade the LEVEL terrain — the bridge
// that lets a Lua city sit on the C++ CDLOD terrain (ADR-0044).
constexpr const char* kRegionsMt = "engine.procgen.Regions";
using RegionsVec = std::vector<TerrainFlatten>;
void pushRegions(lua_State* L, RegionsVec r) {
    void* mem = lua_newuserdatauv(L, sizeof(RegionsVec), 0);
    new (mem) RegionsVec(std::move(r));
    luaL_setmetatable(L, kRegionsMt);
}
RegionsVec& checkRegions(lua_State* L, int idx) {
    return *static_cast<RegionsVec*>(luaL_checkudata(L, idx, kRegionsMt));
}
int regionsGc(lua_State* L) {
    static_cast<RegionsVec*>(lua_touserdata(L, 1))->~RegionsVec();
    return 0;
}

int l_terr_flat(lua_State* L) { pushHeight(L, heightConstant(luaL_checknumber(L, 1))); return 1; }
int l_terr_noise(lua_State* L) {
    pushHeight(L, heightNoise(static_cast<uint32_t>(optField(L, 1, "seed", 0)),
                              optField(L, 1, "freq", 0.01), optField(L, 1, "amp", 10.0)));
    return 1;
}
int l_terr_fbm(lua_State* L) {
    pushHeight(L, heightFbm(static_cast<uint32_t>(optField(L, 1, "seed", 0)),
                            optField(L, 1, "freq", 0.01), optField(L, 1, "amp", 20.0),
                            static_cast<int>(optField(L, 1, "octaves", 5))));
    return 1;
}

int l_terr_ridged(lua_State* L) {
    pushHeight(L, heightRidged(static_cast<uint32_t>(optField(L, 1, "seed", 0)),
                               optField(L, 1, "freq", 0.01), optField(L, 1, "amp", 20.0),
                               static_cast<int>(optField(L, 1, "octaves", 5))));
    return 1;
}
int l_terr_warp(lua_State* L) {
    pushHeight(L, heightWarp(checkHeight(L, 1), checkHeight(L, 2),
                             luaL_optnumber(L, 3, 30.0)));
    return 1;
}
int l_terr_terrace(lua_State* L) {
    pushHeight(L, heightTerrace(checkHeight(L, 1), luaL_checknumber(L, 2)));
    return 1;
}
// terrain.conform(field, layout, { margin=, falloff= }) -> HeightField. Cut/fill
// the terrain to a road network: each edge becomes a constant-grade ramp corridor
// (its endpoints at the field's natural height, flat across the road, linear
// along its length), easing back to the natural ground across `falloff`. So urban
// roads stay flat (or a single incline) while the terrain conforms *around* them.
// Build the road mesh on the RESULT (height = conformed field) so the ribbon is
// flat too.
int l_terr_conform(lua_State* L) {
    HeightField base = checkHeight(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    double margin = lua_istable(L, 3) ? optField(L, 3, "margin", 2.0) : 2.0;
    double falloff = lua_istable(L, 3) ? optField(L, 3, "falloff", 8.0) : 8.0;

    // Nodes ({x=,z=}, 1-based), each seated at the terrain's natural height so the
    // road meets the ground at the junctions — unless the node carries an explicit
    // `y` (a routed road's own cut/fill profile, ADR-0047), in which case the ground
    // is graded TO that height instead of the road draping on the terrain.
    lua_getfield(L, 2, "nodes");
    luaL_checktype(L, -1, LUA_TTABLE);
    lua_Integer nn = luaL_len(L, -1);
    std::vector<Vec3> node(static_cast<std::size_t>(nn));
    for (lua_Integer i = 1; i <= nn; ++i) {
        lua_geti(L, -1, i);
        double x = optField(L, -1, "x", 0.0), z = optField(L, -1, "z", 0.0);
        double y = optField(L, -1, "y", base(x, z));     // road profile if given, else ground
        node[static_cast<std::size_t>(i - 1)] = Vec3(x, y, z);
        lua_pop(L, 1);
    }
    lua_pop(L, 1);

    // Edges ({a, b, width}, 1-based) -> a ramp corridor between the two nodes.
    std::vector<TerrainFlatten> regions;
    lua_getfield(L, 2, "edges");
    if (lua_istable(L, -1)) {
        lua_Integer ne = luaL_len(L, -1);
        regions.reserve(static_cast<std::size_t>(ne));
        for (lua_Integer i = 1; i <= ne; ++i) {
            lua_geti(L, -1, i);
            int a = static_cast<int>(optField(L, -1, "a", 0));
            int b = static_cast<int>(optField(L, -1, "b", 0));
            double w = optField(L, -1, "width", 8.0);
            lua_pop(L, 1);
            if (a < 1 || a > nn || b < 1 || b > nn) continue;
            const Vec3& pa = node[static_cast<std::size_t>(a - 1)];
            const Vec3& pb = node[static_cast<std::size_t>(b - 1)];
            regions.push_back(
                makeFlattenRamp(pa, pb, pa.y, pb.y, w * 0.5 + margin, falloff));
        }
    }
    lua_pop(L, 1);

    // Optional block pads: opts.pads = { { y=, poly={ {x=,z=}, ... } }, ... }.
    // Each becomes a flat pad (makeFlattenPad) at height y — the recipe decides
    // which blocks are flat enough to develop and seats a level plot under them.
    if (lua_istable(L, 3)) {
        double padFalloff = optField(L, 3, "pad_falloff", falloff);
        lua_getfield(L, 3, "pads");
        if (lua_istable(L, -1)) {
            int pads = lua_absindex(L, -1);
            lua_Integer np = luaL_len(L, pads);
            for (lua_Integer i = 1; i <= np; ++i) {
                lua_geti(L, pads, i);
                int pad = lua_absindex(L, -1);
                double y = optField(L, pad, "y", 0.0);
                std::vector<Vec3> poly;
                lua_getfield(L, pad, "poly");
                if (lua_istable(L, -1)) {
                    int pp = lua_absindex(L, -1);
                    lua_Integer pn = luaL_len(L, pp);
                    poly.reserve(static_cast<std::size_t>(pn));
                    for (lua_Integer k = 1; k <= pn; ++k) {
                        lua_geti(L, pp, k);
                        poly.push_back(Vec3(optField(L, -1, "x", 0.0), 0.0,
                                            optField(L, -1, "z", 0.0)));
                        lua_pop(L, 1);
                    }
                }
                lua_pop(L, 1);   // poly
                if (poly.size() >= 3)
                    regions.push_back(makeFlattenPad(std::move(poly), y, padFalloff));
                lua_pop(L, 1);   // pad
            }
        }
        lua_pop(L, 1);   // pads
    }

    // Return BOTH the conformed field (build the road mesh on it) AND the raw
    // footprints (hand to m:conform so the engine grades the level terrain too).
    pushHeight(L, conformField(std::move(base), regions));
    pushRegions(L, std::move(regions));
    return 2;
}
// terrain.flat_sites(field, { region=, center={x=,z=}, cell=, max_slope=,
//   max_height=, min_radius=, count=, min_separation= }) -> array of
//   { cx, cz, radius } : buildable patches (flat valleys), largest disc first.
// The recipe plants a city at a site and sizes it to `radius`, so cities sit on
// flat ground that can hold them instead of draping over peaks (ADR-0044).
int l_terr_flat_sites(lua_State* L) {
    HeightField& h = checkHeight(L, 1);
    FlatSiteParams p;
    if (lua_istable(L, 2)) {
        p.region        = optField(L, 2, "region", p.region);
        p.cell          = optField(L, 2, "cell", p.cell);
        p.maxSlope      = optField(L, 2, "max_slope", p.maxSlope);
        p.maxHeight     = optField(L, 2, "max_height", p.maxHeight);
        p.minRadius     = optField(L, 2, "min_radius", p.minRadius);
        p.minSeparation = optField(L, 2, "min_separation", p.minSeparation);
        p.count         = static_cast<int>(optField(L, 2, "count", p.count));
        lua_getfield(L, 2, "center");
        if (lua_istable(L, -1))
            p.center = Vec3(optField(L, -1, "x", 0.0), 0.0, optField(L, -1, "z", 0.0));
        lua_pop(L, 1);
    }
    std::vector<FlatSite> sites = findFlatSites(h, p);
    lua_createtable(L, static_cast<int>(sites.size()), 0);
    for (std::size_t i = 0; i < sites.size(); ++i) {
        lua_createtable(L, 0, 3);
        lua_pushnumber(L, sites[i].cx);     lua_setfield(L, -2, "cx");
        lua_pushnumber(L, sites[i].cz);     lua_setfield(L, -2, "cz");
        lua_pushnumber(L, sites[i].radius); lua_setfield(L, -2, "radius");
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    return 1;
}
// terrain.route(field, { from={x,z}, to={x,z}, max_grade=, hard_grade=, cell=, margin=, turn_weight=, width= })
//   -> a chain LAYOUT { nodes={{x,z,y},...}, edges={{a,b,width},...}, blocks={} } over the terrain, by the one router
//   (routeOnTerrain, ADR-0277: the planner's and the island's): contours where it can, switchbacks up what is too
//   steep -- `max_grade` the road's grade (each move above it pays steeply), `hard_grade` the most it may climb at
//   all (default: max_grade). Ready to drop into terrain.conform + city.road_mesh. Falls back to a straight
//   two-node chain when no route fits (so callers always get a road).
int l_terr_route(lua_State* L) {
    HeightField& h = checkHeight(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    Vec2 from(0, 0), to(0, 0);
    lua_getfield(L, 2, "from");
    luaL_checktype(L, -1, LUA_TTABLE);
    from = Vec2(optField(L, -1, "x", 0.0), optField(L, -1, "z", 0.0));
    lua_pop(L, 1);
    lua_getfield(L, 2, "to");
    luaL_checktype(L, -1, LUA_TTABLE);
    to = Vec2(optField(L, -1, "x", 0.0), optField(L, -1, "z", 0.0));
    lua_pop(L, 1);

    TerrainRouteParams rp;
    rp.cell = optField(L, 2, "cell", rp.cell);
    rp.maxGrade = optField(L, 2, "max_grade", rp.maxGrade);
    rp.hardGrade = optField(L, 2, "hard_grade", rp.maxGrade);
    rp.margin = optField(L, 2, "margin", rp.margin);
    rp.turnWeight = optField(L, 2, "turn_weight", rp.turnWeight);
    double width = optField(L, 2, "width", 12.0);

    std::vector<Vec3> path;
    for (const Vec2& q : routeOnTerrain(h, from, to, rp).points) path.push_back(Vec3(q.x, h(q.x, q.y), q.y));
    if (path.size() < 2)                       // no route within the grade: a straight road
        path = {Vec3(from.x, h(from.x, from.y), from.y), Vec3(to.x, h(to.x, to.y), to.y)};

    // Optional spline smoothing (ADR-0048): turn the routed polyline into a curve.
    lua_getfield(L, 2, "smooth");
    bool smooth = lua_toboolean(L, -1);
    lua_pop(L, 1);
    if (smooth && path.size() >= 3) {
        double chordTol = optField(L, 2, "chord_tol", 0.5);
        double decimate = optField(L, 2, "decimate", rp.cell * 0.6);
        double minRadius = optField(L, 2, "min_radius", 0.0);
        if (minRadius > 0)        // guaranteed radius so the widened ribbon can't fold
            path = roundRoadCorners(path, minRadius, chordTol, decimate);
        else                      // organic curve, no curvature bound
            path = smoothCentripetalCatmullRom(path, /*closed=*/false, chordTol, decimate);
    }

    // Emit the polyline as a chain layout: nodes 1..n, edges joining consecutive.
    lua_createtable(L, 0, 3);
    lua_createtable(L, static_cast<int>(path.size()), 0);            // nodes
    for (std::size_t i = 0; i < path.size(); ++i) {
        lua_createtable(L, 0, 3);
        lua_pushnumber(L, path[i].x); lua_setfield(L, -2, "x");
        lua_pushnumber(L, path[i].z); lua_setfield(L, -2, "z");
        lua_pushnumber(L, path[i].y); lua_setfield(L, -2, "y");   // the ground under it
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "nodes");
    lua_createtable(L, static_cast<int>(path.size() - 1), 0);        // edges
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        lua_createtable(L, 0, 3);
        lua_pushinteger(L, static_cast<lua_Integer>(i + 1)); lua_setfield(L, -2, "a");
        lua_pushinteger(L, static_cast<lua_Integer>(i + 2)); lua_setfield(L, -2, "b");
        lua_pushnumber(L, width); lua_setfield(L, -2, "width");
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    lua_setfield(L, -2, "edges");
    lua_newtable(L); lua_setfield(L, -2, "blocks");                  // no blocks
    return 1;
}

// HeightField methods (immutable composition).
int l_height_add(lua_State* L) { pushHeight(L, heightAdd(checkHeight(L, 1), checkHeight(L, 2))); return 1; }
int l_height_mul(lua_State* L) { pushHeight(L, heightMul(checkHeight(L, 1), checkHeight(L, 2))); return 1; }
int l_height_max(lua_State* L) { pushHeight(L, heightMax(checkHeight(L, 1), checkHeight(L, 2))); return 1; }
int l_height_min(lua_State* L) { pushHeight(L, heightMin(checkHeight(L, 1), checkHeight(L, 2))); return 1; }
int l_height_scale(lua_State* L) { pushHeight(L, heightScale(checkHeight(L, 1), luaL_checknumber(L, 2))); return 1; }
int l_height_mix(lua_State* L) {
    pushHeight(L, heightMix(checkHeight(L, 1), checkHeight(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
int l_height_clamp(lua_State* L) {
    pushHeight(L, heightClamp(checkHeight(L, 1), luaL_checknumber(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
// h:at(x, z) -> height : sample the field (for draping a city on terrain).
int l_height_at(lua_State* L) {
    HeightField& h = checkHeight(L, 1);
    lua_pushnumber(L, h(luaL_checknumber(L, 2), luaL_checknumber(L, 3)));
    return 1;
}
// terrain.mesh(field, { size=, resolution=, color={r,g,b} }) -> mesh.
int l_terr_mesh(lua_State* L) {
    HeightField& h = checkHeight(L, 1);
    double size = optField(L, 2, "size", 200.0);
    int res = static_cast<int>(optField(L, 2, "resolution", 128));
    Vec3 color = optVec3Field(L, 2, "color", Vec3(0.34, 0.40, 0.28));
    pushMesh(L, std::make_shared<RenderMesh>(bakeHeightMesh(h, size, res, color)));
    return 1;
}
// terrain(params, seed) via __call (index 1 is the terrain table itself).
TerrainParams readTerrainParams(lua_State* L, int idx);   // defined below
int l_terrain_preset(lua_State* L) {
    TerrainParams p = readTerrainParams(L, 2);
    auto seed = static_cast<uint32_t>(luaL_optinteger(L, 3, 0));
    pushMesh(L, std::make_shared<RenderMesh>(generateTerrain(p, Noise(seed))));
    return 1;
}

// city.road_builders() -> array of names. The road builders THIS BUILD has
// (roads module, ADR-0089): "lattice" is the swept lattice every shipped level
// is built with; "lanes" is the lane-atomic builder once it is folded in. A
// level or a recipe chooses one by writing `builder = "<name>"` into its road
// block -- selection is data, so a script picks a builder without a rebuild.
int l_city_road_builders(lua_State* L) {
    const std::vector<std::string> names = roads::roadBuilderNames();
    lua_createtable(L, static_cast<int>(names.size()), 0);
    for (std::size_t i = 0; i < names.size(); ++i) {
        lua_pushstring(L, names[i].c_str());
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    return 1;
}

// city.stroke{ points={{x,z},...}, width= | widths={...}, y=, color={r,g,b},
//   closed= } -> a flat ribbon mesh: the centerline stroked at the given width(s),
//   robust for any curve incl. tight bends and hairpins (ADR-0048). The
//   back-to-basics path-stroking primitive, terrain-free.
int l_city_stroke(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<Vec2> pts;
    lua_getfield(L, 1, "points");
    luaL_checktype(L, -1, LUA_TTABLE);
    lua_Integer np = luaL_len(L, -1);
    for (lua_Integer i = 1; i <= np; ++i) {
        lua_geti(L, -1, i);
        pts.push_back(Vec2(optField(L, -1, "x", 0.0), optField(L, -1, "z", 0.0)));
        lua_pop(L, 1);
    }
    lua_pop(L, 1);

    std::vector<double> hw;
    lua_getfield(L, 1, "widths");
    if (lua_istable(L, -1)) {
        lua_Integer nw = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= nw; ++i) {
            lua_geti(L, -1, i); hw.push_back(luaL_checknumber(L, -1) * 0.5); lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    if (hw.empty()) hw.push_back(optField(L, 1, "width", 8.0) * 0.5);

    double y = optField(L, 1, "y", 0.0);
    Vec3 color = optVec3Field(L, 1, "color", Vec3(0.10, 0.10, 0.11));
    bool closed = optBoolField(L, 1, "closed", false);
    pushMesh(L, std::make_shared<RenderMesh>(strokeRibbon(pts, hw, y, color, closed)));
    return 1;
}

// --- material.* : a baked material bundle for a part (ADR-0043) ---------------
// Applied to a part by world-planar projection — no authored UVs needed.
constexpr const char* kMaterialMt = "engine.procgen.Material";
using MaterialPtr = std::shared_ptr<ProcMaterial>;

void pushMaterial(lua_State* L, MaterialPtr m) {
    void* mem = lua_newuserdatauv(L, sizeof(MaterialPtr), 0);
    new (mem) MaterialPtr(std::move(m));
    luaL_setmetatable(L, kMaterialMt);
}
int materialGc(lua_State* L) {
    static_cast<MaterialPtr*>(lua_touserdata(L, 1))->~MaterialPtr();
    return 0;
}

// material.new{ albedo=Image, normal=Image, roughness=, metallic=, tile=, opacity=, two_sided=, emission=, surface=, indoor= }.
int l_material_new(lua_State* L) {
    auto m = std::make_shared<ProcMaterial>();
    if (lua_istable(L, 1)) {
        lua_getfield(L, 1, "albedo");
        if (auto* img = static_cast<ImagePtr*>(luaL_testudata(L, -1, kImageMt))) {
            m->albedo = **img; m->textured = true;
        }
        lua_pop(L, 1);
        lua_getfield(L, 1, "normal");
        if (auto* img = static_cast<ImagePtr*>(luaL_testudata(L, -1, kImageMt))) {
            m->normal = **img; m->textured = true;
        }
        lua_pop(L, 1);
        m->roughness = static_cast<float>(optField(L, 1, "roughness", m->roughness));
        m->metallic = static_cast<float>(optField(L, 1, "metallic", m->metallic));
        m->tile = optField(L, 1, "tile", m->tile);
        m->opacity = static_cast<float>(optField(L, 1, "opacity", m->opacity));
        // Two-sided: draw both faces. What a single transparent pane needs in
        // order to be visible from inside the car as well as outside, WITHOUT
        // being emitted twice at the same coordinates and blending twice.
        lua_getfield(L, 1, "two_sided");
        if (lua_isboolean(L, -1)) m->twoSided = lua_toboolean(L, -1) != 0;
        lua_pop(L, 1);
        lua_getfield(L, 1, "emission");
        if (lua_istable(L, -1)) m->emission = checkVec3(L, -1);
        lua_pop(L, 1);
        // indoor = true: a room's own surface (RenderMaterial::FLAG_INDOOR; a model's room, ADR-0652)
        lua_getfield(L, 1, "indoor");
        if (lua_isboolean(L, -1)) m->indoor = lua_toboolean(L, -1) != 0;
        lua_pop(L, 1);
        // An analytic surface ("roadmarkings"/"lanes", "asphalt", ...) read from the
        // mesh's own UV at shade time — distinct from a baked albedo/normal texture.
        lua_getfield(L, 1, "surface");
        if (const char* s = lua_tostring(L, -1))
            m->surface = static_cast<int>(surfaceFromName(s));
        lua_pop(L, 1);
    }
    pushMaterial(L, std::move(m));
    return 1;
}

// --- model.* : the composable procedural model value (ADR-0042 Phase 3) --------
// A Model accumulates part meshes + instance groups, so a recipe can return a
// whole block/scene, not just one mesh. Models compose via :merge, so parts nest
// into collections nest into a city. :flatten bridges to single-mesh consumers.
constexpr const char* kModelMt = "engine.procgen.Model";
using ModelPtr = std::shared_ptr<ProcModel>;

void pushModel(lua_State* L, ModelPtr m) {
    void* mem = lua_newuserdatauv(L, sizeof(ModelPtr), 0);
    new (mem) ModelPtr(std::move(m));
    luaL_setmetatable(L, kModelMt);
}
ProcModel& checkModel(lua_State* L, int idx) {
    return **static_cast<ModelPtr*>(luaL_checkudata(L, idx, kModelMt));
}
int modelGc(lua_State* L) {
    static_cast<ModelPtr*>(lua_touserdata(L, 1))->~ModelPtr();
    return 0;
}

// A model that may be changed: every word that adds to a model or alters it takes its model through this. A model
// kept in the model store is shared by everything that shows it, so it is refused.
void refuseFrozen(lua_State* L, const ProcModel& m) {
    if (m.frozen) luaL_error(L, "the model '%s' is kept in the model store and shared, so it cannot be changed; use it as a piece (m:use)", m.name.c_str());
}
ProcModel& openModel(lua_State* L, int idx) {
    ProcModel& m = checkModel(L, idx);
    refuseFrozen(L, m);
    return m;
}

// model.new([name]) -> an empty Model. The name ("tire") is what a file written from it calls each copy of it.
int l_model_new(lua_State* L) {
    ModelPtr m = std::make_shared<ProcModel>();
    if (lua_type(L, 1) == LUA_TSTRING) m->name = lua_tostring(L, 1);
    pushModel(L, std::move(m));
    return 1;
}

// m:name() -> the model's name ("" when it has none).
int l_model_name(lua_State* L) {
    lua_pushstring(L, checkModel(L, 1).name.c_str());
    return 1;
}

// --- the model store (scripting/model_recipes.h) ---------------------------------------------------------------------
int l_model_get_closed(lua_State* L) { return luaL_error(L, "this host keeps no named models (openModelStore)"); }

constexpr const char* kModelGetterMt = "engine.procgen.ModelGetter";
int modelGetterGc(lua_State* L) {
    static_cast<ModelGetter*>(lua_touserdata(L, 1))->~ModelGetter();
    return 0;
}

// model.get(name) -> model : the one model kept under that name in the model store, built if it has to be. Frozen:
// use it as a piece.
int l_model_get(lua_State* L) {
    const ModelGetter& get = *static_cast<ModelGetter*>(lua_touserdata(L, lua_upvalueindex(1)));
    ModelPtr model;
    {
        std::string why;
        const std::string name = luaL_checkstring(L, 1);
        model = std::const_pointer_cast<ProcModel>(get(name, &why));   // frozen: the changing words refuse it
        if (model == nullptr) lua_pushstring(L, why.c_str());          // the reason outlives these strings
    }
    if (model == nullptr) return luaL_error(L, "model.get: %s", lua_tostring(L, -1));
    pushModel(L, std::move(model));
    return 1;
}

// --- model files (procgen/model_file.h) ----------------------------------------------------------------------------
// Until a host calls openModelFiles, the VM has no way to a file.
int l_model_from_files_closed(lua_State* L) { return luaL_error(L, "this host loads no model files (openModelFiles)"); }

constexpr const char* kModelFilesMt = "engine.procgen.ModelFileSource";
int modelFilesGc(lua_State* L) {
    static_cast<ModelFileSource*>(lua_touserdata(L, 1))->~ModelFileSource();
    return 0;
}

// A file's name as a script may give it: letters, digits, `_`, `-`, `.`, ending .glb or .gltf, and no "..".
bool modelFileNameOk(const std::string& name) {
    if (name.empty() || name.find("..") != std::string::npos) return false;
    for (const char c : name)
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.')) return false;
    return (name.size() > 4 && name.compare(name.size() - 4, 4, ".glb") == 0) || (name.size() > 5 && name.compare(name.size() - 5, 5, ".gltf") == 0);
}

// The shared end of both words: the names at stack `namesIdx` (an array) resolved through the host and read. Leaves
// the model on the stack; on any failure raises a Lua error (with no C++ object alive).
int loadModelFromLua(lua_State* L, int namesIdx, int distancesIdx, const char* modelName) {
    const ModelFileSource& source = *static_cast<ModelFileSource*>(lua_touserdata(L, lua_upvalueindex(1)));
    ModelPtr loaded;
    {
        std::string why;
        std::vector<std::string> paths, notes;
        std::vector<Real> distances;
        const lua_Integer n = luaL_len(L, namesIdx);
        for (lua_Integer i = 1; i <= n && why.empty(); ++i) {
            lua_geti(L, namesIdx, i);
            const std::string name = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
            lua_pop(L, 1);
            if (!modelFileNameOk(name)) { why = "'" + name + "' is not a model file's name (letters, digits, _ - . only, ending .glb or .gltf)"; break; }
            const std::string path = source(name);
            if (path.empty()) why = "no model file named '" + name + "'";
            else paths.push_back(path);
        }
        if (why.empty() && paths.empty()) why = "no files given";
        if (why.empty() && distancesIdx != 0) {
            const lua_Integer d = luaL_len(L, distancesIdx);
            for (lua_Integer i = 1; i <= d; ++i) {
                lua_geti(L, distancesIdx, i);
                distances.push_back(static_cast<Real>(lua_tonumber(L, -1)));
                lua_pop(L, 1);
            }
        }
        if (why.empty()) {
            const std::shared_ptr<ProcModel> read = loadModelFiles(paths, distances, &why, &notes);
            if (read != nullptr) {
                loaded = read;
                if (modelName != nullptr) loaded->name = modelName;
                for (const std::string& note : notes) LOG_WARN << "[model file] " << note;
            }
        }
        if (loaded == nullptr) lua_pushstring(L, why.c_str());   // the reason outlives these strings
    }
    if (loaded == nullptr) return luaL_error(L, "model file: %s", lua_tostring(L, -1));
    pushModel(L, std::move(loaded));
    return 1;
}

// model.from_file("crane.glb") -> model : one file, its levels of detail (if any) by `_lod<N>` names inside it.
int l_model_from_file(lua_State* L) {
    luaL_checkstring(L, 1);
    lua_newtable(L);
    lua_pushvalue(L, 1);
    lua_seti(L, -2, 1);
    return loadModelFromLua(L, lua_gettop(L), 0, nullptr);
}

// model.from_files{ levels = { "high.glb", "mid.glb", "low.glb" }, distances = { 0, 40, 150 }, name = "crane" } -> model
// : the full model's file first; each later file is a level of detail, its meshes matched to the first file's nodes
// by name.
int l_model_from_files(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    lua_getfield(L, 1, "levels");
    if (!lua_istable(L, -1)) return luaL_error(L, "model.from_files{ levels = { \"file.glb\", ... } }");
    const int names = lua_gettop(L);
    lua_getfield(L, 1, "distances");
    const int distances = lua_istable(L, -1) ? lua_gettop(L) : 0;
    lua_getfield(L, 1, "name");
    const char* name = lua_isstring(L, -1) ? lua_tostring(L, -1) : nullptr;   // stays on the stack while it is read
    return loadModelFromLua(L, names, distances, name);
}

// What a part is made of, from the argument at `idx`: a Material, the NAME of one the model holds (m:material), or
// nothing for the plain material. Returns the index in the model's table. A name the model lacks stops the recipe.
int materialArg(lua_State* L, int idx, ProcModel& m) {
    if (MaterialPtr* mat = static_cast<MaterialPtr*>(luaL_testudata(L, idx, kMaterialMt))) return m.addMaterial("", *mat);
    if (lua_type(L, idx) == LUA_TSTRING) {
        const char* name = lua_tostring(L, idx);
        const int found = m.findMaterial(name);
        if (found < 0) return luaL_error(L, "the model has no material named '%s' (name one with m:material)", name);
        return found;
    }
    return 0;
}

// Which level of detail something belongs to, from `{ level = n }` in the table at `opts` (0 or not a table: none
// given). Lua counts levels from 1, the full model; returns the index from 0. A level the model lacks stops the recipe.
int levelOpt(lua_State* L, int opts, const ProcModel& m) {
    if (opts == 0 || !lua_istable(L, opts)) return 0;
    lua_getfield(L, opts, "level");
    if (lua_isnil(L, -1)) { lua_pop(L, 1); return 0; }
    const lua_Integer n = luaL_checkinteger(L, -1);
    lua_pop(L, 1);
    if (n < 1 || n > static_cast<lua_Integer>(m.levelFrom.size()))
        return luaL_error(L, "the model has no level %d (it has %d; add one with m:level)", static_cast<int>(n), static_cast<int>(m.levelFrom.size()));
    return static_cast<int>(n) - 1;
}

// A part from the arguments (mesh [, material] [, { level = n }]) starting at stack slot 2, hung on `node`.
// WHAT MADE THIS: the line of the RECIPE that is running now. The outermost Lua frame is the recipe's own chunk;
// a library it calls is another chunk. The line wanted is the deepest one that is still in the recipe's chunk: a
// part added inside truss.build is put down to the recipe's line that called truss.build, and a part added inside
// a function the recipe defines itself to the line in that function, which is the line its author wrote. 0 when no
// script is running.
int recipeLine(lua_State* L) {
    lua_Debug ar;
    std::vector<std::pair<std::string, int>> frames;    // innermost first: (the chunk it is in, its line)
    for (int level = 0; lua_getstack(L, level, &ar) != 0; ++level) {
        if (lua_getinfo(L, "Sl", &ar) == 0 || ar.currentline <= 0) continue;
        frames.emplace_back(ar.source != nullptr ? ar.source : "", ar.currentline);
    }
    if (frames.empty()) return 0;
    const std::string& recipe = frames.back().first;
    for (const std::pair<std::string, int>& f : frames)
        if (f.first == recipe) return f.second;
    return frames.back().second;
}

void addPart(lua_State* L, ProcModel& m, int node) {
    const int material = materialArg(L, 3, m);   // first: an error here must leave no mesh half made
    const int level = levelOpt(L, lua_istable(L, 4) ? 4 : (lua_istable(L, 3) ? 3 : 0), m);
    ProcPart part;
    part.mesh = checkMesh(L, 2);
    part.material = material;
    part.node = node;
    part.level = level;
    part.line = recipeLine(L);
    m.parts.push_back(std::move(part));
}

// The shared body of m:marker and n:marker: (name [, { pos = {x,y,z}, turn = {x,y,z}, size = metres or { w, h, d }, role = "seat" }]): a "room" with a box is a room (ADR-0652)
// from stack slot 2, on `node`. `turn` is in degrees, as a node's is; the marker faces along its own +z.
void addMarkerFromLua(lua_State* L, ProcModel& m, int node) {
    const char* name = luaL_checkstring(L, 2);
    if (name[0] == '\0') { luaL_error(L, "a marker needs a name"); return; }
    if (m.findMarker(name) != nullptr) { luaL_error(L, "the model already has a marker named '%s'", name); return; }
    ProcFrame frame;
    Real size = 0;
    Vec3 box(0, 0, 0);
    const char* role = "point";
    if (!lua_isnoneornil(L, 3)) {
        luaL_checktype(L, 3, LUA_TTABLE);
        frame.position = optVec3Field(L, 3, "pos", Vec3(0, 0, 0));
        frame.rotation = Quat::fromEuler(optVec3Field(L, 3, "turn", Vec3(0, 0, 0)) * DEG_TO_RAD);
        // (size: metres, or a box { w, h, d } -- a room's, ADR-0652)
        lua_getfield(L, 3, "size");
        if (lua_istable(L, -1)) box = checkVec3(L, -1);
        else if (!lua_isnil(L, -1)) size = static_cast<Real>(luaL_checknumber(L, -1));
        lua_pop(L, 1);
        lua_getfield(L, 3, "role");                        // stays on the stack while `role` points into it
        if (!lua_isnil(L, -1)) role = luaL_checkstring(L, -1);
    }
    ProcMarker marker;
    marker.name = name;
    marker.role = role;
    marker.line = recipeLine(L);
    marker.frame = frame;
    marker.size = size;
    marker.box = box;
    m.addMarker(node, marker);
}

// m:add(mesh [, material] [, { level = n }]) -> m : append a part. `material` is a Material or the name of one the
// model holds (m:material); a textured one is laid world-planar, and with none the part is baked vertex-coloured.
// `level` is the level of detail it belongs to (m:level); without it, the full model. Chainable.
int l_model_add(lua_State* L) {
    addPart(L, openModel(L, 1), 0);
    lua_pushvalue(L, 1);
    return 1;
}

// --- nodes: the named pieces of a model (#191, model step 1) --------------------
// A node is a named place in the model with its own position and turn under its parent: the door under the car, the
// handle under the door. Lua holds a node as a small handle (the model and the node's number), so a recipe hangs
// meshes and further nodes on it:
//     local door = m:node("door_fl", { pos = { 0.8, 0.5, 1.1 }, turn = { 0, 20, 0 } })
//     door:add(door_mesh, paint)                       -- the mesh is in the door's own space
//     local handle = door:node("handle_fl", { pos = { 0, 0.4, -0.7 } })
// The model itself is the root: m:add puts a mesh there, exactly as before nodes existed.
constexpr const char* kNodeMt = "engine.procgen.ModelNode";
struct NodeRef {
    ModelPtr model;
    int index = 0;
};

void pushNode(lua_State* L, ModelPtr m, int index) {
    void* mem = lua_newuserdatauv(L, sizeof(NodeRef), 0);
    new (mem) NodeRef{std::move(m), index};
    luaL_setmetatable(L, kNodeMt);
}
NodeRef& checkNode(lua_State* L, int idx) { return *static_cast<NodeRef*>(luaL_checkudata(L, idx, kNodeMt)); }
int nodeGc(lua_State* L) {
    static_cast<NodeRef*>(lua_touserdata(L, 1))->~NodeRef();
    return 0;
}

// How a node may move, from the table at `idx`: { turn = {x,y,z} [, min =, max =] } or
// { slide = {x,y,z}, min =, max = }. The vector is the axis in the node's own space. A turn's limits are DEGREES
// and may be left out (a wheel turns without end); a slide's are metres and must be given. The node as placed is
// value 0, so the limits must have 0 between them. Raises a Lua error for anything else; `who` names the node.
ProcMotion readMotion(lua_State* L, int idx, const char* who) {
    luaL_checktype(L, idx, LUA_TTABLE);
    idx = lua_absindex(L, idx);
    ProcMotion motion;
    lua_getfield(L, idx, "turn");
    const bool turn = lua_istable(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, idx, "slide");
    const bool slide = lua_istable(L, -1);
    lua_pop(L, 1);
    if (turn == slide) { luaL_error(L, "node '%s': a motion is { turn = {x,y,z} } or { slide = {x,y,z} }, one of them", who); return motion; }
    const Vec3 axis = optVec3Field(L, idx, turn ? "turn" : "slide", Vec3(0, 1, 0));
    if (axis.length() < 1e-9) { luaL_error(L, "node '%s': the motion's axis has no length", who); return motion; }
    lua_getfield(L, idx, "min");
    lua_getfield(L, idx, "max");
    const bool hasMin = !lua_isnil(L, -2), hasMax = !lua_isnil(L, -1);
    lua_pop(L, 2);
    if (hasMin != hasMax) { luaL_error(L, "node '%s': give both min and max, or neither", who); return motion; }
    if (slide && !hasMin) { luaL_error(L, "node '%s': a slide needs min and max", who); return motion; }
    const double unit = turn ? DEG_TO_RAD : 1.0;
    const double lo = optField(L, idx, "min", 0.0) * unit, hi = optField(L, idx, "max", 0.0) * unit;
    if (hasMin && !(lo <= 0.0 && 0.0 <= hi)) {
        luaL_error(L, "node '%s': the node as placed is value 0, so min..max must have 0 between them", who);
        return motion;
    }
    motion.kind = turn ? ProcMotion::Kind::Turn : ProcMotion::Kind::Slide;
    motion.axis = normalize(axis);
    motion.limited = hasMin;
    motion.min = lo;
    motion.max = hi;
    return motion;
}

// The shared body of m:node and n:node: (name [, { parent = "name", pos = {x,y,z}, turn = {x,y,z}, motion = {...} }]) from stack
// slot 2, under `parent` unless the table names another. `turn` is in DEGREES (Glenn's call: degrees in Lua, radians
// in the engine), about x, then y, then z. A name already used, or a parent the model lacks, is an error in the
// recipe, raised here and not found later in the game.
// (No C++ object that owns memory is alive where an error is raised: a Lua error leaves the function by a long jump.)
int addNodeFromLua(lua_State* L, const ModelPtr& model, int parent) {
    const char* name = luaL_checkstring(L, 2);
    ProcFrame frame;
    if (!lua_isnoneornil(L, 3)) {
        luaL_checktype(L, 3, LUA_TTABLE);
        lua_getfield(L, 3, "parent");
        if (!lua_isnil(L, -1)) {
            const char* parentName = luaL_checkstring(L, -1);
            parent = model->findNode(parentName);
            if (parent < 0) return luaL_error(L, "node '%s': the model has no node named '%s' to be its parent", name, parentName);
        }
        lua_pop(L, 1);
        frame.position = optVec3Field(L, 3, "pos", Vec3(0, 0, 0));
        frame.rotation = Quat::fromEuler(optVec3Field(L, 3, "turn", Vec3(0, 0, 0)) * DEG_TO_RAD);
    }
    if (name[0] == '\0') return luaL_error(L, "a node needs a name");
    if (model->findNode(name) >= 0) return luaL_error(L, "the model already has a node named '%s'", name);
    ProcMotion motion;
    if (lua_istable(L, 3)) {
        lua_getfield(L, 3, "motion");
        if (!lua_isnil(L, -1)) motion = readMotion(L, -1, name);
        lua_pop(L, 1);
    }
    const int index = model->addNode(name, parent, frame);
    if (index >= 0) model->nodes[static_cast<std::size_t>(index)].line = recipeLine(L);
    model->nodes[static_cast<std::size_t>(index)].motion = motion;
    pushNode(L, model, index);
    return 1;
}

// m:node(name [, opts]) -> node : a new node under the root (or under opts.parent).
int l_model_node(lua_State* L) {
    refuseFrozen(L, checkModel(L, 1));
    return addNodeFromLua(L, *static_cast<ModelPtr*>(luaL_checkudata(L, 1, kModelMt)), 0);
}

// m:find(name) -> node | nil : the node with this name; "root" is the model itself as a node.
int l_model_find(lua_State* L) {
    const ModelPtr& model = *static_cast<ModelPtr*>(luaL_checkudata(L, 1, kModelMt));
    const int index = model->findNode(luaL_checkstring(L, 2));
    if (index < 0) lua_pushnil(L);
    else pushNode(L, model, index);
    return 1;
}

// m:material(name, material) -> m : give one of the model's materials a name, so a part can say m:add(mesh, "paint")
// and anything later can find "paint" on the model. One name, one material: naming a different one is an error.
int l_model_material(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    const char* name = luaL_checkstring(L, 2);
    const MaterialPtr& mat = *static_cast<MaterialPtr*>(luaL_checkudata(L, 3, kMaterialMt));
    if (name[0] == '\0') return luaL_error(L, "a material needs a name");
    if (m.addMaterial(name, mat) < 0) return luaL_error(L, "the model already has a different material named '%s'", name);
    lua_pushvalue(L, 1);
    return 1;
}

// m:has_material(name) -> boolean.
int l_model_has_material(lua_State* L) {
    lua_pushboolean(L, checkModel(L, 1).findMaterial(luaL_checkstring(L, 2)) >= 0);
    return 1;
}

// m:material_count() -> how many materials the model holds, the plain one included.
int l_model_material_count(lua_State* L) {
    lua_pushinteger(L, static_cast<lua_Integer>(checkModel(L, 1).materials.size()));
    return 1;
}

// m:marker(name [, opts]) -> m : a marker on the root. Chainable.
int l_model_marker(lua_State* L) {
    addMarkerFromLua(L, openModel(L, 1), 0);
    lua_pushvalue(L, 1);
    return 1;
}

// m:marker_at(name) -> {x,y,z}, {x,y,z} | nil : where a marker is in the model and the way it faces (its +z), through
// every node above it.
int l_model_marker_at(lua_State* L) {
    ProcFrame at;
    if (!checkModel(L, 1).markerFrame(luaL_checkstring(L, 2), at)) { lua_pushnil(L); return 1; }
    pushVec3(L, at.position);
    pushVec3(L, at.rotation.rotate(Vec3(0, 0, 1)));
    return 2;
}

int l_model_marker_count(lua_State* L) {
    lua_pushinteger(L, checkModel(L, 1).markerCount());
    return 1;
}

void addUseFromLua(lua_State* L, ProcModel& m, int node);   // below, with the uses

// The shared body of m:shape and n:shape: (name, spec) from stack slot 2, on `node`. A COLLISION SHAPE: a simple solid
// that stands in for the model when things bump into it, in the node's own space so it goes with the node.
//   { box = {w, h, d} } | { sphere = radius } | { capsule = { radius =, height = } }   (height: the straight part)
//   | { hull = mesh } (the convex shape round the mesh's points) | { mesh = mesh } (its triangles; static things only)
// with pos = {x,y,z}, turn = {x,y,z} in degrees (a capsule's length runs along its own y), friction =.
void addShapeFromLua(lua_State* L, ProcModel& m, int node) {
    const char* name = luaL_checkstring(L, 2);
    luaL_checktype(L, 3, LUA_TTABLE);
    if (name[0] == '\0') { luaL_error(L, "a collision shape needs a name"); return; }
    if (m.findShape(name) != nullptr) { luaL_error(L, "the model already has a collision shape named '%s'", name); return; }
    int kinds = 0;
    for (const char* key : {"box", "sphere", "capsule", "hull", "mesh"}) {
        lua_getfield(L, 3, key);
        kinds += lua_isnil(L, -1) ? 0 : 1;
        lua_pop(L, 1);
    }
    if (kinds != 1) { luaL_error(L, "collision shape '%s': give one of box, sphere, capsule, hull, mesh", name); return; }
    // every value is read before the shape (which owns memory) is made, so an error leaves nothing half built
    const Vec3 pos = optVec3Field(L, 3, "pos", Vec3(0, 0, 0));
    const Quat turn = Quat::fromEuler(optVec3Field(L, 3, "turn", Vec3(0, 0, 0)) * DEG_TO_RAD);
    const Real friction = static_cast<Real>(optField(L, 3, "friction", ProcCollider{}.friction));
    ProcCollider::Kind kind = ProcCollider::Kind::Box;
    Vec3 half(0.5, 0.5, 0.5);
    Real radius = 0.5, halfHeight = 0.5;
    const RenderMesh* mesh = nullptr;
    lua_getfield(L, 3, "box");
    if (!lua_isnil(L, -1)) half = checkVec3(L, -1) * 0.5;
    lua_pop(L, 1);
    lua_getfield(L, 3, "sphere");
    if (!lua_isnil(L, -1)) { kind = ProcCollider::Kind::Sphere; radius = static_cast<Real>(luaL_checknumber(L, -1)); }
    lua_pop(L, 1);
    lua_getfield(L, 3, "capsule");
    if (!lua_isnil(L, -1)) {
        luaL_checktype(L, -1, LUA_TTABLE);
        kind = ProcCollider::Kind::Capsule;
        const int ct = lua_absindex(L, -1);
        radius = static_cast<Real>(optField(L, ct, "radius", 0.5));
        halfHeight = static_cast<Real>(optField(L, ct, "height", 1.0) * 0.5);
    }
    lua_pop(L, 1);
    lua_getfield(L, 3, "hull");
    if (!lua_isnil(L, -1)) { kind = ProcCollider::Kind::Hull; mesh = &checkMesh(L, -1); }
    lua_pop(L, 1);
    lua_getfield(L, 3, "mesh");
    if (!lua_isnil(L, -1)) { kind = ProcCollider::Kind::Mesh; mesh = &checkMesh(L, -1); }
    lua_pop(L, 1);
    if (kind == ProcCollider::Kind::Hull && MeshBuilder::hullMesh([&] {
            std::vector<Vec3> pts;
            for (const Vertex& v : mesh->vertices) pts.push_back(v.position);
            return pts;
        }()).indices.empty()) {
        luaL_error(L, "collision shape '%s': the hull's points are too few or all in one plane", name);
        return;
    }
    ProcCollider c;
    c.kind = kind;
    c.name = name;
    c.node = node;
    if (mesh != nullptr) c.mesh = *mesh;
    c.center = pos;
    c.rotation = turn;
    c.halfExtent = half;
    c.radius = radius;
    c.halfHeight = halfHeight;
    c.friction = friction;
    c.line = recipeLine(L);
    m.addShape(c);
}

// m:shape(name, spec) -> m : a collision shape on the root (see addShapeFromLua). Chainable.
int l_model_shape(lua_State* L) {
    addShapeFromLua(L, openModel(L, 1), 0);
    lua_pushvalue(L, 1);
    return 1;
}

// n:shape(name, spec) -> n : a collision shape on this node, in the node's own space. Chainable.
int l_node_shape(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    addShapeFromLua(L, *n.model, n.index);
    lua_pushvalue(L, 1);
    return 1;
}

// n:use(piece [, placements] [, opts]) -> n : place another model (or a mesh) on this node: once at the node, or at
// each placement given in the node's space. What is inside the piece is reached through this node's name,
// "wheel_fl/valve". Chainable.
int l_node_use(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    addUseFromLua(L, *n.model, n.index);
    lua_pushvalue(L, 1);
    return 1;
}

// n:marker(name [, opts]) -> n : a marker on this node, placed in the node's own space. Chainable.
int l_node_marker(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    addMarkerFromLua(L, *n.model, n.index);
    lua_pushvalue(L, 1);
    return 1;
}

int l_model_node_count(lua_State* L) {
    lua_pushinteger(L, static_cast<lua_Integer>(checkModel(L, 1).nodes.size()));
    return 1;
}

// n:node(name [, opts]) -> node : a new node under this one.
int l_node_node(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    return addNodeFromLua(L, n.model, n.index);
}

// n:add(mesh [, material]) -> n : a part hung on this node, its mesh in the node's own space. Chainable.
int l_node_add(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    addPart(L, *n.model, n.index);
    lua_pushvalue(L, 1);
    return 1;
}

int l_node_name(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    lua_pushstring(L, n.model->nodes[static_cast<std::size_t>(n.index)].name.c_str());
    return 1;
}

// n:parent() -> node | nil : the node this one hangs under; nil for the root.
int l_node_parent(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    const int parent = n.model->nodes[static_cast<std::size_t>(n.index)].parent;
    if (parent < 0) lua_pushnil(L);
    else pushNode(L, n.model, parent);
    return 1;
}

// n:motion{ turn = {x,y,z} [, min =, max =] } | n:motion{ slide = {x,y,z}, min =, max = } -> n : how this node may
// move (see readMotion). The root does not move. Chainable.
int l_node_motion(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    refuseFrozen(L, *n.model);
    if (n.index == 0) return luaL_error(L, "the root does not move: put what moves on a node");
    // The name is copied to Lua's stack, so no C++ string is alive if readMotion raises.
    lua_pushstring(L, n.model->nodes[static_cast<std::size_t>(n.index)].name.c_str());
    const ProcMotion motion = readMotion(L, 2, lua_tostring(L, -1));
    lua_pop(L, 1);
    n.model->nodes[static_cast<std::size_t>(n.index)].motion = motion;
    lua_pushvalue(L, 1);
    return 1;
}

// n:point({x,y,z}) -> {x,y,z} : a point given in this node's space, in the model's space. Where a child's corner
// really is, for a recipe that has to line something up with it.
int l_node_point(lua_State* L) {
    const NodeRef& n = checkNode(L, 1);
    pushVec3(L, n.model->nodeFrame(n.index).point(checkVec3(L, 2)));
    return 1;
}

// --- uses: another model placed in this one, stored once (#191, model step 3) --------------------------------------
// The piece of a use, from the argument at `idx`: a Model (shared: used from four nodes it is still one piece) or a
// bare Mesh, which becomes a piece of that one mesh. `opts` (when a table) may give a bare mesh its look:
// { roughness =, metallic =, alpha_foliage = }. A piece that reaches back to the model using it is an error.
std::shared_ptr<const ProcModel> pieceArg(lua_State* L, int idx, int opts, const ProcModel& user) {
    if (ModelPtr* mdl = static_cast<ModelPtr*>(luaL_testudata(L, idx, kModelMt))) {
        if ((*mdl)->reaches(&user)) { luaL_error(L, "a model cannot use itself, or a piece that uses it"); return nullptr; }
        return *mdl;
    }
    const RenderMesh& mesh = checkMesh(L, idx);
    std::shared_ptr<ProcMaterial> look;
    if (opts != 0 && lua_istable(L, opts)) {   // 0: the caller was given no options
        const ProcMaterial plain;
        const float roughness = static_cast<float>(optField(L, opts, "roughness", plain.roughness));
        const float metallic = static_cast<float>(optField(L, opts, "metallic", plain.metallic));
        const bool leaf = optBoolField(L, opts, "alpha_foliage", false);
        if (roughness != plain.roughness || metallic != plain.metallic || leaf) {
            look = std::make_shared<ProcMaterial>();
            look->roughness = roughness;
            look->metallic = metallic;
            look->alphaFoliage = leaf;
        }
    }
    return ProcModel::ofMesh(mesh, look);
}

// opts.collide on a use: solidify every copy. "mesh" stamps the piece's triangles at each copy; a
// { shape="capsule", radius=, height= } (or box/sphere) table places one primitive collider per copy -- the right
// shape for a lamp post (a thin capsule), exactly.
void readUseCollision(lua_State* L, int opts, ProcUse& g) {
    if (opts == 0 || !lua_istable(L, opts)) return;   // 0: the caller was given no options
    lua_getfield(L, opts, "collide");
    if (lua_isstring(L, -1) && std::strcmp(lua_tostring(L, -1), "mesh") == 0) {
        g.collision = InstanceCollision::Mesh;
    } else if (lua_istable(L, -1)) {
        int ct = lua_absindex(L, -1);
        std::string shape = optStrField(L, ct, "shape", "capsule");
        g.colliderFriction =
            static_cast<Real>(optField(L, ct, "friction", g.colliderFriction));
        if (shape == "box") {
            g.collision = InstanceCollision::Box;
            g.colliderHalfExtent = optVec3Field(L, ct, "size", Vec3(1, 1, 1)) * 0.5;
        } else if (shape == "sphere") {
            g.collision = InstanceCollision::Sphere;
            g.colliderRadius = static_cast<Real>(optField(L, ct, "radius", g.colliderRadius));
        } else {
            g.collision = InstanceCollision::Capsule;
            g.colliderRadius = static_cast<Real>(optField(L, ct, "radius", g.colliderRadius));
            g.colliderHalfHeight =
                static_cast<Real>(optField(L, ct, "height", g.colliderHalfHeight * 2.0) * 0.5);
        }
    }
    lua_pop(L, 1);
}

// The placements of a use, from the array at `idx`: each { pos = {x,y,z}, scale = number } and a rotation. The
// model's words give the rotation as `turn = {x,y,z}` in DEGREES, like a node's, or as `up = {x,y,z}` (and `spin`); m:add_instances, the older word,
// gives `yaw` in radians about the vertical, and its recipes keep working.
void readPlacements(lua_State* L, int idx, bool yawRadians, std::vector<ProcPlacement>& out) {
    luaL_checktype(L, idx, LUA_TTABLE);
    const lua_Integer n = luaL_len(L, idx);
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_geti(L, idx, i);
        ProcPlacement p;
        p.position = optVec3Field(L, -1, "pos", Vec3(0, 0, 0));
        if (yawRadians) p.rotation = Quat::fromAxisAngle(Vec3(0, 1, 0), static_cast<Real>(optField(L, -1, "yaw", 0.0)));
        else p.rotation = Quat::fromEuler(optVec3Field(L, -1, "turn", Vec3(0, 0, 0)) * DEG_TO_RAD);
        // `up = {x,y,z}`: stand the piece's own +y along this direction (a bolt on a sloping plate), by the shortest
        // turn; `spin` (degrees) then turns it about that direction. Given in place of `turn`.
        if (!yawRadians) {
            lua_getfield(L, -1, "up");
            const bool hasUp = lua_istable(L, -1);
            lua_pop(L, 1);
            if (hasUp) {
                const Vec3 up = optVec3Field(L, -1, "up", Vec3(0, 1, 0));
                if (up.lengthSquared() < 1e-20) luaL_error(L, "a placement's `up` has no length");
                const Vec3 to = normalize(up), from(0, 1, 0);
                const Vec3 axis = cross(from, to);
                const Real c = dot(from, to);
                Quat stand;                                                    // +y already
                if (axis.lengthSquared() > 1e-20) stand = Quat::fromAxisAngle(normalize(axis), std::acos(std::clamp(c, Real(-1), Real(1))));
                else if (c < 0) stand = Quat::fromAxisAngle(Vec3(1, 0, 0), 3.14159265358979323846);   // straight down
                p.rotation = Quat::fromAxisAngle(to, static_cast<Real>(optField(L, -1, "spin", 0.0)) * DEG_TO_RAD) * stand;
            }
        }
        p.scale = static_cast<Real>(optField(L, -1, "scale", 1.0));
        out.push_back(p);
        lua_pop(L, 1);
    }
}

// The shared body of m:use and n:use: (piece [, placements] [, opts]) from stack slot 2, on `node`. Without
// placements the piece is placed once, at the node itself. opts: { collide = ... } and, for a bare mesh, its look.
void addUseFromLua(lua_State* L, ProcModel& m, int node) {
    // placements are an array; opts are a table with named fields. One table after the piece is told apart by that.
    int placements = 0, opts = 0;
    if (lua_istable(L, 3) && (luaL_len(L, 3) > 0 || lua_istable(L, 4))) { placements = 3; opts = 4; }
    else if (lua_istable(L, 3)) opts = 3;
    else if (lua_isnoneornil(L, 3) && lua_istable(L, 4)) opts = 4;   // use(piece, nil, opts): no placements, opts kept
    const int level = levelOpt(L, opts, m);
    ProcUse use;
    use.piece = pieceArg(L, 2, opts, m);
    use.node = node;
    use.level = level;
    use.line = recipeLine(L);
    if (placements != 0) readPlacements(L, placements, false, use.placements);
    else use.placements.push_back(ProcPlacement{});
    readUseCollision(L, opts, use);
    m.uses.push_back(std::move(use));
}

// m:level(distance [, { simplify = ratio, max_error = metres }]) -> n : add a level of detail, drawn from `distance`
// metres away, and return its number (the full model is level 1, so the first one added is 2). Put things in it with
// { level = n } on m:add, n:add and m:use / n:use. With `simplify` the level is made from the full one: each part a
// simpler copy keeping `ratio` of its triangles (MeshBuilder::simplifiedSurface, what mesh.simplify calls), on the
// same node in the same material. Each new level must be farther than the last.
int l_model_level(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    const double distance = luaL_checknumber(L, 2);
    if (!(distance > m.levelFrom.back()))
        return luaL_error(L, "a level must be farther than the last one (%f m)", static_cast<double>(m.levelFrom.back()));
    int level = -1;
    if (lua_istable(L, 3) && optNumField(L, 3, "simplify", -1.0) >= 0.0) {
        const double ratio = optNumField(L, 3, "simplify", 0.5);
        if (ratio > 1.0) return luaL_error(L, "simplify is the share of triangles kept, 0 to 1");
        level = addSimplifiedLevel(m, distance, ratio, optNumField(L, 3, "max_error", -1.0));
    } else {
        level = m.addLevel(distance);
    }
    lua_pushinteger(L, level + 1);
    return 1;
}

// m:levels() -> { 0, 40, 150 } : the distance each level of detail is drawn from, the full model first.
int l_model_levels(lua_State* L) {
    const ProcModel& m = checkModel(L, 1);
    lua_newtable(L);
    for (std::size_t i = 0; i < m.levelFrom.size(); ++i) {
        lua_pushnumber(L, m.levelFrom[i]);
        lua_seti(L, -2, static_cast<lua_Integer>(i) + 1);
    }
    return 1;
}

// m:posed{ name = value, ... } -> model : the model held in a pose, as a new model; `m` is not changed. A value is
// DEGREES for a node that turns and metres for one that slides, and stops at the node's limits. A moving node inside
// a used piece is named through the node that uses it: m:posed{ ["door_fl/window"] = -0.2 }.
int l_model_posed(lua_State* L) {
    const ProcModel& m = checkModel(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    ModelPtr held;
    {
        ProcPose pose;
        std::string why;
        lua_pushnil(L);
        while (why.empty() && lua_next(L, 2) != 0) {
            if (lua_type(L, -2) != LUA_TSTRING || !lua_isnumber(L, -1)) {
                why = "a pose is { name = number, ... }";
            } else {
                const std::string name = lua_tostring(L, -2);
                const ProcNode* joint = m.jointAt(name);
                if (joint == nullptr) why = "the model has no moving node named '" + name + "'";
                else pose.values[name] = lua_tonumber(L, -1) * (joint->motion.kind == ProcMotion::Kind::Turn ? DEG_TO_RAD : 1.0);
            }
            lua_pop(L, 1);
        }
        if (why.empty()) held = posedModel(m, pose, &why);
        if (held == nullptr) { lua_settop(L, 2); lua_pushstring(L, why.c_str()); }   // the reason outlives these strings
    }
    if (held == nullptr) return luaL_error(L, "posed: %s", lua_tostring(L, -1));
    pushModel(L, std::move(held));
    return 1;
}

// m:joints() -> { { name =, kind = "turn" | "slide", axis = {x,y,z}, min =, max = }, ... } : the model's own moving
// nodes, in the order they were made. min and max are degrees for a turn, metres for a slide, and absent for a turn
// with no end.
int l_model_joints(lua_State* L) {
    const ProcModel& m = checkModel(L, 1);
    lua_newtable(L);
    lua_Integer count = 0;
    for (const ProcNode& n : m.nodes) {
        if (n.motion.kind == ProcMotion::Kind::None) continue;
        const bool turn = n.motion.kind == ProcMotion::Kind::Turn;
        lua_newtable(L);
        lua_pushstring(L, n.name.c_str()); lua_setfield(L, -2, "name");
        lua_pushstring(L, turn ? "turn" : "slide"); lua_setfield(L, -2, "kind");
        pushVec3(L, n.motion.axis); lua_setfield(L, -2, "axis");
        if (n.motion.limited) {
            const double unit = turn ? RAD_TO_DEG : 1.0;
            lua_pushnumber(L, n.motion.min * unit); lua_setfield(L, -2, "min");
            lua_pushnumber(L, n.motion.max * unit); lua_setfield(L, -2, "max");
        }
        lua_seti(L, -2, ++count);
    }
    return 1;
}

// m:mirrored() -> model : the model's mirrored twin, left to right (across x = 0 through its origin). A right door
// from the left door. A new model; `m` is not changed. For another plane, hang the twin on a turned node.
int l_model_mirrored(lua_State* L) {
    const ProcModel& m = checkModel(L, 1);
    ModelPtr twin;
    {
        std::string why;
        twin = mirroredModel(m, &why);
        if (twin == nullptr) lua_pushstring(L, why.c_str());   // the reason goes to Lua's stack; the string ends here
    }
    if (twin == nullptr) return luaL_error(L, "mirrored: %s", lua_tostring(L, -1));
    pushModel(L, std::move(twin));
    return 1;
}

// m:use(piece [, placements] [, opts]) -> m : place another model (or a mesh) in this one, on the root. Chainable.
int l_model_use(lua_State* L) {
    addUseFromLua(L, openModel(L, 1), 0);
    lua_pushvalue(L, 1);
    return 1;
}

// m:add_instances(mesh, placements [, opts]) -> m : place a prototype many times. The older word for m:use, kept
// for its recipes: placements is an array of { pos = {x,y,z}, yaw = radians, scale = number }; opts may set
// { roughness=, metallic=, alpha_foliage=, collide= }. Chainable.
int l_model_add_instances(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    const int level = levelOpt(L, 4, m);
    ProcUse use;
    use.piece = pieceArg(L, 2, 4, m);
    use.level = level;
    readPlacements(L, 3, true, use.placements);
    readUseCollision(L, 4, use);
    m.uses.push_back(std::move(use));
    lua_pushvalue(L, 1);
    return 1;
}

// m:collide(mesh [, {friction=}]) -> m : an exact static triangle-mesh collider
// from `mesh` (world space). The faithful collider for terrain, roads, and any
// solid shell — collision is the actual surface, not an approximation. Chainable.
int l_model_collide(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    ProcCollider c;
    c.kind = ProcCollider::Kind::Mesh;
    c.mesh = checkMesh(L, 2);
    if (lua_istable(L, 3))
        c.friction = static_cast<Real>(optField(L, 3, "friction", c.friction));
    m.colliders.push_back(std::move(c));
    lua_pushvalue(L, 1);
    return 1;
}

// m:add_solid(mesh [, material]) -> m : render the mesh AND collide with the
// same triangles. The default for built world geometry (a building shell, a
// foundation): what you see is exactly what you hit. Chainable.
int l_model_add_solid(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    const int material = materialArg(L, 3, m);
    RenderMesh mesh = checkMesh(L, 2);
    ProcPart part;
    part.mesh = mesh;
    part.material = material;
    m.parts.push_back(std::move(part));
    ProcCollider c;
    c.kind = ProcCollider::Kind::Mesh;
    c.mesh = std::move(mesh);
    m.colliders.push_back(std::move(c));
    lua_pushvalue(L, 1);
    return 1;
}

// m:add_collider(spec) -> m : a primitive collider, for a part whose true shape
// IS a primitive (a round tower is exactly a capsule). spec.shape = "box"
// (size={w,h,d}, yaw), "sphere" (radius), or "capsule" (radius, height); with
// center={x,y,z}, friction, motion ("static"|"dynamic"). Chainable.
int l_model_add_collider(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    ProcCollider c;
    std::string shape = optStrField(L, 2, "shape", "box");
    c.center = optVec3Field(L, 2, "center", c.center);
    c.rotation = Quat::fromAxisAngle(Vec3(0, 1, 0), static_cast<Real>(optField(L, 2, "yaw", 0.0)));
    c.friction = static_cast<Real>(optField(L, 2, "friction", c.friction));
    c.dynamic = optStrField(L, 2, "motion", "static") == std::string("dynamic");
    if (shape == "sphere") {
        c.kind = ProcCollider::Kind::Sphere;
        c.radius = static_cast<Real>(optField(L, 2, "radius", c.radius));
    } else if (shape == "capsule") {
        c.kind = ProcCollider::Kind::Capsule;
        c.radius = static_cast<Real>(optField(L, 2, "radius", c.radius));
        c.halfHeight = static_cast<Real>(optField(L, 2, "height", c.halfHeight * 2.0) * 0.5);
    } else {
        c.kind = ProcCollider::Kind::Box;
        c.halfExtent = optVec3Field(L, 2, "size", Vec3(1, 1, 1)) * 0.5;
    }
    m.colliders.push_back(std::move(c));
    lua_pushvalue(L, 1);
    return 1;
}

int l_model_collider_count(lua_State* L) {
    lua_pushinteger(L, static_cast<lua_Integer>(checkModel(L, 1).colliders.size()));
    return 1;
}

// m:merge(other) -> m : fold another Model's parts + instances into this one. The other model's nodes come across
// under this model's root; two nodes of one name is an error.
int l_model_merge(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    const ProcModel& other = checkModel(L, 2);
    if (&m == &other) return luaL_error(L, "a model cannot be merged into itself");
    bool merged = false;
    {
        std::string clash;
        merged = m.merge(other, &clash);
        if (!merged) lua_pushstring(L, clash.c_str());   // the name goes to Lua's stack; the string ends here
    }
    if (!merged) return luaL_error(L, "merge: the two models disagree on %s (both have one, and they are not the same)", lua_tostring(L, -1));
    lua_pushvalue(L, 1);
    return 1;
}

int l_model_part_count(lua_State* L) {
    lua_pushinteger(L, static_cast<lua_Integer>(checkModel(L, 1).parts.size()));
    return 1;
}
int l_model_instance_count(lua_State* L) {
    lua_pushinteger(L, checkModel(L, 1).instanceCount());
    return 1;
}

// m:flatten() -> mesh.
int l_model_flatten(lua_State* L) {
    pushMesh(L, std::make_shared<RenderMesh>(flattenModel(checkModel(L, 1))));
    return 1;
}

// m:conform(regions) -> m : record the cut/fill footprints (from terrain.conform)
// on the model so the loader grades the LEVEL terrain to meet the recipe's roads
// and pads. The recipe still builds its road/block meshes on the conformed field;
// this makes the walkable CDLOD ground agree. No-op if the level owns no terrain.
int l_model_conform(lua_State* L) {
    ProcModel& m = openModel(L, 1);
    RegionsVec& r = checkRegions(L, 2);
    m.flatten.insert(m.flatten.end(), r.begin(), r.end());
    lua_pushvalue(L, 1);
    return 1;
}

// The skin-side TreeParams (grammar fields are unused; the grammar is the
// module string passed to tree.skin).
TreeParams readTreeParams(lua_State* L, int idx) {
    TreeParams p;
    if (lua_isnoneornil(L, idx)) return p;
    luaL_checktype(L, idx, LUA_TTABLE);
    p.angleJitter  = static_cast<float>(optField(L, idx, "angle_jitter", p.angleJitter));
    p.phyllotaxis  = static_cast<float>(optField(L, idx, "phyllotaxis", p.phyllotaxis));
    p.tipRadius    = static_cast<float>(optField(L, idx, "tip_radius", p.tipRadius));
    p.pipeExponent = static_cast<float>(optField(L, idx, "pipe_exponent", p.pipeExponent));
    p.radiusScale  = static_cast<float>(optField(L, idx, "radius_scale", p.radiusScale));
    p.ringSegments = static_cast<int>(optField(L, idx, "ring_segments", p.ringSegments));
    p.barkVScale   = static_cast<float>(optField(L, idx, "bark_v_scale", p.barkVScale));
    p.droop        = static_cast<float>(optField(L, idx, "droop", p.droop));
    p.wander       = static_cast<float>(optField(L, idx, "wander", p.wander));
    p.rootCount    = static_cast<int>(optField(L, idx, "root_count", p.rootCount));
    p.rootSpread   = static_cast<float>(optField(L, idx, "root_spread", p.rootSpread));
    p.leafSize     = static_cast<float>(optField(L, idx, "leaf_size", p.leafSize));
    p.leavesPerTip = static_cast<int>(optField(L, idx, "leaves_per_tip", p.leavesPerTip));
    p.leafThickness = static_cast<float>(optField(L, idx, "leaf_thickness", p.leafThickness));
    p.leafClump = static_cast<float>(optField(L, idx, "leaf_clump", p.leafClump));
    p.maxLeafCards = static_cast<int>(optField(L, idx, "max_leaf_cards", p.maxLeafCards));
    lua_getfield(L, lua_absindex(L, idx), "leaves");
    if (!lua_isnil(L, -1)) p.leaves = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    p.barkColor = optVec3Field(L, idx, "bark_color", p.barkColor);
    p.leafColor = optVec3Field(L, idx, "leaf_color", p.leafColor);
    return p;
}

// tree.skin(modules, params?, seed?) -> bark Mesh, leaf Mesh (leaf may be nil).
// Two meshes because bark is opaque and leaves are alpha-cut (different
// materials); the caller places/instances them separately.
int l_tree_skin(lua_State* L) {
    ModuleString& modules = checkModules(L, 1);
    TreeParams params = readTreeParams(L, 2);
    auto seed = static_cast<uint32_t>(luaL_optinteger(L, 3, 0));
    TreeMesh tm = skinTree(modules, params, seed);
    pushMesh(L, std::make_shared<RenderMesh>(std::move(tm.branches)));
    if (tm.leaves.vertices.empty()) {
        lua_pushnil(L);
    } else {
        pushMesh(L, std::make_shared<RenderMesh>(std::move(tm.leaves)));
    }
    return 2;
}

TurtleParams readTurtleParams(lua_State* L, int idx) {
    TurtleParams p;
    if (lua_isnoneornil(L, idx)) return p;
    luaL_checktype(L, idx, LUA_TTABLE);
    p.length = static_cast<float>(optField(L, idx, "length", p.length));
    p.radius = static_cast<float>(optField(L, idx, "radius", p.radius));
    p.radiusTaper = static_cast<float>(optField(L, idx, "radius_taper", p.radiusTaper));
    p.taper = static_cast<float>(optField(L, idx, "taper", p.taper));
    p.angleDeg = static_cast<float>(optField(L, idx, "angle_deg", p.angleDeg));
    p.segmentSlices = static_cast<int>(optField(L, idx, "segment_slices", p.segmentSlices));
    p.leafRadius = static_cast<float>(optField(L, idx, "leaf_radius", p.leafRadius));
    return p;
}
int l_turtle_mesh(lua_State* L) {               // kit-bashed cylinders
    const char* symbols = luaL_checkstring(L, 1);
    pushMesh(L, std::make_shared<RenderMesh>(
                    buildTurtleMesh(symbols, readTurtleParams(L, 2))));
    return 1;
}
int l_turtle_mesh_sdf(lua_State* L) {           // one welded surface (SDF skin)
    const char* symbols = luaL_checkstring(L, 1);
    TurtleParams p = readTurtleParams(L, 2);
    double smoothness = luaL_checknumber(L, 3);
    int res = static_cast<int>(luaL_checkinteger(L, 4));
    pushMesh(L, std::make_shared<RenderMesh>(
                    buildTurtleMeshSdf(symbols, p, smoothness, res)));
    return 1;
}
// segments(symbols, params) -> array of {a={x,y,z}, b={x,y,z}, radius} (branches
// only; tapered radius reflects the `taper` param). For building/inspecting.
int l_lsystem_segments(lua_State* L) {
    const char* symbols = luaL_checkstring(L, 1);
    std::vector<BranchSegment> segs = turtleSegments(symbols, readTurtleParams(L, 2));
    lua_newtable(L);
    lua_Integer out = 0;
    for (const BranchSegment& s : segs) {
        if (s.a.x == s.b.x && s.a.y == s.b.y && s.a.z == s.b.z) continue;  // leaf
        lua_createtable(L, 0, 3);
        pushVec3(L, s.a); lua_setfield(L, -2, "a");
        pushVec3(L, s.b); lua_setfield(L, -2, "b");
        lua_pushnumber(L, s.radius); lua_setfield(L, -2, "radius");
        lua_seti(L, -2, ++out);
    }
    return 1;
}
// leaves(symbols, params) -> array of {position={x,y,z}, direction={x,y,z}} —
// where to place real leaf cards (and which way they point).
int l_lsystem_leaves(lua_State* L) {
    const char* symbols = luaL_checkstring(L, 1);
    std::vector<LeafPlacement> leaves = turtleLeaves(symbols, readTurtleParams(L, 2));
    lua_createtable(L, static_cast<int>(leaves.size()), 0);
    for (std::size_t i = 0; i < leaves.size(); ++i) {
        lua_createtable(L, 0, 2);
        pushVec3(L, leaves[i].position); lua_setfield(L, -2, "position");
        pushVec3(L, leaves[i].direction); lua_setfield(L, -2, "direction");
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    return 1;
}

// --- terrain / scatter (the Field->Mesh and Frame generators) ---

TerrainParams readTerrainParams(lua_State* L, int idx) {
    TerrainParams p;
    if (lua_isnoneornil(L, idx)) return p;
    luaL_checktype(L, idx, LUA_TTABLE);
    p.size = static_cast<float>(optField(L, idx, "size", p.size));
    p.resolution = static_cast<int>(optField(L, idx, "resolution", p.resolution));
    p.heightScale = static_cast<float>(optField(L, idx, "height_scale", p.heightScale));
    p.noiseScale = optField(L, idx, "noise_scale", p.noiseScale);
    p.octaves = static_cast<int>(optField(L, idx, "octaves", p.octaves));
    p.warp = optField(L, idx, "warp", p.warp);
    return p;
}
ScatterParams readScatterParams(lua_State* L, int idx) {
    ScatterParams p;
    if (lua_isnoneornil(L, idx)) return p;
    luaL_checktype(L, idx, LUA_TTABLE);
    p.regionSize = static_cast<float>(optField(L, idx, "region_size", p.regionSize));
    p.count = static_cast<int>(optField(L, idx, "count", p.count));
    p.minScale = static_cast<float>(optField(L, idx, "min_scale", p.minScale));
    p.maxScale = static_cast<float>(optField(L, idx, "max_scale", p.maxScale));
    p.maxSlopeDeg = static_cast<float>(optField(L, idx, "max_slope_deg", p.maxSlopeDeg));
    p.minHeight = static_cast<float>(optField(L, idx, "min_height", p.minHeight));
    p.maxHeight = static_cast<float>(optField(L, idx, "max_height", p.maxHeight));
    p.densityScale = optField(L, idx, "density_scale", p.densityScale);
    p.densityThreshold =
        static_cast<float>(optField(L, idx, "density_threshold", p.densityThreshold));
    p.seed = static_cast<uint32_t>(optField(L, idx, "seed", p.seed));
    return p;
}
// scatter(scatterParams, terrainParams, terrainSeed) -> array of Frames, each
// {position = {x,y,z}, yaw = , scale = } (the Frame value type; ADR-0021).
int l_scatter(lua_State* L) {
    ScatterParams sp = readScatterParams(L, 1);
    TerrainParams tp = readTerrainParams(L, 2);
    auto terrainSeed = static_cast<uint32_t>(luaL_optinteger(L, 3, 0));
    std::vector<Placement> places = scatterOnTerrain(sp, tp, Noise(terrainSeed));

    lua_createtable(L, static_cast<int>(places.size()), 0);
    for (std::size_t i = 0; i < places.size(); ++i) {
        const Placement& pl = places[i];
        lua_createtable(L, 0, 3);
        lua_createtable(L, 3, 0);
        lua_pushnumber(L, pl.position.x); lua_seti(L, -2, 1);
        lua_pushnumber(L, pl.position.y); lua_seti(L, -2, 2);
        lua_pushnumber(L, pl.position.z); lua_seti(L, -2, 3);
        lua_setfield(L, -2, "position");
        lua_pushnumber(L, pl.yaw); lua_setfield(L, -2, "yaw");
        lua_pushnumber(L, pl.scale); lua_setfield(L, -2, "scale");
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
    return 1;
}

void registerMetatable(lua_State* L, const char* name, lua_CFunction gc) {
    if (luaL_newmetatable(L, name)) {
        lua_pushcfunction(L, gc);
        lua_setfield(L, -2, "__gc");
    }
    lua_pop(L, 1);
}

// --- planet.* : procedural planets seen from space (procedural-planet-plan) ---

// Preset name (field "preset" of the table at `idx`, default `fallback`).
std::string presetName(lua_State* L, int idx, const char* fallback) {
    std::string name = fallback;
    if (lua_istable(L, idx)) {
        lua_getfield(L, idx, "preset");
        if (lua_isstring(L, -1)) name = lua_tostring(L, -1);
        lua_pop(L, 1);
    }
    return name;
}

uint32_t seedField(lua_State* L, int idx) {
    return lua_istable(L, idx) ? static_cast<uint32_t>(optField(L, idx, "seed", 0.0)) : 0u;
}

PlanetParams planetParamsFromLua(lua_State* L, int idx) {
    std::string preset = presetName(L, idx, "mars");
    PlanetParams p = preset == "moon" ? planetMoon()
                   : (preset == "earth" || preset == "earthlike") ? planetEarthlike()
                                                                   : planetMars();
    if (lua_istable(L, idx)) {
        p.radius = static_cast<float>(optField(L, idx, "radius", p.radius));
        p.faceRes = static_cast<int>(optField(L, idx, "face_res", p.faceRes));
        p.reliefFraction = optField(L, idx, "relief", p.reliefFraction);
        p.seaLevel = optField(L, idx, "sea_level", p.seaLevel);
    }
    return p;
}

GasGiantParams gasParamsFromLua(lua_State* L, int idx) {
    std::string preset = presetName(L, idx, "jupiter");
    GasGiantParams p = preset == "neptune" ? gasGiantNeptune() : gasGiantJupiter();
    if (lua_istable(L, idx)) {
        p.radius = static_cast<float>(optField(L, idx, "radius", p.radius));
        p.faceRes = static_cast<int>(optField(L, idx, "face_res", p.faceRes));
        p.texWidth = static_cast<int>(optField(L, idx, "tex_width", p.texWidth));
        p.texHeight = static_cast<int>(optField(L, idx, "tex_height", p.texHeight));
    }
    return p;
}

// planet.rocky{ preset='mars'|'moon'|'earth', seed=, radius=, face_res=, relief=,
// sea_level= } -> a displaced, biome-coloured cube-sphere Mesh.
int l_planet_rocky(lua_State* L) {
    PlanetParams p = planetParamsFromLua(L, 1);
    pushMesh(L, std::make_shared<RenderMesh>(generatePlanet(p, seedField(L, 1))));
    return 1;
}

// planet.gas{ preset='jupiter'|'neptune', radius=, face_res= } -> the smooth
// cube-sphere Mesh (pair with planet.gas_texture for the banded albedo).
int l_planet_gas(lua_State* L) {
    GasGiantParams p = gasParamsFromLua(L, 1);
    pushMesh(L, std::make_shared<RenderMesh>(generateGasGiantMesh(p)));
    return 1;
}

// planet.gas_texture{ preset=, seed=, tex_width=, tex_height= } -> the seamless
// equirectangular albedo Image (bind to the gas-giant mesh's albedoMap).
int l_planet_gas_texture(lua_State* L) {
    GasGiantParams p = gasParamsFromLua(L, 1);
    pushImage(L, std::make_shared<TextureData>(generateGasGiantTexture(p, seedField(L, 1))));
    return 1;
}

// planet.gas_ball{ preset='jupiter'|'neptune', seed=, radius=, face_res= } -> a gas
// giant as one VERTEX-COLOURED Mesh (bands baked per vertex, no texture) so a scene
// can drop it in exactly like planet.rocky, no albedo map or UVs to wire.
int l_planet_gas_ball(lua_State* L) {
    GasGiantParams p = gasParamsFromLua(L, 1);
    pushMesh(L, std::make_shared<RenderMesh>(generateGasGiantColoredMesh(p, seedField(L, 1))));
    return 1;
}


// --- poly.* : the hard-surface modelling kit (PolyMesh, ADR-0139) ---------------------------------------
//
//   local P = poly.loft{ sections = { sec1, sec2, ... }, stations = { z1, z2, ... }, cap_start = true, cap_end = true }
//   local hood = P:select{ box = { {-1, 0.6, 1.2}, {1, 2, 3} }, normal = {0, 1, 0}, min_dot = 0.5 }
//   P:assign(hood, { group = "hood" }); P:extrude(sel, 0.05); P:inset(sel, 0.04); P:crease_border(sel, 2)
//   P:mirror_x(); local smooth = P:subdivide(2); local parts = smooth:to_parts{ autosmooth = 35 }
//
// Face indices in a selection are 0-based and only meaningful for the poly they came from (and stay valid
// across extrude / inset / assign / crease, which never renumber faces; subdivide makes a new poly).

constexpr const char* kPolyMt = "engine.procgen.Poly";
using PolyPtr = std::shared_ptr<PolyMesh>;

void pushPoly(lua_State* L, PolyPtr p) {
    void* mem = lua_newuserdatauv(L, sizeof(PolyPtr), 0);
    new (mem) PolyPtr(std::move(p));
    luaL_setmetatable(L, kPolyMt);
}
PolyMesh& checkPoly(lua_State* L, int idx) { return **static_cast<PolyPtr*>(luaL_checkudata(L, idx, kPolyMt)); }
int polyGc(lua_State* L) {
    static_cast<PolyPtr*>(lua_touserdata(L, 1))->~PolyPtr();
    return 0;
}

std::vector<Vec2> checkPts2(lua_State* L, int idx) {
    idx = lua_absindex(L, idx);
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<Vec2> out;
    const int n = static_cast<int>(luaL_len(L, idx));
    for (int i = 1; i <= n; ++i) {
        lua_geti(L, idx, i);
        const int t = lua_gettop(L);
        luaL_checktype(L, t, LUA_TTABLE);
        lua_geti(L, t, 1); const double x = luaL_checknumber(L, -1); lua_pop(L, 1);
        lua_geti(L, t, 2); const double y = luaL_checknumber(L, -1); lua_pop(L, 1);
        lua_pop(L, 1);
        out.push_back(Vec2(x, y));
    }
    return out;
}
void pushPts2(lua_State* L, const std::vector<Vec2>& pts) {
    lua_createtable(L, static_cast<int>(pts.size()), 0);
    for (std::size_t i = 0; i < pts.size(); ++i) {
        lua_createtable(L, 2, 0);
        lua_pushnumber(L, pts[i].x); lua_seti(L, -2, 1);
        lua_pushnumber(L, pts[i].y); lua_seti(L, -2, 2);
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
}
std::vector<int> checkSel(lua_State* L, int idx) {
    idx = lua_absindex(L, idx);
    luaL_checktype(L, idx, LUA_TTABLE);
    std::vector<int> out;
    const int n = static_cast<int>(luaL_len(L, idx));
    for (int i = 1; i <= n; ++i) {
        lua_geti(L, idx, i);
        out.push_back(static_cast<int>(luaL_checkinteger(L, -1)));
        lua_pop(L, 1);
    }
    return out;
}
void pushSel(lua_State* L, const std::vector<int>& sel) {
    lua_createtable(L, static_cast<int>(sel.size()), 0);
    for (std::size_t i = 0; i < sel.size(); ++i) {
        lua_pushinteger(L, sel[i]);
        lua_seti(L, -2, static_cast<lua_Integer>(i + 1));
    }
}
void checkSelRange(lua_State* L, const PolyMesh& m, const std::vector<int>& sel) {
    for (int f : sel)
        if (f < 0 || f >= static_cast<int>(m.faces.size())) luaL_error(L, "poly: face %d out of range (%d faces)", f, static_cast<int>(m.faces.size()));
}

// poly.section(corners, radius | {radii}, segs) -> {{x,y},...}: a rounded 2-D polygon (CCW seen from +z)
// poly.section(corners, radius | {radii}, segs | {segs per corner; 0 = one sharp point})
int l_poly_section(lua_State* L) {
    const auto corners = checkPts2(L, 1);
    std::vector<double> radii;
    if (lua_istable(L, 2)) {
        const int n = static_cast<int>(luaL_len(L, 2));
        for (int i = 1; i <= n; ++i) { lua_geti(L, 2, i); radii.push_back(luaL_checknumber(L, -1)); lua_pop(L, 1); }
    } else {
        radii.push_back(luaL_optnumber(L, 2, 0.0));
    }
    std::vector<int> segsPer;
    int segs = 3;
    if (lua_istable(L, 3)) {
        const int n = static_cast<int>(luaL_len(L, 3));
        for (int i = 1; i <= n; ++i) { lua_geti(L, 3, i); segsPer.push_back(static_cast<int>(luaL_checkinteger(L, -1))); lua_pop(L, 1); }
    } else {
        segs = static_cast<int>(luaL_optinteger(L, 3, 3));
    }
    pushPts2(L, roundedPolygon(corners, radii, segs, segsPer));
    return 1;
}
// poly.resample(pts, n) -> n points evenly by arc length from the bottom centre
int l_poly_resample(lua_State* L) {
    pushPts2(L, resampleClosed(checkPts2(L, 1), static_cast<int>(luaL_checkinteger(L, 2))));
    return 1;
}
// poly.loft{ sections=, stations=, cap_start=true, cap_end=true, cap_crease=1 } -> Poly
int l_poly_loft(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    std::vector<std::vector<Vec2>> secs;
    std::vector<double> st;
    lua_getfield(L, 1, "sections");
    luaL_checktype(L, -1, LUA_TTABLE);
    const int ns = static_cast<int>(luaL_len(L, -1));
    for (int i = 1; i <= ns; ++i) { lua_geti(L, -1, i); secs.push_back(checkPts2(L, -1)); lua_pop(L, 1); }
    lua_pop(L, 1);
    lua_getfield(L, 1, "stations");
    luaL_checktype(L, -1, LUA_TTABLE);
    const int nt = static_cast<int>(luaL_len(L, -1));
    for (int i = 1; i <= nt; ++i) { lua_geti(L, -1, i); st.push_back(luaL_checknumber(L, -1)); lua_pop(L, 1); }
    lua_pop(L, 1);
    if (secs.size() != st.size() || secs.size() < 2) return luaL_error(L, "poly.loft: need >= 2 sections and one station each");
    for (const auto& sct : secs)
        if (sct.size() != secs[0].size()) return luaL_error(L, "poly.loft: every section needs the same point count (poly.resample)");
    lua_getfield(L, 1, "cap_start"); const bool c0 = lua_isnil(L, -1) || lua_toboolean(L, -1); lua_pop(L, 1);
    lua_getfield(L, 1, "cap_end"); const bool c1 = lua_isnil(L, -1) || lua_toboolean(L, -1); lua_pop(L, 1);
    const float cc = static_cast<float>(optField(L, 1, "cap_crease", 1.0));
    pushPoly(L, std::make_shared<PolyMesh>(loft(secs, st, c0, c1, cc)));
    return 1;
}
// poly.box{sx, sy, sz} -> Poly centred on the origin
int l_poly_box(lua_State* L) {
    const Vec3 s = checkVec3(L, 1) * 0.5;
    const std::vector<Vec2> r = {Vec2(-s.x, -s.y), Vec2(s.x, -s.y), Vec2(s.x, s.y), Vec2(-s.x, s.y)};
    PolyMesh m = loft({r, r}, {-s.z, s.z}, true, true);
    m.creases.clear();
    pushPoly(L, std::make_shared<PolyMesh>(std::move(m)));
    return 1;
}

// P:select{ all=, group=, mat=, box={{lo},{hi}}, normal={x,y,z}, min_dot=0.5, where=function(c, n) } -> sel
// Every given criterion must hold (AND); `where` gets centroid and normal as {x,y,z}.
int l_poly_select(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    luaL_checktype(L, 2, LUA_TTABLE);
    int group = -2, mat = -2, panel = -2;
    lua_getfield(L, 2, "group");
    if (lua_isstring(L, -1)) group = m.findGroup(lua_tostring(L, -1));
    lua_pop(L, 1);
    lua_getfield(L, 2, "panel");
    if (lua_isstring(L, -1)) panel = m.findPanel(lua_tostring(L, -1));
    lua_pop(L, 1);
    lua_getfield(L, 2, "mat");
    if (lua_isstring(L, -1)) mat = m.findMat(lua_tostring(L, -1));
    lua_pop(L, 1);
    bool haveBox = false;
    Vec3 lo, hi;
    lua_getfield(L, 2, "box");
    if (lua_istable(L, -1)) {
        lua_geti(L, -1, 1); lo = checkVec3(L, -1); lua_pop(L, 1);
        lua_geti(L, -1, 2); hi = checkVec3(L, -1); lua_pop(L, 1);
        haveBox = true;
    }
    lua_pop(L, 1);
    bool haveN = false;
    Vec3 dir;
    lua_getfield(L, 2, "normal");
    if (lua_istable(L, -1)) { dir = normalize(checkVec3(L, -1)); haveN = true; }
    lua_pop(L, 1);
    const double minDot = optField(L, 2, "min_dot", 0.5);
    lua_getfield(L, 2, "where");
    const bool haveWhere = lua_isfunction(L, -1);
    const int whereIdx = lua_gettop(L);
    std::vector<int> sel;
    for (std::size_t f = 0; f < m.faces.size(); ++f) {
        const auto& face = m.faces[f];
        if (group == -1 || (group >= 0 && face.group != group)) continue;
        if (mat == -1 || (mat >= 0 && face.mat != mat)) continue;
        if (panel == -1 || (panel >= 0 && face.panel != panel)) continue;
        const Vec3 c = m.faceCentroid(static_cast<int>(f));
        if (haveBox && (c.x < lo.x || c.y < lo.y || c.z < lo.z || c.x > hi.x || c.y > hi.y || c.z > hi.z)) continue;
        const Vec3 n = m.faceNormal(static_cast<int>(f));
        if (haveN && dot(n, dir) < minDot) continue;
        if (haveWhere) {
            lua_pushvalue(L, whereIdx);
            pushVec3(L, c);
            pushVec3(L, n);
            lua_call(L, 2, 1);
            const bool ok = lua_toboolean(L, -1);
            lua_pop(L, 1);
            if (!ok) continue;
        }
        sel.push_back(static_cast<int>(f));
    }
    lua_pop(L, 1);   // `where`
    pushSel(L, sel);
    return 1;
}
// P:extrude(sel, dist [, {dir}]) -> sel
int l_poly_extrude(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    const Vec3 dir = lua_istable(L, 4) ? checkVec3(L, 4) : Vec3(0, 0, 0);
    pushSel(L, extrude(m, sel, luaL_checknumber(L, 3), dir));
    return 1;
}
// P:inset(sel, amount) -> sel (the inner faces)
int l_poly_inset(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    pushSel(L, inset(m, sel, luaL_checknumber(L, 3)));
    return 1;
}
// P:inset_region(sel, amount) -> sel: the region as one panel, shrunk inside its outline
int l_poly_inset_region(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    pushSel(L, insetRegion(m, sel, luaL_checknumber(L, 3)));
    return 1;
}
// P:assign(sel, { group=, mat=, panel=, color={r,g,b} })
int l_poly_assign(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    luaL_checktype(L, 3, LUA_TTABLE);
    int g = -1, k = -1, pn = -1;
    lua_getfield(L, 3, "group"); if (lua_isstring(L, -1)) g = m.groupId(lua_tostring(L, -1)); lua_pop(L, 1);
    lua_getfield(L, 3, "panel"); if (lua_isstring(L, -1)) pn = m.panelId(lua_tostring(L, -1)); lua_pop(L, 1);
    lua_getfield(L, 3, "mat"); if (lua_isstring(L, -1)) k = m.matId(lua_tostring(L, -1)); lua_pop(L, 1);
    bool haveC = false;
    Vec3 col;
    lua_getfield(L, 3, "color"); if (lua_istable(L, -1)) { col = checkVec3(L, -1); haveC = true; } lua_pop(L, 1);
    for (int f : sel) {
        auto& face = m.faces[static_cast<std::size_t>(f)];
        if (g >= 0) face.group = g;
        if (k >= 0) face.mat = k;
        if (pn >= 0) face.panel = pn;
        if (haveC) face.color = col;
    }
    return 0;
}
int l_poly_crease_border(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    creaseBorder(m, sel, static_cast<float>(luaL_optnumber(L, 3, PolyMesh::kInfCrease)));
    return 0;
}
// P:crease_corners(sel, angle_deg, sharpness): corners where the region's outline turns by > angle
int l_poly_crease_corners(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    creaseCorners(m, sel, luaL_optnumber(L, 3, 40.0), static_cast<float>(luaL_optnumber(L, 4, PolyMesh::kInfCrease)));
    return 0;
}
// P:bevel(width [, angle = 30 [, sel [, rounds = 1]]]) -> sel (rounds 2 or more: a rounded edge, 3 or 7 facets ...): cut every edge whose faces turn more than `angle` degrees back to a
// flat strip `width` metres from the edge on each face (procgen/polymesh.h bevel). `sel` limits it to the edges of
// those faces. Returns the strips and corner faces, which are also the group "bevel".
int l_poly_bevel(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const double width = luaL_checknumber(L, 2);
    if (!(width > 0)) return luaL_error(L, "bevel: width is more than 0");
    std::vector<int> sel;
    if (!lua_isnoneornil(L, 4)) {
        sel = checkSel(L, 4);
        checkSelRange(L, m, sel);
    }
    const int rounds = static_cast<int>(luaL_optinteger(L, 5, 1));
    if (rounds < 1 || rounds > 5) return luaL_error(L, "bevel: rounds is 1 to 5");
    pushSel(L, bevel(m, width, luaL_optnumber(L, 3, 30.0), sel, rounds));
    return 1;
}
// P:loop_cut(at_a, at_b [, t = 0.5]) -> count: a new ring of edges through the quads, starting across the edge whose
// ends are the points nearest the positions at_a and at_b, `t` of the way from a's side (procgen/polymesh.h loopCut).
// Returns how many points the ring has; errors when those two points are not the ends of one edge.
int l_poly_loop_cut(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const int a = nearestPoint(m, checkVec3(L, 2)), b = nearestPoint(m, checkVec3(L, 3));
    const std::vector<int> ring = loopCut(m, a, b, luaL_optnumber(L, 4, 0.5));
    if (ring.empty()) return luaL_error(L, "loop_cut: the points nearest those two places are not the two ends of an edge");
    lua_pushinteger(L, static_cast<lua_Integer>(ring.size()));
    return 1;
}
// P:slice(point, normal) -> count: cut every face the plane passes through, along the plane; nothing moves
// (procgen/polymesh.h slice). Returns how many points lie on the cut.
int l_poly_slice(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const Vec3 normal = checkVec3(L, 3);
    if (normal.lengthSquared() < 1e-20) return luaL_error(L, "slice: the plane's normal has no length");
    lua_pushinteger(L, static_cast<lua_Integer>(slice(m, checkVec3(L, 2), normal).size()));
    return 1;
}
// P:bridge(sel_a, sel_b) -> sel: take the two regions' faces away and join their rims with quads: two solids
// become one, or a block gets a hole through it (procgen/polymesh.h bridge). Faces are renumbered: select again
// afterwards. Errors when the regions do not each have one rim, or the rims differ in their number of points.
int l_poly_bridge(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const std::vector<int> a = checkSel(L, 2), b = checkSel(L, 3);
    checkSelRange(L, m, a);
    checkSelRange(L, m, b);
    if (a.empty() || b.empty()) return luaL_error(L, "bridge: both selections need faces");
    const std::vector<int> made = bridge(m, a, b);
    if (made.empty()) return luaL_error(L, "bridge: each region needs one rim, and the two rims the same number of points");
    pushSel(L, made);
    return 1;
}
// P:unsubdivide([near]) -> true | false: take one level of subdivision back out, in place: every second loop stays,
// a quarter of the faces (procgen/polymesh.h unsubdivide). `near` is a place whose nearest point must stay. False,
// and nothing changed, when the mesh does not have a subdivided mesh's pattern.
int l_poly_unsubdivide(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const int keep = lua_isnoneornil(L, 2) ? 0 : nearestPoint(m, checkVec3(L, 2));
    lua_pushboolean(L, unsubdivide(m, keep));
    return 1;
}
int l_poly_crease_faces(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    creaseFaces(m, sel, static_cast<float>(luaL_optnumber(L, 3, PolyMesh::kInfCrease)));
    return 0;
}
// P:crease_ring(z, sharpness [, tol]): crease every edge whose two ends both lie at z (a loft station)
int l_poly_crease_ring(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const double z = luaL_checknumber(L, 2), tol = luaL_optnumber(L, 4, 1e-6);
    const float s = static_cast<float>(luaL_optnumber(L, 3, PolyMesh::kInfCrease));
    for (const auto& f : m.faces)
        for (std::size_t i = 0; i < f.v.size(); ++i) {
            const int a = f.v[i], b = f.v[(i + 1) % f.v.size()];
            if (std::fabs(m.pts[static_cast<std::size_t>(a)].z - z) <= tol && std::fabs(m.pts[static_cast<std::size_t>(b)].z - z) <= tol)
                m.setCrease(a, b, s);
        }
    return 0;
}
int l_poly_mirror_x(lua_State* L) { mirrorX(checkPoly(L, 1), luaL_optnumber(L, 2, 1e-4)); return 0; }
int l_poly_subdivide(lua_State* L) {
    pushPoly(L, std::make_shared<PolyMesh>(subdivide(checkPoly(L, 1), static_cast<int>(luaL_optinteger(L, 2, 1)))));
    return 1;
}
int l_poly_copy(lua_State* L) { pushPoly(L, std::make_shared<PolyMesh>(checkPoly(L, 1))); return 1; }
int l_poly_append(lua_State* L) { checkPoly(L, 1).append(checkPoly(L, 2)); return 0; }
int l_poly_translate(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const Vec3 d = checkVec3(L, 2);
    for (Vec3& p : m.pts) p = p + d;
    return 0;
}
int l_poly_scale(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    const Vec3 k = checkVec3(L, 2);
    for (Vec3& p : m.pts) p = Vec3(p.x * k.x, p.y * k.y, p.z * k.z);
    return 0;
}
// P:map(function(x, y, z) return x, y, z end): reshape every point (taper, bend, bulge)
int l_poly_map(lua_State* L) {
    PolyMesh& m = checkPoly(L, 1);
    luaL_checktype(L, 2, LUA_TFUNCTION);
    for (Vec3& p : m.pts) {
        lua_pushvalue(L, 2);
        lua_pushnumber(L, p.x); lua_pushnumber(L, p.y); lua_pushnumber(L, p.z);
        lua_call(L, 3, 3);
        p = Vec3(luaL_checknumber(L, -3), luaL_checknumber(L, -2), luaL_checknumber(L, -1));
        lua_pop(L, 3);
    }
    return 0;
}
// P:stats([sliver]) -> { faces, points, triangles, corners, creases, slivers, worst }
int l_poly_stats(lua_State* L) {
    const PolyStats st = polyStats(checkPoly(L, 1), luaL_optnumber(L, 2, 0.02));
    lua_createtable(L, 0, 7);
    lua_pushinteger(L, st.faces); lua_setfield(L, -2, "faces");
    lua_pushinteger(L, st.points); lua_setfield(L, -2, "points");
    lua_pushinteger(L, st.triangles); lua_setfield(L, -2, "triangles");
    lua_pushinteger(L, st.corners); lua_setfield(L, -2, "corners");
    lua_pushinteger(L, st.creases); lua_setfield(L, -2, "creases");
    lua_pushinteger(L, st.slivers); lua_setfield(L, -2, "slivers");
    lua_pushnumber(L, st.worst); lua_setfield(L, -2, "worst");
    if (st.worstFace >= 0) {
        const PolyMesh& m = checkPoly(L, 1);
        pushVec3(L, m.faceCentroid(st.worstFace)); lua_setfield(L, -2, "worst_at");
        lua_pushinteger(L, st.worstFace); lua_setfield(L, -2, "worst_face");
        lua_pushstring(L, m.groups[static_cast<std::size_t>(m.faces[static_cast<std::size_t>(st.worstFace)].group)].c_str());
        lua_setfield(L, -2, "worst_group");
        const auto& wv = m.faces[static_cast<std::size_t>(st.worstFace)].v;
        lua_createtable(L, static_cast<int>(wv.size()), 0);
        for (std::size_t i = 0; i < wv.size(); ++i) { pushVec3(L, m.pts[static_cast<std::size_t>(wv[i])]); lua_seti(L, -2, static_cast<lua_Integer>(i + 1)); }
        lua_setfield(L, -2, "worst_pts");
    }
    return 1;
}
// P:raycast({o}, {d}) -> hit {x,y,z}, normal {x,y,z}, face | nil
int l_poly_raycast(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const Vec3 o = checkVec3(L, 2), d = checkVec3(L, 3);
    double t = 0;
    Vec3 n;
    int f = -1;
    if (!raycast(m, o, d, t, n, f)) { lua_pushnil(L); return 1; }
    pushVec3(L, o + d * t);
    pushVec3(L, n);
    lua_pushinteger(L, f);
    return 3;
}
// P:extract(sel, offset, flip) -> a new Poly: the region copied, offset along its normals, optionally flipped
int l_poly_extract(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    pushPoly(L, std::make_shared<PolyMesh>(extractOffset(m, sel, luaL_checknumber(L, 3), lua_toboolean(L, 4) != 0)));
    return 1;
}
// P:panel_of(face) -> its panel's name (the face index raycast returns)
int l_poly_panel_of(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const lua_Integer f = luaL_checkinteger(L, 2);
    if (f < 0 || f >= static_cast<lua_Integer>(m.faces.size())) return luaL_error(L, "panel_of: no face %d", static_cast<int>(f));
    lua_pushstring(L, m.panels[static_cast<std::size_t>(m.faces[static_cast<std::size_t>(f)].panel)].c_str());
    return 1;
}
// P:panels() -> { "body", "door_fl", ... }: the panels some face is on, body first
int l_poly_panels(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    std::vector<char> used(m.panels.size(), 0);
    for (const auto& f : m.faces) used[static_cast<std::size_t>(f.panel)] = 1;
    lua_newtable(L);
    int k = 0;
    for (std::size_t i = 0; i < m.panels.size(); ++i)
        if (used[i]) { lua_pushstring(L, m.panels[i].c_str()); lua_rawseti(L, -2, ++k); }
    return 1;
}
// P:solidify(sel, thickness, mat [, against]) -> Poly: the region's back and its edge walls (append it to give the
// skin depth). `against` (a selection): walls only where the region's outline runs along one of those faces.
int l_poly_solidify(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    const double thickness = luaL_checknumber(L, 3);
    const char* mat = luaL_optstring(L, 4, "trim");
    if (lua_isnoneornil(L, 5)) {
        pushPoly(L, std::make_shared<PolyMesh>(solidify(m, sel, thickness, mat)));
    } else {
        const auto against = checkSel(L, 5);
        checkSelRange(L, m, against);
        pushPoly(L, std::make_shared<PolyMesh>(solidify(m, sel, thickness, mat, &against)));
    }
    return 1;
}
// P:ring(sel) -> sel: the faces round the region (sharing a corner with it)
int l_poly_ring(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const auto sel = checkSel(L, 2);
    checkSelRange(L, m, sel);
    pushSel(L, ringAround(m, sel));
    return 1;
}
int l_poly_closed(lua_State* L) { lua_pushboolean(L, isClosed(checkPoly(L, 1))); return 1; }
int l_poly_volume(lua_State* L) { lua_pushnumber(L, signedVolume(checkPoly(L, 1))); return 1; }
int l_poly_face_count(lua_State* L) { lua_pushinteger(L, static_cast<lua_Integer>(checkPoly(L, 1).faces.size())); return 1; }
// P:bounds([sel]) -> lo, hi: every point's, or only the selected faces' corners
int l_poly_bounds(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    Vec3 lo(1e30, 1e30, 1e30), hi(-1e30, -1e30, -1e30);
    auto take = [&](const Vec3& p) {
        lo = Vec3(std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z));
        hi = Vec3(std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z));
    };
    if (lua_istable(L, 2)) {
        const auto sel = checkSel(L, 2);
        checkSelRange(L, m, sel);
        for (int f : sel)
            for (int v : m.faces[static_cast<std::size_t>(f)].v) take(m.pts[static_cast<std::size_t>(v)]);
    } else {
        for (const Vec3& p : m.pts) take(p);
    }
    pushVec3(L, lo);
    pushVec3(L, hi);
    return 2;
}
// P:to_parts{ autosmooth = 35, uv_scale = 1, panel = "door_fl" } -> { [mat] = Mesh, ... } (panel: only its faces;
// a panel the mesh lacks gives an empty table)
int l_poly_to_parts(lua_State* L) {
    const PolyMesh& m = checkPoly(L, 1);
    const double sm = lua_istable(L, 2) ? optField(L, 2, "autosmooth", 35.0) : 35.0;
    const double uv = lua_istable(L, 2) ? optField(L, 2, "uv_scale", 1.0) : 1.0;
    int panel = -1;
    if (lua_istable(L, 2)) {
        lua_getfield(L, 2, "panel");
        if (lua_isstring(L, -1)) panel = m.findPanel(lua_tostring(L, -1));
        if (lua_isstring(L, -1) && panel < 0) { lua_pop(L, 1); lua_newtable(L); return 1; }
        lua_pop(L, 1);
    }
    const auto parts = toParts(m, sm, uv, panel);
    lua_createtable(L, 0, static_cast<int>(parts.size()));
    for (const auto& [name, rm] : parts) {
        pushMesh(L, std::make_shared<RenderMesh>(rm));
        lua_setfield(L, -2, name.c_str());
    }
    return 1;
}

void registerPolyMetatable(lua_State* L) {
    if (luaL_newmetatable(L, kPolyMt)) {
        lua_pushcfunction(L, polyGc);
        lua_setfield(L, -2, "__gc");
        static const luaL_Reg kMethods[] = {
            {"select", l_poly_select}, {"extrude", l_poly_extrude}, {"inset", l_poly_inset},
            {"inset_region", l_poly_inset_region}, {"stats", l_poly_stats}, {"raycast", l_poly_raycast},
            {"extract", l_poly_extract},
            {"assign", l_poly_assign}, {"crease_border", l_poly_crease_border},
            {"crease_faces", l_poly_crease_faces}, {"crease_ring", l_poly_crease_ring},
            {"crease_corners", l_poly_crease_corners}, {"bevel", l_poly_bevel}, {"unsubdivide", l_poly_unsubdivide}, {"loop_cut", l_poly_loop_cut}, {"slice", l_poly_slice}, {"bridge", l_poly_bridge},
            {"mirror_x", l_poly_mirror_x}, {"subdivide", l_poly_subdivide}, {"copy", l_poly_copy},
            {"append", l_poly_append}, {"translate", l_poly_translate}, {"scale", l_poly_scale},
            {"map", l_poly_map}, {"closed", l_poly_closed}, {"volume", l_poly_volume},
            {"face_count", l_poly_face_count}, {"bounds", l_poly_bounds}, {"to_parts", l_poly_to_parts},
            {"panels", l_poly_panels}, {"solidify", l_poly_solidify}, {"ring", l_poly_ring}, {"panel_of", l_poly_panel_of},
            {nullptr, nullptr},
        };
        luaL_newlib(L, kMethods);
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);
}

}  // namespace

std::shared_ptr<RenderMesh> luaToMesh(lua_State* L, int idx) {
    void* ud = luaL_testudata(L, idx, kMeshMt);
    if (ud == nullptr) return nullptr;
    return *static_cast<MeshPtr*>(ud);
}

// --- params: what a recipe takes (#191, the model studio) ---------------------------------------------------
// A recipe says what arguments it takes, each with its default, and gets back the values to use:
//
//     local a = params{
//       kind  = { "furniture", "lamp", "tree" },     -- a choice: one of these names; the first unless `default = "tree"`
//       seed  = 1,                                   -- a number (a whole one stays whole)
//       tall  = { 8, min = 2, max = 30 },            -- a number held between limits
//       name  = "office_chair",                      -- a text
//       solid = true,                                -- yes or no
//     }
//
// `a.kind`, `a.seed` ... are the recipe's `args` where given and the defaults where not. An argument the recipe
// does not take, a choice that is not on the list, a number where a text was wanted: each is an error that names
// what the recipe does take, so a mistyped argument is never quietly ignored. The declaration is also kept for the
// host (declaredParams below): the model studio turns it into a form.
constexpr const char* kParamsKey = "engine.procgen.params";

int l_params(lua_State* L) {
    luaL_checktype(L, 1, LUA_TTABLE);
    // the names, sorted, so the form and the error text come out the same every run
    std::vector<std::string> names;
    lua_pushnil(L);
    while (lua_next(L, 1) != 0) {
        if (lua_type(L, -2) != LUA_TSTRING) return luaL_error(L, "params: each argument has a name: { seed = 1, kind = { \"a\", \"b\" } }");
        names.push_back(lua_tostring(L, -2));
        lua_pop(L, 1);
    }
    std::sort(names.begin(), names.end());
    std::string takes;
    for (const std::string& n : names) takes += (takes.empty() ? "" : ", ") + n;

    // What is wrong with the arguments given, if anything: said only AFTER the whole declaration has been read and
    // kept, so a host can still show what the recipe takes (and so offer what would mend it).
    std::string wrong;
    lua_getglobal(L, "args");
    const int args = lua_gettop(L);
    const bool given = lua_istable(L, args);
    // an argument the recipe does not take
    if (given) {
        lua_pushnil(L);
        while (lua_next(L, args) != 0) {
            lua_pop(L, 1);
            if (lua_type(L, -1) != LUA_TSTRING) continue;
            const std::string name = lua_tostring(L, -1);
            if (std::find(names.begin(), names.end(), name) == names.end() && wrong.empty())
                wrong = "there is no argument '" + name + "' (this recipe takes: " + (takes.empty() ? "none" : takes) + ")";
        }
    }

    nlohmann::json declared = nlohmann::json::array();
    lua_newtable(L);
    const int out = lua_gettop(L);
    for (const std::string& name : names) {
        lua_getfield(L, 1, name.c_str());
        const int decl = lua_gettop(L);
        nlohmann::json d;
        d["name"] = name;
        // what kind of argument, and its default
        int kind = lua_type(L, decl);     // LUA_TNUMBER, LUA_TSTRING, LUA_TBOOLEAN, or (for a choice) LUA_TTABLE
        bool whole = false;
        std::vector<std::string> choices;
        double lo = 0, hi = 0;
        bool limited = false;
        if (kind == LUA_TTABLE) {
            lua_rawgeti(L, decl, 1);
            const int first = lua_type(L, -1);
            if (first == LUA_TSTRING) {
                lua_pop(L, 1);
                for (lua_Integer i = 1, n = static_cast<lua_Integer>(lua_rawlen(L, decl)); i <= n; ++i) {
                    lua_rawgeti(L, decl, i);
                    if (lua_type(L, -1) != LUA_TSTRING) return luaL_error(L, "params: '%s' is a choice: a list of names", name.c_str());
                    choices.push_back(lua_tostring(L, -1));
                    lua_pop(L, 1);
                }
                std::string def = choices.front();
                lua_getfield(L, decl, "default");
                if (lua_type(L, -1) == LUA_TSTRING) def = lua_tostring(L, -1);
                lua_pop(L, 1);
                if (std::find(choices.begin(), choices.end(), def) == choices.end()) return luaL_error(L, "params: '%s' has a default that is not one of its choices", name.c_str());
                d["type"] = "choice";
                d["choices"] = choices;
                d["default"] = def;
                lua_pushstring(L, def.c_str());
            } else if (first == LUA_TNUMBER) {
                whole = lua_isinteger(L, -1) != 0;
                const double def = lua_tonumber(L, -1);
                lua_pop(L, 1);
                lua_getfield(L, decl, "min");
                lua_getfield(L, decl, "max");
                if (lua_isnumber(L, -2) && lua_isnumber(L, -1)) { lo = lua_tonumber(L, -2); hi = lua_tonumber(L, -1); limited = hi > lo; }
                lua_pop(L, 2);
                d["type"] = "number";
                d["whole"] = whole;
                d["default"] = def;
                if (limited) { d["min"] = lo; d["max"] = hi; }
                kind = LUA_TNUMBER;
                if (whole) lua_pushinteger(L, static_cast<lua_Integer>(def)); else lua_pushnumber(L, def);
            } else {
                return luaL_error(L, "params: '%s' is a number, a text, true or false, a list of names (a choice), or { number, min =, max = }", name.c_str());
            }
        } else if (kind == LUA_TNUMBER) {
            whole = lua_isinteger(L, decl) != 0;
            d["type"] = "number";
            d["whole"] = whole;
            d["default"] = lua_tonumber(L, decl);
            lua_pushvalue(L, decl);
        } else if (kind == LUA_TSTRING) {
            d["type"] = "text";
            d["default"] = lua_tostring(L, decl);
            lua_pushvalue(L, decl);
        } else if (kind == LUA_TBOOLEAN) {
            d["type"] = "bool";
            d["default"] = lua_toboolean(L, decl) != 0;
            lua_pushvalue(L, decl);
        } else {
            return luaL_error(L, "params: '%s' is a number, a text, true or false, a list of names (a choice), or { number, min =, max = }", name.c_str());
        }
        declared.push_back(d);
        // (the default is on the stack) the value given, checked, in its place
        if (given) {
            lua_getfield(L, args, name.c_str());
            if (!lua_isnil(L, -1)) {
                const int got = lua_gettop(L);
                if (!choices.empty()) {
                    const std::string v = lua_type(L, got) == LUA_TSTRING ? lua_tostring(L, got) : "";
                    if (std::find(choices.begin(), choices.end(), v) == choices.end()) {
                        std::string list;
                        for (const std::string& c : choices) list += (list.empty() ? "" : ", ") + c;
                        if (wrong.empty()) wrong = "the argument '" + name + "' is one of: " + list;
                        lua_pop(L, 1);
                        lua_pushvalue(L, -1);   // (the default stands in)
                    }
                } else if (kind == LUA_TNUMBER) {
                    if (lua_type(L, got) != LUA_TNUMBER) {
                        if (wrong.empty()) wrong = "the argument '" + name + "' is a number";
                        lua_pop(L, 1);
                        lua_pushvalue(L, -1);
                    } else {
                        double v = lua_tonumber(L, got);
                        if (limited) v = std::clamp(v, lo, hi);
                        // (a level carries every number as a fraction: a whole argument is made whole again)
                        lua_pop(L, 1);
                        if (whole && v == std::floor(v)) lua_pushinteger(L, static_cast<lua_Integer>(v)); else lua_pushnumber(L, v);
                    }
                } else if (kind == LUA_TSTRING) {
                    if (lua_type(L, got) != LUA_TSTRING) {
                        if (wrong.empty()) wrong = "the argument '" + name + "' is a text";
                        lua_pop(L, 1);
                        lua_pushvalue(L, -1);
                    }
                } else if (kind == LUA_TBOOLEAN) {
                    if (lua_type(L, got) != LUA_TBOOLEAN) {
                        if (wrong.empty()) wrong = "the argument '" + name + "' is true or false";
                        lua_pop(L, 1);
                        lua_pushvalue(L, -1);
                    }
                }
                lua_remove(L, -2);       // the default goes; the given value stays
            } else {
                lua_pop(L, 1);
            }
        }
        lua_setfield(L, out, name.c_str());
        lua_settop(L, out);
    }
    lua_pushstring(L, declared.dump().c_str());
    lua_setfield(L, LUA_REGISTRYINDEX, kParamsKey);
    if (!wrong.empty()) return luaL_error(L, "%s", wrong.c_str());
    lua_pushvalue(L, out);
    return 1;
}

void openProcgenLibrary(ScriptVM& vm) {
    lua_State* L = luaState(vm);

    registerMetatable(L, kSdfMt, sdfGc);
    registerMetatable(L, kMeshMt, meshGc);

    // The LSystem metatable also carries an __index method table (rule/expand),
    // so a script writes `sys:rule(...)` / `sys:expand(...)`.
    if (luaL_newmetatable(L, kLSystemMt)) {
        lua_pushcfunction(L, lsystemGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_lsystem_rule);
        lua_setfield(L, -2, "rule");
        lua_pushcfunction(L, l_lsystem_expand);
        lua_setfield(L, -2, "expand");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);

    // ParametricLSystem: rule/expand methods; ModuleString is opaque (just __gc).
    if (luaL_newmetatable(L, kPLSystemMt)) {
        lua_pushcfunction(L, plsystemGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_plsystem_rule);
        lua_setfield(L, -2, "rule");
        lua_pushcfunction(L, l_plsystem_expand);
        lua_setfield(L, -2, "expand");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);
    registerMetatable(L, kModulesMt, modulesGc);

    // The Scope metatable carries the split-grammar op methods (ADR-0042 Phase 2).
    if (luaL_newmetatable(L, kScopeMt)) {
        lua_pushcfunction(L, scopeGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_scope_corner); lua_setfield(L, -2, "corner");
        lua_pushcfunction(L, l_scope_center); lua_setfield(L, -2, "center");
        lua_pushcfunction(L, l_scope_size);   lua_setfield(L, -2, "size");
        lua_pushcfunction(L, l_scope_split);  lua_setfield(L, -2, "split");
        lua_pushcfunction(L, l_scope_divide); lua_setfield(L, -2, "divide");
        lua_pushcfunction(L, l_scope_inset);  lua_setfield(L, -2, "inset");
        lua_pushcfunction(L, l_scope_box);    lua_setfield(L, -2, "box");
        lua_pushcfunction(L, l_scope_shell);  lua_setfield(L, -2, "shell");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);

    // The Field metatable carries the texture-compose methods (ADR-0043).
    if (luaL_newmetatable(L, kFieldMt)) {
        lua_pushcfunction(L, fieldGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_field_add);        lua_setfield(L, -2, "add");
        lua_pushcfunction(L, l_field_mul);        lua_setfield(L, -2, "mul");
        lua_pushcfunction(L, l_field_mix);        lua_setfield(L, -2, "mix");
        lua_pushcfunction(L, l_field_scale_bias); lua_setfield(L, -2, "scale_bias");
        lua_pushcfunction(L, l_field_clamp);      lua_setfield(L, -2, "clamp");
        lua_pushcfunction(L, l_field_smoothstep); lua_setfield(L, -2, "smoothstep");
        lua_pushcfunction(L, l_field_invert);     lua_setfield(L, -2, "invert");
        lua_pushcfunction(L, l_field_min);        lua_setfield(L, -2, "min");
        lua_pushcfunction(L, l_field_max);        lua_setfield(L, -2, "max");
        lua_pushcfunction(L, l_field_mix_by);     lua_setfield(L, -2, "mix_by");
        lua_pushcfunction(L, l_field_pow);        lua_setfield(L, -2, "pow");
        lua_pushcfunction(L, l_field_warp);       lua_setfield(L, -2, "warp");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);
    // The ColorField metatable (texture.color): mix_by / mul / tint.
    if (luaL_newmetatable(L, kColorFieldMt)) {
        lua_pushcfunction(L, colorFieldGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_color_mix_by); lua_setfield(L, -2, "mix_by");
        lua_pushcfunction(L, l_color_mul);    lua_setfield(L, -2, "mul");
        lua_pushcfunction(L, l_color_tint);   lua_setfield(L, -2, "tint");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);
    registerMetatable(L, kImageMt, imageGc);      // Image is opaque (just __gc)
    registerMetatable(L, kMaterialMt, materialGc);  // Material is opaque (just __gc)
    registerMetatable(L, kRegionsMt, regionsGc);  // flatten regions handle (opaque)

    // The HeightField metatable carries the terrain-compose methods (ADR-0043).
    if (luaL_newmetatable(L, kHeightMt)) {
        lua_pushcfunction(L, heightGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_height_add);   lua_setfield(L, -2, "add");
        lua_pushcfunction(L, l_height_mul);   lua_setfield(L, -2, "mul");
        lua_pushcfunction(L, l_height_max);   lua_setfield(L, -2, "max");
        lua_pushcfunction(L, l_height_min);   lua_setfield(L, -2, "min");
        lua_pushcfunction(L, l_height_scale); lua_setfield(L, -2, "scale");
        lua_pushcfunction(L, l_height_mix);   lua_setfield(L, -2, "mix");
        lua_pushcfunction(L, l_height_clamp); lua_setfield(L, -2, "clamp");
        lua_pushcfunction(L, l_height_at);    lua_setfield(L, -2, "at");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);

    // The Model metatable carries the compose methods (ADR-0042 Phase 3).
    if (luaL_newmetatable(L, kModelMt)) {
        lua_pushcfunction(L, modelGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_model_add);            lua_setfield(L, -2, "add");
        lua_pushcfunction(L, l_model_add_solid);      lua_setfield(L, -2, "add_solid");
        lua_pushcfunction(L, l_model_add_instances);  lua_setfield(L, -2, "add_instances");
        lua_pushcfunction(L, l_model_use);            lua_setfield(L, -2, "use");
        lua_pushcfunction(L, l_model_shape);          lua_setfield(L, -2, "shape");
        lua_pushcfunction(L, l_model_mirrored);       lua_setfield(L, -2, "mirrored");
        lua_pushcfunction(L, l_model_posed);          lua_setfield(L, -2, "posed");
        lua_pushcfunction(L, l_model_name);           lua_setfield(L, -2, "name");
        lua_pushcfunction(L, l_model_level);          lua_setfield(L, -2, "level");
        lua_pushcfunction(L, l_model_levels);         lua_setfield(L, -2, "levels");
        lua_pushcfunction(L, l_model_joints);         lua_setfield(L, -2, "joints");
        lua_pushcfunction(L, l_model_collide);        lua_setfield(L, -2, "collide");
        lua_pushcfunction(L, l_model_add_collider);   lua_setfield(L, -2, "add_collider");
        lua_pushcfunction(L, l_model_merge);          lua_setfield(L, -2, "merge");
        lua_pushcfunction(L, l_model_part_count);     lua_setfield(L, -2, "part_count");
        lua_pushcfunction(L, l_model_instance_count); lua_setfield(L, -2, "instance_count");
        lua_pushcfunction(L, l_model_collider_count); lua_setfield(L, -2, "collider_count");
        lua_pushcfunction(L, l_model_flatten);        lua_setfield(L, -2, "flatten");
        lua_pushcfunction(L, l_model_conform);        lua_setfield(L, -2, "conform");
        lua_pushcfunction(L, l_model_node);           lua_setfield(L, -2, "node");
        lua_pushcfunction(L, l_model_find);           lua_setfield(L, -2, "find");
        lua_pushcfunction(L, l_model_node_count);     lua_setfield(L, -2, "node_count");
        lua_pushcfunction(L, l_model_material);       lua_setfield(L, -2, "material");
        lua_pushcfunction(L, l_model_has_material);   lua_setfield(L, -2, "has_material");
        lua_pushcfunction(L, l_model_material_count); lua_setfield(L, -2, "material_count");
        lua_pushcfunction(L, l_model_marker);         lua_setfield(L, -2, "marker");
        lua_pushcfunction(L, l_model_marker_at);      lua_setfield(L, -2, "marker_at");
        lua_pushcfunction(L, l_model_marker_count);   lua_setfield(L, -2, "marker_count");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);

    // A node of a model (#191, model step 1): what m:node returns.
    if (luaL_newmetatable(L, kNodeMt)) {
        lua_pushcfunction(L, nodeGc);
        lua_setfield(L, -2, "__gc");
        lua_newtable(L);
        lua_pushcfunction(L, l_node_add);    lua_setfield(L, -2, "add");
        lua_pushcfunction(L, l_node_node);   lua_setfield(L, -2, "node");
        lua_pushcfunction(L, l_node_name);   lua_setfield(L, -2, "name");
        lua_pushcfunction(L, l_node_parent); lua_setfield(L, -2, "parent");
        lua_pushcfunction(L, l_node_point);  lua_setfield(L, -2, "point");
        lua_pushcfunction(L, l_node_marker); lua_setfield(L, -2, "marker");
        lua_pushcfunction(L, l_node_use);    lua_setfield(L, -2, "use");
        lua_pushcfunction(L, l_node_motion); lua_setfield(L, -2, "motion");
        lua_pushcfunction(L, l_node_shape);  lua_setfield(L, -2, "shape");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);

    static const luaL_Reg kSdfFns[] = {
        {"sphere", l_sdf_sphere},
        {"box", l_sdf_box},
        {"capsule", l_sdf_capsule},
        {"union", l_sdf_union},
        {"intersect", l_sdf_intersect},
        {"subtract", l_sdf_subtract},
        {"smooth_union", l_sdf_smooth_union},
        {"smooth_union_all", l_sdf_smooth_union_all},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kSdfFns);
    lua_setglobal(L, "sdf");

    static const luaL_Reg kNoiseFns[] = {
        {"value2", l_noise_value2},
        {"fbm2", l_noise_fbm2},
        {"fbm3", l_noise_fbm3},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kNoiseFns);
    lua_setglobal(L, "noise");

    static const luaL_Reg kMeshFns[] = {
        {"box", l_mesh_box},
        {"sphere", l_mesh_sphere},
        {"cylinder", l_mesh_cylinder},
        {"cone", l_mesh_cone},
        {"plane", l_mesh_plane},
        {"torus", l_mesh_torus},
        {"capsule", l_mesh_capsule},
        {"cabin_interior", l_mesh_cabin_interior},
        {"occupant", l_mesh_occupant},
        {"person", l_mesh_person},
        {"merge", l_mesh_merge},
        {"lathe", l_mesh_lathe},
        {"translate", l_mesh_translate},
        {"place", l_mesh_place},
        {"scale", l_mesh_scale},
        {"rotate_x", l_mesh_rotate_x},
        {"rotate_y", l_mesh_rotate_y},
        {"rotate_z", l_mesh_rotate_z},
        {"orient", l_mesh_orient},
        {"recompute_normals", l_mesh_recompute_normals},
        {"bake_height_color", l_mesh_bake_height_color},
        {"set_uv", l_mesh_set_uv},
        {"uv_by", l_mesh_uv_by},
        {"quad", l_mesh_quad},
        {"icosphere", l_mesh_icosphere},
        {"displace", l_mesh_displace},
        {"cut", l_mesh_cut},
        {"facet", l_mesh_facet},
        {"lean_normals", l_mesh_lean_normals},
        {"color_by", l_mesh_color_by},
        {"tube", l_mesh_tube},
        {"block", l_mesh_block},
        {"box_frame", l_mesh_box_frame},
        {"polygon", l_mesh_polygon},
        {"prism", l_mesh_prism},
        {"column", l_mesh_column},
        {"flat_shade", l_mesh_flat_shade},
        {"autosmooth", l_mesh_autosmooth},
        {"audit", l_mesh_audit},
        {"sweep", l_mesh_sweep},
        {"extrude", l_mesh_extrude},
        {"revolve", l_mesh_revolve},
        {"loft", l_mesh_loft},
        {"superquadric", l_mesh_superquadric},
        {"rounded_box", l_mesh_rounded_box},
        {"move_by", l_mesh_move_by},
        {"transfer_normals", l_mesh_transfer_normals},
        {"unwrap", l_mesh_unwrap},
        {"tangents", l_mesh_tangents},
        {"bake", l_mesh_bake},
        {"bake_parts", l_mesh_bake_parts},
        {"annulus", l_mesh_annulus},
        {"band", l_mesh_band},
        {"fill", l_mesh_fill},
        {"skirt", l_mesh_skirt},
        {"section", l_mesh_section},
        {"paint", l_mesh_paint},
        {"warp", l_mesh_warp},
        {"bend", l_mesh_bend},
        {"twist", l_mesh_twist},
        {"taper", l_mesh_taper},
        {"mirror", l_mesh_mirror},
        {"array", l_mesh_array},
        {"array_along", l_mesh_array_along},
        {"weld", l_mesh_weld},
        {"simplify", l_mesh_simplify},
        {"split_non_manifold", l_mesh_split_non_manifold},
        {"fill_holes", l_mesh_fill_holes},
        {"remesh", l_mesh_remesh},
        {"hull", l_mesh_hull},
        {"tri", l_mesh_tri},
        {"wedge", l_mesh_wedge},
        {"cube_sphere", l_mesh_cube_sphere},
        {"cross_cards", l_mesh_cross_cards},
        {"ribbon", l_mesh_ribbon},
        {"project_uv", l_mesh_project_uv},
        {"planar_uv", l_mesh_planar_uv},
        {"union", l_mesh_union},
        {"subtract", l_mesh_subtract},
        {"intersect", l_mesh_intersect},
        {"sheet", l_mesh_sheet}, {"bspline_surface", l_mesh_bspline_surface},
        {"ruled", l_mesh_ruled},
        {"patch", l_mesh_patch},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kMeshFns);
    // (#191) the curve words: mesh.profile.*, mesh.path.*
    static const luaL_Reg kProfileFns[] = {
        {"rect", l_profile_rect}, {"rounded_rect", l_profile_rounded_rect}, {"circle", l_profile_circle},
        {"ellipse", l_profile_ellipse}, {"superellipse", l_profile_superellipse}, {"polygon", l_profile_polygon},
        {"star", l_profile_star}, {"fillet", l_profile_fillet}, {"offset", l_profile_offset},
        {"resample", l_profile_resample}, {"open", l_profile_open}, {nullptr, nullptr},
    };
    luaL_newlib(L, kProfileFns);
    lua_setfield(L, -2, "profile");
    static const luaL_Reg kPathFns[] = {
        {"line", l_path_line}, {"arc", l_path_arc}, {"circle", l_path_circle}, {"helix", l_path_helix},
        {"spline", l_path_spline}, {"bspline", l_path_bspline}, {"bezier", l_path_bezier}, {"resample", l_path_resample}, {"length", l_path_length},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kPathFns);
    lua_setfield(L, -2, "path");
    lua_setglobal(L, "mesh");

    registerPolyMetatable(L);
    static const luaL_Reg kPolyFns[] = {
        {"section", l_poly_section}, {"resample", l_poly_resample}, {"loft", l_poly_loft}, {"box", l_poly_box},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kPolyFns);
    lua_setglobal(L, "poly");

    static const luaL_Reg kStylizedFns[] = {
        {"tree", l_stylized_tree},
        {"rock", l_stylized_rock},
        {"grass", l_stylized_grass},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kStylizedFns);
    lua_setglobal(L, "stylized");

    static const luaL_Reg kRealFns[] = {
        {"tree", l_real_tree},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kRealFns);
    lua_setglobal(L, "real");

    lua_pushcfunction(L, l_scope);
    lua_setglobal(L, "scope");

    static const luaL_Reg kLSystemFns[] = {
        {"create", l_lsystem_create},
        {"parametric", l_lsystem_parametric},
        {"turtle_mesh", l_turtle_mesh},
        {"turtle_mesh_sdf", l_turtle_mesh_sdf},
        {"segments", l_lsystem_segments},
        {"leaves", l_lsystem_leaves},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kLSystemFns);
    lua_setglobal(L, "lsystem");

    // tree.skin(modules, params, seed) -> bark, leaves — the grammar-agnostic
    // skinner, so Lua authors the grammar (lsystem.parametric) and skins it.
    static const luaL_Reg kTreeFns[] = {
        {"skin", l_tree_skin},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kTreeFns);
    lua_setglobal(L, "tree");

    static const luaL_Reg kBuildingFns[] = {
        {"grow", l_building_grow},
        {"grow_parts", l_building_grow_parts},
        {"grow_plan_parts", l_building_grow_plan_parts},
        {"space_graph", l_building_space_graph},
        {"section", l_building_section},
        {"circulation", l_building_circulation},
        {"mass", l_building_mass},
        {"envelope", l_building_envelope},
        {"cells", l_building_cells},
        {"grow_floor", l_building_grow_floor},
        {"height", l_building_height},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kBuildingFns);
    lua_setglobal(L, "building");

    if (luaL_newmetatable(L, kRngMt)) {   // ProcRng is trivially destructible: no __gc
        lua_newtable(L);
        lua_pushcfunction(L, l_rng_next);  lua_setfield(L, -2, "next");
        lua_pushcfunction(L, l_rng_range); lua_setfield(L, -2, "range");
        lua_pushcfunction(L, l_rng_below); lua_setfield(L, -2, "below");
        lua_setfield(L, -2, "__index");
    }
    lua_pop(L, 1);
    static const luaL_Reg kRngFns[] = {{"new", l_rng_new}, {nullptr, nullptr}};
    luaL_newlib(L, kRngFns);
    lua_setglobal(L, "rng");

    static const luaL_Reg kFurnitureFns[] = {
        {"lamp", l_furniture_lamp},
        {"traffic_signal", l_furniture_traffic_signal},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kFurnitureFns);
    lua_setglobal(L, "streetfurniture");

    static const luaL_Reg kInteriorFurnitureFns[] = {
        {"piece", l_furniture_piece},
        {"pieces", l_furniture_pieces},
        {"uses", l_furniture_uses},
        {"anchors", l_furniture_anchors},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kInteriorFurnitureFns);
    lua_setglobal(L, "furniture");

    static const luaL_Reg kModelFns[] = {
        {"new", l_model_new},
        {"get", l_model_get_closed},                  // openModelStore replaces this
        {"from_file", l_model_from_files_closed},     // openModelFiles replaces these two
        {"from_files", l_model_from_files_closed},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kModelFns);
    lua_setglobal(L, "model");
    lua_pushcfunction(L, l_params);
    lua_setglobal(L, "params");

    // Retired with the old meshers (roads-v2 cleanup): `union`, `weld` and
    // `roadbed` wrapped the ribbon-union / SDF roadbed the engine path had already
    // dropped — `solid` does the same job through the lattice, and takes the same
    // spines-or-layout argument. `lane_markings` and `deck` wrapped the analytic
    // marking and bridge kits; the lattice paints markings per road class and
    // builds its own layered bridges. No shipped script used any of the four.
    static const luaL_Reg kCityFns[] = {
        {"lots", l_city_lots},
        {"road_builders", l_city_road_builders},
        {"stroke", l_city_stroke},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kCityFns);
    lua_setglobal(L, "city");

    static const luaL_Reg kTextureFns[] = {
        {"constant", l_tex_constant},
        {"noise", l_tex_noise},
        {"fbm", l_tex_fbm},
        {"checker", l_tex_checker},
        {"brick", l_tex_brick},
        {"gradient_y", l_tex_gradient_y},
        {"bake_gray", l_tex_bake_gray},
        {"bake_color", l_tex_bake_color},
        {"bake_normal", l_tex_bake_normal},
        {"tile_noise", l_tex_tile_noise},
        {"tile_fbm", l_tex_tile_fbm},
        {"cells", l_tex_cells},
        {"cell_edges", l_tex_cell_edges},
        {"cell_id", l_tex_cell_id},
        {"bands", l_tex_bands},
        {"color", l_tex_color},
        {"bake_rgba", l_tex_bake_rgba},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kTextureFns);
    lua_setglobal(L, "texture");

    static const luaL_Reg kMaterialFns[] = {
        {"new", l_material_new},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kMaterialFns);
    lua_setglobal(L, "material");

    lua_pushcfunction(L, l_polygonize);
    lua_setglobal(L, "polygonize");
    // `terrain` is a table of heightfield ops (ADR-0043) that is also CALLABLE:
    // terrain(params, seed) runs the C++ preset via __call; terrain.fbm{...} etc.
    // compose a heightfield, terrain.mesh(field, {...}) tessellates it.
    static const luaL_Reg kTerrainFns[] = {
        {"flat", l_terr_flat},     {"noise", l_terr_noise},
        {"fbm", l_terr_fbm},       {"ridged", l_terr_ridged},
        {"warp", l_terr_warp},     {"terrace", l_terr_terrace},
        {"conform", l_terr_conform},
        {"flat_sites", l_terr_flat_sites}, {"route", l_terr_route},
        {"mesh", l_terr_mesh},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kTerrainFns);
    lua_newtable(L);                                  // its metatable
    lua_pushcfunction(L, l_terrain_preset);
    lua_setfield(L, -2, "__call");
    lua_setmetatable(L, -2);
    lua_setglobal(L, "terrain");
    lua_pushcfunction(L, l_scatter);
    lua_setglobal(L, "scatter");

    static const luaL_Reg kPlanetFns[] = {
        {"rocky", l_planet_rocky},
        {"gas", l_planet_gas},
        {"gas_texture", l_planet_gas_texture},
        {"gas_ball", l_planet_gas_ball},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kPlanetFns);
    lua_setglobal(L, "planet");
}

// Load + run `code` as a chunk that must leave ONE return value on the stack.
// On failure: formats the Lua error into *error, cleans the stack, returns
// false. The shared preamble of every runProcgen* entry point below.
static bool runProcgenChunk(lua_State* L, const std::string& code,
                            std::string* error) {
    if (loadScriptChunk(L, code, code) != LUA_OK ||   // (named by its own text, as luaL_loadstring names it)
        lua_pcall(L, 0, 1, 0) != LUA_OK) {
        if (error != nullptr) {
            const char* msg = lua_tostring(L, -1);
            *error = msg != nullptr ? msg : "unknown Lua error";
        }
        lua_pop(L, 1);
        return false;
    }
    return true;
}

bool runProcgenMesh(ScriptVM& vm, const std::string& code,
                    std::shared_ptr<RenderMesh>& out, std::string* error) {
    lua_State* L = luaState(vm);
    if (!runProcgenChunk(L, code, error)) return false;

    if (auto* mesh = static_cast<MeshPtr*>(luaL_testudata(L, -1, kMeshMt))) {
        out = *mesh;
        lua_pop(L, 1);
        return true;
    }
    // A Model return flattens to a single mesh (parts + stamped instances), so a
    // composed recipe works with single-mesh consumers / preview (ADR-0042).
    if (auto* mdl = static_cast<ModelPtr*>(luaL_testudata(L, -1, kModelMt))) {
        out = std::make_shared<RenderMesh>(flattenModel(**mdl));
        lua_pop(L, 1);
        return true;
    }
    if (error != nullptr) *error = "procgen script did not return a Mesh or Model";
    lua_pop(L, 1);
    return false;
}


void openModelStore(ScriptVM& vm, ModelGetter get) {
    lua_State* L = luaState(vm);
    lua_getglobal(L, "model");
    if (!lua_istable(L, -1)) { lua_pop(L, 1); return; }   // openProcgenLibrary first
    void* mem = lua_newuserdatauv(L, sizeof(ModelGetter), 0);
    new (mem) ModelGetter(std::move(get));
    if (luaL_newmetatable(L, kModelGetterMt)) {
        lua_pushcfunction(L, modelGetterGc);
        lua_setfield(L, -2, "__gc");
    }
    lua_setmetatable(L, -2);
    lua_pushcclosure(L, l_model_get, 1);
    lua_setfield(L, -2, "get");
    lua_pop(L, 1);
}

void openModelFiles(ScriptVM& vm, ModelFileSource source) {
    lua_State* L = luaState(vm);
    lua_getglobal(L, "model");
    if (!lua_istable(L, -1)) { lua_pop(L, 1); return; }   // openProcgenLibrary first
    // The host's resolver lives in a userdata the two closures share and Lua frees with the state.
    void* mem = lua_newuserdatauv(L, sizeof(ModelFileSource), 0);
    new (mem) ModelFileSource(std::move(source));
    if (luaL_newmetatable(L, kModelFilesMt)) {
        lua_pushcfunction(L, modelFilesGc);
        lua_setfield(L, -2, "__gc");
    }
    lua_setmetatable(L, -2);
    lua_pushvalue(L, -1);
    lua_pushcclosure(L, l_model_from_file, 1);
    lua_setfield(L, -3, "from_file");
    lua_pushcclosure(L, l_model_from_files, 1);
    lua_setfield(L, -2, "from_files");
    lua_pop(L, 1);
}

std::string declaredParams(ScriptVM& vm) {
    lua_State* L = luaState(vm);
    lua_getfield(L, LUA_REGISTRYINDEX, kParamsKey);
    const std::string out = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "";
    lua_pop(L, 1);
    return out;
}

void setRecipeArgs(ScriptVM& vm, const std::string& optsJson) {
    nlohmann::json opts = nlohmann::json::parse(optsJson, nullptr, false);
    if (opts.is_discarded() || !opts.is_object()) return;   // ignore malformed opts
    lua_State* L = luaState(vm);
    pushJson(L, opts, JsonNumbers::AsFloat);
    lua_setglobal(L, "args");
}

void setGlobalHeightField(ScriptVM& vm, const char* name, HeightField field) {
    lua_State* L = luaState(vm);
    pushHeight(L, std::move(field));     // same userdata terrain.fbm{} returns
    lua_setglobal(L, name);              // the recipe samples/conforms it as `name`
}

bool runProcgenModelValue(ScriptVM& vm, const std::string& code, ProcModel& out,
                          std::string* error) {
    lua_State* L = luaState(vm);
    if (!runProcgenChunk(L, code, error)) return false;
    if (auto* mdl = static_cast<ModelPtr*>(luaL_testudata(L, -1, kModelMt))) {
        out = **mdl;                     // copy out the parts + instance groups
        lua_pop(L, 1);
        return true;
    }
    if (auto* mesh = static_cast<MeshPtr*>(luaL_testudata(L, -1, kMeshMt))) {
        { ProcPart p; p.mesh = **mesh; out.parts.push_back(std::move(p)); }  // bare mesh = one part
        lua_pop(L, 1);
        return true;
    }
    if (error != nullptr) *error = "procgen script did not return a Model or Mesh";
    lua_pop(L, 1);
    return false;
}

bool runProcgenTexture(ScriptVM& vm, const std::string& code, TextureData& out,
                       std::string* error) {
    lua_State* L = luaState(vm);
    if (!runProcgenChunk(L, code, error)) return false;
    if (auto* img = static_cast<ImagePtr*>(luaL_testudata(L, -1, kImageMt))) {
        out = **img;
        lua_pop(L, 1);
        return true;
    }
    if (error != nullptr) *error = "procgen script did not return an Image";
    lua_pop(L, 1);
    return false;
}

namespace {
// Read one model part from the value at `idx`: either a Mesh userdata, or a
// table { mesh=, texture=, alpha_test=, albedo=, roughness=, metallic= }.
bool readModelPart(lua_State* L, int idx, ScriptMeshPart& part) {
    idx = lua_absindex(L, idx);
    if (auto* m = static_cast<MeshPtr*>(luaL_testudata(L, idx, kMeshMt))) {
        part.mesh = *m;
        part.hasMaterial = true;   // table/list parts describe themselves
        return true;
    }
    if (!lua_istable(L, idx)) return false;
    lua_getfield(L, idx, "mesh");
    auto* m = static_cast<MeshPtr*>(luaL_testudata(L, -1, kMeshMt));
    if (m == nullptr) { lua_pop(L, 1); return false; }
    part.mesh = *m;
    lua_pop(L, 1);
    part.hasMaterial = true;
    part.roughness = static_cast<float>(optField(L, idx, "roughness", part.roughness));
    part.metallic = static_cast<float>(optField(L, idx, "metallic", part.metallic));
    lua_getfield(L, idx, "alpha_test");
    part.alphaTest = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    lua_getfield(L, idx, "wind");
    part.wind = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    lua_getfield(L, idx, "texture");
    if (lua_isstring(L, -1)) part.texture = lua_tostring(L, -1);
    lua_pop(L, 1);
    part.albedo = optVec3Field(L, idx, "albedo", part.albedo);
    return true;
}
}  // namespace

bool runProcgenModel(ScriptVM& vm, const std::string& code,
                     std::vector<ScriptMeshPart>& out, std::string* error) {
    lua_State* L = luaState(vm);
    if (!runProcgenChunk(L, code, error)) return false;

    out.clear();
    // A single Mesh return -> one part using the caller's default material.
    if (luaL_testudata(L, -1, kMeshMt) != nullptr) {
        ScriptMeshPart part;
        readModelPart(L, -1, part);
        part.hasMaterial = false;
        out.push_back(std::move(part));
        lua_pop(L, 1);
        return true;
    }
    // Otherwise a list (array) of parts (Mesh userdata or part tables).
    if (lua_istable(L, -1)) {
        lua_Integer n = luaL_len(L, -1);
        for (lua_Integer i = 1; i <= n; ++i) {
            lua_geti(L, -1, i);
            ScriptMeshPart part;
            if (readModelPart(L, -1, part)) out.push_back(std::move(part));
            lua_pop(L, 1);
        }
        lua_pop(L, 1);
    }
    if (out.empty()) {
        if (error != nullptr) *error = "procgen script did not return a model";
        return false;
    }
    return true;
}

}  // namespace engine
