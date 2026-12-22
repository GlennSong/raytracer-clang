#include "street_props_spec.h"

#include "lua_state.h"      // luaState() + the Lua C API (scripting-internal)
#include "lua_helpers.h"
#include "procgen_bindings.h"
#include "procgen_mesh.h"   // luaToMesh
#include "script_modules.h"
#include "script_vm.h"
#include "../script_assets.h"

#include <tuple>

namespace engine {

namespace {

StreetPropCollider readCollider(lua_State* L, int t) {
    StreetPropCollider c;
    lua_getfield(L, t, "collider");
    if (lua_istable(L, -1)) c.half = vec3Field(L, lua_gettop(L), "half", c.half);
    lua_pop(L, 1);
    c.breaksAt = numField(L, t, "breaks_at", 0.0);
    c.mass = numField(L, t, "mass", c.mass);
    c.prefab = strField(L, t, "prefab");
    return c;
}

// A list of street tree kinds by name; a name that is none of them is said, and left out
std::vector<StreetSpecies> speciesList(lua_State* L, int t, const char* key, std::string* err) {
    std::vector<StreetSpecies> out;
    lua_getfield(L, t, key);
    if (lua_istable(L, -1))
        for (int i = 1, n = static_cast<int>(lua_rawlen(L, -1)); i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            const std::string name = lua_isstring(L, -1) ? lua_tostring(L, -1) : "";
            lua_pop(L, 1);
            int k = 0;
            while (k < static_cast<int>(StreetSpecies::Count) && name != streetSpeciesName(static_cast<StreetSpecies>(k))) ++k;
            if (k < static_cast<int>(StreetSpecies::Count)) out.push_back(static_cast<StreetSpecies>(k));
            else if (err) *err += "street_trees: no tree kind '" + name + "'; ";
        }
    lua_pop(L, 1);
    return out;
}

// `{ "oak", "street" }`: a recipe and its age, at the top of the stack
CityTreeModel treeModel(lua_State* L) {
    CityTreeModel m;
    if (!lua_istable(L, -1)) return m;
    lua_rawgeti(L, -1, 1);
    if (lua_isstring(L, -1)) m.recipe = lua_tostring(L, -1);
    lua_pop(L, 1);
    lua_rawgeti(L, -1, 2);
    if (lua_isstring(L, -1)) m.age = lua_tostring(L, -1);
    lua_pop(L, 1);
    return m;
}

// A list of them under `trees` in the table at the top of the stack
std::vector<CityTreeModel> treeModels(lua_State* L) {
    std::vector<CityTreeModel> out;
    lua_getfield(L, -1, "trees");
    if (lua_istable(L, -1))
        for (int i = 1, n = static_cast<int>(lua_rawlen(L, -1)); i <= n; ++i) {
            lua_rawgeti(L, -1, i);
            const CityTreeModel m = treeModel(L);
            if (!m.recipe.empty()) out.push_back(m);
            lua_pop(L, 1);
        }
    lua_pop(L, 1);
    return out;
}

StreetFurnitureParams::TreeRule treeRule(lua_State* L, int t, const char* key, std::string* err) {
    StreetFurnitureParams::TreeRule r;
    lua_getfield(L, t, key);
    if (lua_istable(L, -1)) {
        const int at = lua_gettop(L);
        r.bare = numField(L, at, "bare", r.bare);
        r.spacing = numField(L, at, "spacing", r.spacing);
        r.crown = numField(L, at, "crown", r.crown);
        r.kinds = speciesList(L, at, "kinds", err);
        r.instead = speciesList(L, at, "instead", err);
    }
    lua_pop(L, 1);
    return r;
}

}  // namespace

bool loadStreetProps(const std::string& levelDir, StreetPropsSpec& out, std::string* err) {
    const std::string src = loadScriptCode("street_props.lua", levelDir);
    if (src.empty()) {
        if (err) *err = "street_props.lua not found";
        return false;
    }
    ScriptVM vm;
    openProcgenLibrary(vm);
    openModuleLoader(vm, makeModuleSource(levelDir));
    if (!vm.doString("__street_props = (function() " + src + "\nend)()", err)) return false;
    lua_State* L = luaState(vm);
    lua_getglobal(L, "__street_props");
    const int t = lua_gettop(L);
    if (!lua_istable(L, t)) {
        lua_pop(L, 1);
        if (err) *err = "street_props.lua returned no table";
        return false;
    }
    const int n = static_cast<int>(luaL_len(L, t));
    for (int i = 1; i <= n; ++i) {
        lua_rawgeti(L, t, i);
        const int k = lua_gettop(L);
        if (lua_istable(L, k)) {
            StreetPropKind kind;
            kind.name = strField(L, k, "name");
            kind.every = numField(L, k, "every", kind.every);
            kind.verge = numField(L, k, "verge", kind.verge);
            kind.junction = numField(L, k, "junction", kind.junction);
            kind.mainOnly = boolField(L, k, "main_only", false);
            kind.atBusStops = boolField(L, k, "at_bus_stops", false);
            kind.minPavement = numField(L, k, "min_pavement", 0.0);
            kind.minPavementRegional = numField(L, k, "min_pavement_regional", kind.minPavement);
            lua_getfield(L, k, "seat_tags");
            if (lua_istable(L, -1)) {
                const int st = lua_gettop(L);
                for (int j = 1; j <= static_cast<int>(luaL_len(L, st)); ++j) {
                    lua_rawgeti(L, st, j);
                    if (lua_isstring(L, -1)) kind.seatTags += (kind.seatTags.empty() ? "" : " ") + std::string(lua_tostring(L, -1));
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
            kind.collider = readCollider(L, k);
            lua_getfield(L, k, "mesh");
            if (lua_isfunction(L, -1)) {
                if (lua_pcall(L, 0, 1, 0) == LUA_OK) kind.mesh = luaToMesh(L, -1);
                else if (err) *err = std::string("street prop ") + kind.name + ": " + lua_tostring(L, -1);
            }
            lua_pop(L, 1);
            lua_getfield(L, k, "spray");
            if (lua_istable(L, -1)) {
                const int sp = lua_gettop(L);
                kind.sprayEffect = strField(L, sp, "effect");
                kind.sprayRate = numField(L, sp, "rate", 0.0);
                kind.sprayUp = numField(L, sp, "up", 0.0);
            }
            lua_pop(L, 1);
            // (a kind is drawn as its prefab; a mesh() of its own is the model of a prefab that is the kind itself)
            if (kind.mesh || !kind.collider.prefab.empty()) out.kinds.push_back(std::move(kind));
        }
        lua_pop(L, 1);
    }
    lua_getfield(L, t, "legacy");
    if (lua_istable(L, -1)) {
        const int lg = lua_gettop(L);
        for (const char* name : {"bin", "bike_rack", "news_boxes"}) {
            lua_getfield(L, lg, name);
            if (lua_istable(L, -1)) out.legacy[name] = readCollider(L, lua_gettop(L));
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    for (const auto& [key, rr, hh] : {std::tuple<const char*, Real*, Real*>{"tree_trunk", &out.trunkRadius, &out.trunkHeight},
                                      std::tuple<const char*, Real*, Real*>{"lamp_post", &out.lampRadius, &out.lampHeight}}) {
        lua_getfield(L, t, key);
        if (lua_istable(L, -1)) {
            *rr = numField(L, lua_gettop(L), "radius", 0.0);
            *hh = numField(L, lua_gettop(L), "height", 0.0);
        }
        lua_pop(L, 1);
    }
    lua_getfield(L, t, "street_trees");
    if (lua_istable(L, -1)) {
        const int st = lua_gettop(L);
        out.wideFrom = numField(L, st, "wide_from", out.wideFrom);
        out.wideTrees = treeRule(L, st, "wide", err);
        out.narrowTrees = treeRule(L, st, "narrow", err);
        lua_getfield(L, st, "yard");
        if (lua_istable(L, -1)) {
            out.yardKeep = numField(L, lua_gettop(L), "keep", out.yardKeep);
            out.yardCrown = numField(L, lua_gettop(L), "crown", out.yardCrown);
            out.yardTrees = treeModels(L);
        }
        lua_pop(L, 1);
        lua_getfield(L, st, "park");
        if (lua_istable(L, -1)) {
            out.parkCrown = numField(L, lua_gettop(L), "crown", out.parkCrown);
            out.parkTrees = treeModels(L);
        }
        lua_pop(L, 1);
        lua_getfield(L, st, "models");
        if (lua_istable(L, -1)) {
            for (int k = 0; k < static_cast<int>(StreetSpecies::Count); ++k) {
                lua_getfield(L, -1, streetSpeciesName(static_cast<StreetSpecies>(k)));
                const CityTreeModel m = treeModel(L);
                if (!m.recipe.empty()) out.treeModels[static_cast<StreetSpecies>(k)] = m;
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    lua_getfield(L, t, "knock");
    if (lua_istable(L, -1)) {
        const int k = lua_gettop(L);
        out.knockPush = numField(L, k, "push", out.knockPush);
        out.knockUp = numField(L, k, "up", out.knockUp);
        out.knockUpPerSpeed = numField(L, k, "up_per_speed", out.knockUpPerSpeed);
    }
    lua_pop(L, 1);
    lua_pop(L, 1);
    return true;
}

}  // namespace engine
