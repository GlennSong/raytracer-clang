#include "building_uses.h"

#include "facade_kit.h"
#include "architect.h"   // civicRoomsFor
#include "../../script_assets.h"
#include "../../../log.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../../scripting/lua_state.h"
#include "../../scripting/script_vm.h"
#endif

#include <chrono>
#include <filesystem>
#include <map>
#include <mutex>
#include <set>
#include <vector>

namespace engine {

namespace {

struct UseBook {
    std::map<std::string, std::string> byRecipe, byPlaceType;
    std::set<std::string> debug;   // the recipes marked `debug = true`: a test building no city table rolls
    bool loaded = false;
    std::string path;
    std::filesystem::file_time_type stamp{};
    std::chrono::steady_clock::time_point checked{};
    int generation = 0;
};

std::mutex& bookMutex() { static std::mutex m; return m; }
UseBook& book() { static UseBook b; return b; }

std::mutex& namesMutex() { static std::mutex m; return m; }
std::vector<std::string>& names() { static std::vector<std::string> n{""}; return n; }

#ifdef RT_ENABLE_SCRIPTING
// building_uses = { defaults = { placeType = use, ... }, recipes = { name = use | { use = use, debug = true }, ... } }
bool readBook(const std::string& source, UseBook& out, std::string& err) {
    ScriptVM vm;
    if (!vm.doString(source, &err)) return false;
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    lua_getglobal(L, "building_uses");
    if (!lua_istable(L, -1)) { err = "`building_uses` is not a table"; lua_settop(L, base); return false; }
    auto readMap = [&](const char* field, std::map<std::string, std::string>& into) {
        lua_getfield(L, -1, field);
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_type(L, -1) == LUA_TSTRING)
                    into[lua_tostring(L, -2)] = lua_tostring(L, -1);
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
    };
    readMap("defaults", out.byPlaceType);
    readMap("recipes", out.byRecipe);
    // ...and a recipe's line as a table: its use, and whether it is a DEBUG building (placed by a level, never rolled)
    lua_getfield(L, -1, "recipes");
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                const std::string name = lua_tostring(L, -2);
                lua_getfield(L, -1, "use");
                if (lua_type(L, -1) == LUA_TSTRING) out.byRecipe[name] = lua_tostring(L, -1);
                lua_pop(L, 1);
                lua_getfield(L, -1, "debug");
                if (lua_toboolean(L, -1)) out.debug.insert(name);
                lua_pop(L, 1);
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_settop(L, base);
    return true;
}
#endif

// Load the book on first use, and again whenever the file changes (looked at no more than once a second): an edit
// while the game runs reaches the next interior planned.
void refresh(UseBook& b) {
    const auto now = std::chrono::steady_clock::now();
    if (b.loaded && now - b.checked < std::chrono::seconds(1)) return;
    b.checked = now;
    const std::string path = resolveScriptPath("building_uses.lua", "");
    std::error_code ec;
    const auto stamp = path.empty() ? std::filesystem::file_time_type{} : std::filesystem::last_write_time(path, ec);
    if (b.loaded && path == b.path && stamp == b.stamp) return;
    const bool first = !b.loaded;
    b.loaded = true;
    b.path = path;
    b.stamp = stamp;
    if (path.empty()) {
        if (first) LOG_WARN << "[uses] no building_uses.lua: every building takes its place type's use";
        return;
    }
#ifdef RT_ENABLE_SCRIPTING
    UseBook next;
    std::string err;
    if (!readBook(loadScriptCode("building_uses.lua", ""), next, err)) {
        LOG_WARN << "[uses] building_uses.lua: " << err << (first ? "" : " (the uses before the edit stand)");
        return;
    }
    b.byRecipe = std::move(next.byRecipe);
    b.byPlaceType = std::move(next.byPlaceType);
    b.debug = std::move(next.debug);
    ++b.generation;
    LOG_INFO << "[uses] " << b.byRecipe.size() << " recipes' uses" << (first ? "" : " (reloaded)");
#else
    if (first) LOG_WARN << "[uses] built without Lua: every building takes its place type's use";
#endif
}

}  // namespace

std::string floorUseFor(const std::string& recipe, const std::string& placeType) {
    std::lock_guard<std::mutex> lock(bookMutex());
    UseBook& b = book();
    refresh(b);
    if (auto it = b.byRecipe.find(recipe); it != b.byRecipe.end()) return it->second;
    if (auto it = b.byPlaceType.find(placeType); it != b.byPlaceType.end()) return it->second;
    // (no book: the place type alone)
    return placeType == "home" ? "apartments" : placeType == "depot" ? "none" : "office";
}

bool floorUseListed(const std::string& recipe) {
    std::lock_guard<std::mutex> lock(bookMutex());
    UseBook& b = book();
    refresh(b);
    return b.byRecipe.count(recipe) > 0;
}

bool recipeIsDebug(const std::string& recipe) {
    std::lock_guard<std::mutex> lock(bookMutex());
    UseBook& b = book();
    refresh(b);
    return b.debug.count(recipe) > 0;
}

int buildingUsesGeneration() {
    std::lock_guard<std::mutex> lock(bookMutex());
    UseBook& b = book();
    refresh(b);
    return b.generation;
}

uint8_t internFloorUse(const std::string& use) {
    if (use.empty()) return 0;
    std::lock_guard<std::mutex> lock(namesMutex());
    std::vector<std::string>& n = names();
    for (std::size_t i = 1; i < n.size(); ++i) if (n[i] == use) return static_cast<uint8_t>(i);
    if (n.size() > 255) { LOG_WARN << "[uses] more than 255 floor uses: " << use << " is not kept"; return 0; }
    n.push_back(use);
    return static_cast<uint8_t>(n.size() - 1);
}

std::string floorUseName(uint8_t id) {
    std::lock_guard<std::mutex> lock(namesMutex());
    const std::vector<std::string>& n = names();
    return id < n.size() ? n[id] : std::string();
}

void applyFloorUse(BuildingParams& p, const std::string& recipe, const std::string& placeType) {
    const std::string use = floorUseFor(recipe, placeType);
    p.floorUse = internFloorUse(use);
    p.facadeKit = p.curtainWall ? uint8_t(0) : facadeKitFor(recipe);   // (a glass wall has no bays to dress)
    dressInKit(p);
    p.officeUse = use == "office" && !p.residential;   // (homes over a shop are homes: the recipe says so)
}

BuildingParams interiorParamsFor(const BuildingRecord& r) {
    BuildingParams params = r.params;
    applyFloorUse(params, r.recipe, r.type);
    params.civicRooms = civicRoomsFor(r.recipe);
    return params;
}

}  // namespace engine
