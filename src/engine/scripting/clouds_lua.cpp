#include "clouds_lua.h"
#include "lua_state.h"     // the Lua C API (scripting-internal)
#include "lua_helpers.h"   // numField / strField
#include "script_vm.h"
#include "../script_assets.h"
#include "../../log.h"
#include <mutex>
#include <tuple>

namespace engine {

namespace {
// a list of exactly `n` numbers at t[key] into `v`; absent: untouched (true); otherwise false
bool numbers(lua_State* L, int t, const char* key, float* v, int n) {
    lua_getfield(L, t, key);
    if (lua_isnil(L, -1)) { lua_pop(L, 1); return true; }
    bool ok = lua_istable(L, -1) && luaL_len(L, -1) == n;
    for (int i = 0; ok && i < n; ++i) {
        lua_rawgeti(L, -1, i + 1);
        ok = lua_isnumber(L, -1);
        if (ok) v[i] = static_cast<float>(lua_tonumber(L, -1));
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    return ok;
}
}  // namespace

bool loadCloudsSource(const std::string& code, CloudBook& out, std::string* err) {
    ScriptVM vm;
    lua_State* L = luaState(vm);
    auto fail = [&](const std::string& why) { if (err) *err = "clouds.lua: " + why; return false; };
    if (luaL_loadstring(L, code.c_str()) != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK)
        return fail(lua_tostring(L, -1) ? lua_tostring(L, -1) : "did not run");
    if (!lua_istable(L, -1)) return fail("returns no table");
    const int root = lua_gettop(L);
    CloudBook book;
    book.shapeScale = static_cast<float>(numField(L, root, "shape_scale", book.shapeScale));
    book.shadow = static_cast<float>(numField(L, root, "shadow", book.shadow));
    book.organisation = static_cast<float>(numField(L, root, "organisation", book.organisation));
    book.sizeSkew = static_cast<float>(numField(L, root, "size_skew", book.sizeSkew));
    if (book.shadow < 0.0f || book.shadow > 1.0f) return fail("shadow: 0..1");
    lua_getfield(L, root, "map");
    if (lua_istable(L, -1)) {
        const int m = lua_gettop(L);
        book.mapExtent = static_cast<float>(numField(L, m, "extent", book.mapExtent));
        book.mapSize = static_cast<int>(numField(L, m, "size", book.mapSize));
        book.rebuildMetres = static_cast<float>(numField(L, m, "rebuild_m", book.rebuildMetres));
    }
    lua_pop(L, 1);
    if (book.mapExtent < 1000.0f || book.mapSize < 64 || book.mapSize > 4096) return fail("map: extent >= 1000, size 64..4096");
    lua_getfield(L, root, "types");
    if (!lua_istable(L, -1) || luaL_len(L, -1) != 4) return fail("types: exactly four, mild to severe");
    const int types = lua_gettop(L);
    for (int i = 0; i < 4; ++i) {
        lua_rawgeti(L, types, i + 1);
        if (!lua_istable(L, -1)) return fail("types[" + std::to_string(i + 1) + "] is not a table");
        const int t = lua_gettop(L);
        CloudTypeSpec& c = book.types[static_cast<std::size_t>(i)];
        c.name = strField(L, t, "name");
        if (c.name.empty()) c.name = "type" + std::to_string(i + 1);
        c.base = static_cast<float>(numField(L, t, "base", c.base));
        c.top = static_cast<float>(numField(L, t, "top", c.top));
        c.density = static_cast<float>(numField(L, t, "density", c.density));
        c.erosion = static_cast<float>(numField(L, t, "erosion", c.erosion));
        c.anvil = static_cast<float>(numField(L, t, "anvil", c.anvil));
        c.aspect = static_cast<float>(numField(L, t, "aspect", c.aspect));
        c.low = static_cast<float>(numField(L, t, "low", c.low));
        float r[2] = {c.radiusMin, c.radiusMax};
        if (!numbers(L, t, "profile", c.profile.data(), 4) || !numbers(L, t, "radius", r, 2))
            return fail("type `" + c.name + "`: profile is four numbers, radius two");
        c.radiusMin = r[0];
        c.radiusMax = r[1];
        if (!(c.top > c.base) || !(c.radiusMin > 0.0f && c.radiusMax >= c.radiusMin) || c.aspect < 1.0f ||
            !(c.low > 0.0f && c.low <= 1.0f))
            return fail("type `" + c.name + "`: top > base, 0 < radius min <= max, aspect >= 1, 0 < low <= 1");
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    // THE WEATHERS (ADR-0388): one table per state, every field given (a state's numbers are its whole definition)
    lua_getfield(L, root, "weathers");
    if (!lua_istable(L, -1)) return fail("weathers: clear, fair, overcast and storm");
    const int weathers = lua_gettop(L);
    const char* names[4] = {"clear", "fair", "overcast", "storm"};
    for (int k = 0; k < 4; ++k) {
        lua_getfield(L, weathers, names[k]);
        if (!lua_istable(L, -1)) return fail(std::string("weathers.") + names[k] + " is missing");
        const int t = lua_gettop(L);
        WeatherTargets& w = book.weathers[static_cast<std::size_t>(k)];
        const char* keys[17] = {"coverage", "density", "scale", "sun", "ambient", "shadow_soften", "wind", "gust",
                                "humidity", "inversion", "convection", "lift", "rain", "rain_cover", "lightning", "deck",
                                "most_cloud"};
        float* fields[17] = {&w.coverage, &w.density, &w.scale, &w.sunScale, &w.ambientScale, &w.shadowSoften,
                             &w.windSpeed, &w.windGust, &w.humidity, &w.inversion, &w.convection, &w.lift,
                             &w.rainRate, &w.rainCover, &w.lightningPerMin, &w.deck, &w.mostCloud};
        for (int f = 0; f < 17; ++f) {
            lua_getfield(L, t, keys[f]);
            if (!lua_isnumber(L, -1)) return fail(std::string("weathers.") + names[k] + "." + keys[f] + " is not a number");
            *fields[f] = static_cast<float>(lua_tonumber(L, -1));
            lua_pop(L, 1);
        }
        float range[2] = {-1.0f, -1.0f};
        if (!numbers(L, t, "types", range, 2) || range[0] < 0.0f || range[1] > 1.0f || range[0] > range[1])
            return fail(std::string("weathers.") + names[k] + ".types: { lo, hi } within 0..1");
        w.typeLo = range[0];
        w.typeHi = range[1];
        // THE HIGH CLOUDS (ADR-0797): { least, most } of each kind
        const std::tuple<const char*, float*, float*> high[3] = {
            {"cirrus", &w.highLeast.cirrus, &w.highMost.cirrus},
            {"veil", &w.highLeast.veil, &w.highMost.veil},
            {"ripples", &w.highLeast.ripples, &w.highMost.ripples}};
        for (const auto& [key, least, most] : high) {
            float span[2] = {-1.0f, -1.0f};
            if (!numbers(L, t, key, span, 2) || span[0] < 0.0f || span[1] > 1.0f || span[0] > span[1])
                return fail(std::string("weathers.") + names[k] + "." + key + ": { least, most } within 0..1");
            *least = span[0];
            *most = span[1];
        }
        float mist[2] = {-1.0f, -1.0f};   // (ADR-0798)
        if (!numbers(L, t, "mist", mist, 2) || mist[0] < 0.0f || mist[0] > mist[1])
            return fail(std::string("weathers.") + names[k] + ".mist: { least, most }, 0 or more");
        w.mistLeast = mist[0];
        w.mistMost = mist[1];
        if (w.coverage < 0.0f || w.coverage > 1.0f) return fail(std::string("weathers.") + names[k] + ".coverage: 0..1");
        if (w.rainRate < 0.0f || !(w.rainCover > 0.0f && w.rainCover < 1.0f) || w.lightningPerMin < 0.0f ||
            !(w.deck >= 0.0f && w.deck <= w.mostCloud && w.mostCloud <= 1.0f))
            return fail(std::string("weathers.") + names[k] + ": rain >= 0, 0 < rain_cover < 1, lightning >= 0, 0 <= deck <= most_cloud <= 1");
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    // LIGHTNING (ADR-0635): where a storm's strikes fall, their flash, the bolt's shape (optional: the defaults stand)
    // A FRONT COMING IN (#377): an eased state's weather over the grid (optional: the defaults stand)
    lua_getfield(L, root, "front");
    if (lua_istable(L, -1)) {
        const int fr = lua_gettop(L);
        book.front.seconds = static_cast<float>(numField(L, fr, "seconds", book.front.seconds));
        book.front.edgeM = static_cast<float>(numField(L, fr, "edge_m", book.front.edgeM));
        if (!(book.front.seconds > 0.0f) || !(book.front.edgeM > 0.0f)) return fail("front: seconds and edge_m above 0");
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "lightning");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        CloudBook::Lightning& g = book.lightning;
        g.nearM = static_cast<float>(numField(L, t, "near_m", g.nearM));
        g.farM = static_cast<float>(numField(L, t, "far_m", g.farM));
        g.cloudBaseM = static_cast<float>(numField(L, t, "cloud_base_m", g.cloudBaseM));
        g.flashS = static_cast<float>(numField(L, t, "flash_s", g.flashS));
        g.gapS = static_cast<float>(numField(L, t, "gap_s", g.gapS));
        g.candela = static_cast<float>(numField(L, t, "candela", g.candela));
        g.cloudGlow = static_cast<float>(numField(L, t, "cloud_glow", g.cloudGlow));
        g.rainGlow = static_cast<float>(numField(L, t, "rain_glow", g.rainGlow));
        float rs[2] = {static_cast<float>(g.restrikesMin), static_cast<float>(g.restrikesMax)};
        if (!numbers(L, t, "restrikes", rs, 2) || rs[0] < 0.0f || rs[1] < rs[0]) return fail("lightning.restrikes: { min, max }");
        g.restrikesMin = static_cast<int>(rs[0]);
        g.restrikesMax = static_cast<int>(rs[1]);
        lua_getfield(L, t, "bolt");
        if (lua_istable(L, -1)) {
            const int b = lua_gettop(L);
            g.segments = static_cast<int>(numField(L, b, "segments", g.segments));
            g.jag = static_cast<float>(numField(L, b, "jag", g.jag));
            g.branch = static_cast<float>(numField(L, b, "branch", g.branch));
            g.branchLength = static_cast<float>(numField(L, b, "branch_length", g.branchLength));
            g.widthM = static_cast<float>(numField(L, b, "width_m", g.widthM));
            g.glow = static_cast<float>(numField(L, b, "glow", g.glow));
            g.minPx = static_cast<float>(numField(L, b, "min_px", g.minPx));
            g.farGlow = static_cast<float>(numField(L, b, "far_glow", g.farGlow));
        }
        lua_pop(L, 1);
        if (!(g.nearM > 0.0f && g.farM > g.nearM) || !(g.cloudBaseM > 0.0f) || !(g.flashS > 0.0f) || g.gapS < 0.0f ||
            !(g.candela > 0.0f) || g.segments < 2 || g.segments > 200 || g.jag < 0.0f || g.branch < 0.0f || g.branch > 1.0f ||
            g.branchLength < 0.0f || g.branchLength > 1.0f || !(g.widthM > 0.0f) || g.glow < 0.0f || g.minPx < 0.0f ||
            !(g.farGlow >= 1.0f))
            return fail("lightning: 0 < near_m < far_m, cloud_base_m, flash_s, candela, width_m above 0; segments 2..200; "
                        "branch, branch_length 0..1; jag, gap_s, glow >= 0");
    }
    lua_pop(L, 1);
    book.loaded = true;
    out = std::move(book);
    return true;
}

void ensureCloudsLoaded() {
    static std::once_flag once;
    std::call_once(once, [] {
        const std::string code = loadScriptCode("clouds.lua", "");
        if (code.empty()) { LOG_WARN << "[clouds] no clouds.lua: one cumulus type stands"; return; }
        CloudBook book;
        std::string err;
        if (!loadCloudsSource(code, book, &err)) { LOG_WARN << "[clouds] " << err << " (one cumulus type stands)"; return; }
        setCloudBook(book);
        LOG_INFO << "[clouds] 4 types, a " << book.mapExtent / 1000.0f << " km map (clouds.lua)";
    });
}

}  // namespace engine
