#include "lights_lua.h"
#include "lua_state.h"     // the Lua C API (scripting-internal)
#include "lua_helpers.h"   // numField / strField / boolField
#include "script_vm.h"
#include "../script_assets.h"
#include "../../log.h"
#include <algorithm>
#include <mutex>

namespace engine {

namespace {

// a list of up to `n` numbers at t[key] into `v`; false when present but not a table of n numbers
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

// every string key of the table at `t`, sorted (Lua's own order is not stable)
std::vector<std::string> keysOf(lua_State* L, int t) {
    std::vector<std::string> keys;
    lua_pushnil(L);
    while (lua_next(L, t) != 0) {
        if (lua_type(L, -2) == LUA_TSTRING) keys.push_back(lua_tostring(L, -2));
        lua_pop(L, 1);
    }
    std::sort(keys.begin(), keys.end());
    return keys;
}

}  // namespace

bool loadLightsSource(const std::string& code, LightBook& out, std::string* err) {
    ScriptVM vm;
    lua_State* L = luaState(vm);
    auto fail = [&](const std::string& why) { if (err) *err = "lights.lua: " + why; return false; };
    if (luaL_loadstring(L, code.c_str()) != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK)
        return fail(lua_tostring(L, -1) ? lua_tostring(L, -1) : "did not run");
    if (!lua_istable(L, -1)) return fail("returns no table");
    const int root = lua_gettop(L);
    LightBook book;
    book.emissionScale = static_cast<float>(numField(L, root, "emission_scale", 1.0));
    book.cityGlowNits = static_cast<float>(numField(L, root, "city_glow_nits", 0.0));
    book.moonNits = static_cast<float>(numField(L, root, "moon_nits", 2500.0));
    lua_getfield(L, root, "moon");   // (the moon's look, ADR-0642)
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        LightBook::MoonLook& m = book.moon;
        m.radiusDeg = static_cast<float>(numField(L, t, "radius_deg", m.radiusDeg));
        m.haloDeg = static_cast<float>(numField(L, t, "halo_deg", m.haloDeg));
        m.halo = static_cast<float>(numField(L, t, "halo", m.halo));
        m.peakWhite = static_cast<float>(numField(L, t, "peak_white", m.peakWhite));
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "eye");   // (the eye at night, ADR-0643)
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        LightBook::Eye& e = book.eye;
        lua_getfield(L, t, "night_sun_deg");
        if (lua_istable(L, -1)) {
            lua_rawgeti(L, -1, 1); e.nightSunDeg = static_cast<float>(luaL_optnumber(L, -1, e.nightSunDeg)); lua_pop(L, 1);
            lua_rawgeti(L, -1, 2); e.daySunDeg = static_cast<float>(luaL_optnumber(L, -1, e.daySunDeg)); lua_pop(L, 1);
        }
        lua_pop(L, 1);
        e.nightKeyEv = static_cast<float>(numField(L, t, "night_key_ev", e.nightKeyEv));
        e.meterLow = static_cast<float>(numField(L, t, "meter_low", e.meterLow));
        e.meterHigh = static_cast<float>(numField(L, t, "meter_high", e.meterHigh));
        e.centreWeight = static_cast<float>(numField(L, t, "centre_weight", e.centreWeight));
        e.toBrightS = static_cast<float>(numField(L, t, "to_bright_s", e.toBrightS));
        e.toDarkS = static_cast<float>(numField(L, t, "to_dark_s", e.toDarkS));
        e.clampEv = static_cast<float>(numField(L, t, "clamp_ev", e.clampEv));
        e.anchorS = static_cast<float>(numField(L, t, "anchor_s", e.anchorS));
        e.resetEv = static_cast<float>(numField(L, t, "reset_ev", e.resetEv));
        e.resetBrightEv = static_cast<float>(numField(L, t, "reset_bright_ev", e.resetBrightEv));
        e.resetHoldS = static_cast<float>(numField(L, t, "reset_hold_s", e.resetHoldS));
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "raytrace");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        LightBook::RayTrace& r = book.raytrace;
        r.near = numField(L, t, "near", r.near);
        r.fade = numField(L, t, "fade", r.fade);
        r.maxRoughness = numField(L, t, "max_roughness", r.maxRoughness);
        r.memoryShare = numField(L, t, "memory_share", r.memoryShare);
        r.glassNear = numField(L, t, "glass_near", r.glassNear);
        r.glassFade = numField(L, t, "glass_fade", r.glassFade);
        r.lamps = static_cast<int>(numField(L, t, "lamps", r.lamps));
        r.lampShare = numField(L, t, "lamp_share", r.lampShare);
        lua_getfield(L, t, "hits");
        if (lua_istable(L, -1)) {
            r.hits.clear();
            const int h = lua_gettop(L);
            for (int i = 1; ; ++i) {
                lua_rawgeti(L, h, i);
                if (!lua_isstring(L, -1)) { lua_pop(L, 1); break; }
                r.hits.push_back(lua_tostring(L, -1));
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
        if (r.near <= 0 || r.fade < 0 || r.fade > r.near || r.maxRoughness < 0 || r.maxRoughness > 1 || r.memoryShare < 0 ||
            r.memoryShare > 0.5 || r.glassNear < 0 || r.glassNear > r.near || r.glassFade < 0 || r.glassFade > r.glassNear ||
            r.lamps < 0 || r.lamps > 4 || r.lampShare < 0 || r.lampShare > 1)
            return fail("raytrace: near > 0, 0 <= fade <= near, max_roughness in 0..1, memory_share in 0..0.5, "
                        "0 <= glass_near <= near, 0 <= glass_fade <= glass_near, lamps in 0..4, lamp_share in 0..1");
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "probes");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        ProbeRules& r = book.probes;
        r.spacing = numField(L, t, "spacing", r.spacing);
        r.height = numField(L, t, "height", r.height);
        r.side = numField(L, t, "side", r.side);
        r.below = numField(L, t, "below", r.below);
        r.above = numField(L, t, "above", r.above);
        r.merge = numField(L, t, "merge", r.merge);
        r.hysteresis = numField(L, t, "hysteresis", r.hysteresis);
        r.indoorSpacing = numField(L, t, "indoor_spacing", r.indoorSpacing);
        r.indoorHeight = numField(L, t, "indoor_height", r.indoorHeight);
        if (r.spacing < 5 || r.merge < 1 || r.side < 0 || r.below < 0 || r.above <= 0 || r.hysteresis < 0)
            return fail("probes: spacing >= 5, merge >= 1, side/below/hysteresis >= 0, above > 0");
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "room_probes");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        RoomGridRules& r = book.roomProbes;
        r.spacing = numField(L, t, "spacing", r.spacing);
        r.inset = numField(L, t, "inset", r.inset);
        r.ramp = numField(L, t, "ramp", r.ramp);
        if (r.spacing < 0.5 || r.inset < 0.05 || r.inset > 1.0 || r.ramp < 0.0 || r.ramp > 10.0)
            return fail("room_probes: spacing >= 0.5, inset in 0.05..1, ramp in 0..10");
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "pools");
    if (lua_istable(L, -1)) {
        const int pt = lua_gettop(L);
        for (const std::string& name : keysOf(L, pt)) {
            lua_getfield(L, pt, name.c_str());
            if (!lua_istable(L, -1)) return fail("pool `" + name + "` is not a table");
            const int p = lua_gettop(L);
            LightPool pool;
            pool.name = name;
            pool.count = static_cast<int>(numField(L, p, "count", 0));
            pool.within = static_cast<float>(numField(L, p, "within", 0));
            pool.fade = boolField(L, p, "fade", false);
            pool.groups = boolField(L, p, "groups", false);
            lua_getfield(L, p, "many");
            if (lua_istable(L, -1)) {
                const int m = lua_gettop(L);
                pool.hasMany = true;
                pool.manyCount = static_cast<int>(numField(L, m, "count", pool.count));
                pool.manyWithin = static_cast<float>(numField(L, m, "within", pool.within));
                pool.manyFade = boolField(L, m, "fade", pool.fade);
            }
            lua_pop(L, 1);
            if (pool.count < 0 || pool.within < 0 || pool.manyCount < 0 || pool.manyWithin < 0)
                return fail("pool `" + name + "`: count and within are >= 0");
            book.pools.push_back(pool);
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "glows");
    if (lua_istable(L, -1)) {
        const int gt = lua_gettop(L);
        for (const std::string& name : keysOf(L, gt)) {
            lua_getfield(L, gt, name.c_str());
            if (!lua_istable(L, -1)) return fail("glow `" + name + "` is not a table");
            LightBook::Glow g;
            g.name = name;
            g.nits = static_cast<float>(numField(L, lua_gettop(L), "nits", 0.0));
            if (g.nits < 0.0f) return fail("glow `" + name + "`: nits >= 0");
            book.glows.push_back(g);
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "kinds");
    if (!lua_istable(L, -1)) return fail("no `kinds` table");
    const int kt = lua_gettop(L);
    for (const std::string& name : keysOf(L, kt)) {
        lua_getfield(L, kt, name.c_str());
        if (!lua_istable(L, -1)) return fail("kind `" + name + "` is not a table");
        const int t = lua_gettop(L);
        LightKind k;
        k.name = name;
        const std::string type = strField(L, t, "type");
        if (type != "point" && type != "spot") return fail("kind `" + name + "`: type is point or spot");
        k.spot = type == "spot";
        float c[3] = {1, 1, 1}, o[3] = {0, 0, 0}, cone[2] = {k.inner, k.outer};
        if (!numbers(L, t, "color", c, 3)) return fail("kind `" + name + "`: color is { r, g, b }");
        if (!numbers(L, t, "offset", o, 3)) return fail("kind `" + name + "`: offset is { x, y, z }");
        if (!numbers(L, t, "cone", cone, 2)) return fail("kind `" + name + "`: cone is { inner, outer }");
        k.color = Vec3(c[0], c[1], c[2]);
        k.offset = Vec3(o[0], o[1], o[2]);
        k.inner = cone[0];
        k.outer = cone[1];
        k.intensity = static_cast<float>(numField(L, t, "intensity", 1.0));
        k.candela = static_cast<float>(numField(L, t, "candela", 0.0));
        k.range = static_cast<float>(numField(L, t, "range", 25.0));
        k.dusk = boolField(L, t, "dusk", false);
        k.fitting = strField(L, t, "fitting");
        k.shadow = boolField(L, t, "shadow", false);
        k.size = static_cast<float>(numField(L, t, "size", k.size));
        for (const LightKind& o : book.kinds)
            if (!k.fitting.empty() && o.fitting == k.fitting)
                return fail("kind `" + name + "`: the fitting `" + k.fitting + "` is already `" + o.name + "`'s");
        const std::string pool = strField(L, t, "pool");
        if (!pool.empty()) {
            k.pool = book.pool(pool);
            if (k.pool < 0) return fail("kind `" + name + "`: no pool `" + pool + "`");
        }
        if (k.range <= 0 || k.intensity < 0) return fail("kind `" + name + "`: range > 0, intensity >= 0");
        if (k.size <= 0 || k.size > 2) return fail("kind `" + name + "`: size in (0, 2] m");
        if (k.spot && !(k.inner > 0 && k.inner < k.outer)) return fail("kind `" + name + "`: cone needs 0 < inner < outer");
        book.kinds.push_back(k);
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    if (book.kinds.empty()) return fail("no kinds");
    out = std::move(book);
    return true;
}

void ensureLightsLoaded() {
    static std::once_flag once;
    std::call_once(once, [] {
        const std::string code = loadScriptCode("lights.lua", "");
        if (code.empty()) { LOG_WARN << "[lights] no lights.lua: one plain white light kind stands"; return; }
        LightBook book;
        std::string err;
        if (!loadLightsSource(code, book, &err)) { LOG_WARN << "[lights] " << err << " (one plain white light kind stands)"; return; }
        setLightBook(book);
        LOG_INFO << "[lights] " << book.kinds.size() << " kinds, " << book.pools.size() << " pools (lights.lua)";
    });
}

}  // namespace engine
