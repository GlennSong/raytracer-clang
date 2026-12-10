#include "wetness_lua.h"
#include "lua_state.h"     // the Lua C API (scripting-internal)
#include "lua_helpers.h"   // numField
#include "script_vm.h"
#include "../script_assets.h"
#include "../../log.h"
#include <mutex>

namespace engine {

bool loadWetnessSource(const std::string& code, WetBook& out, std::string* err) {
    ScriptVM vm;
    lua_State* L = luaState(vm);
    auto fail = [&](const std::string& why) { if (err) *err = "wetness.lua: " + why; return false; };
    if (luaL_loadstring(L, code.c_str()) != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK)
        return fail(lua_tostring(L, -1) ? lua_tostring(L, -1) : "did not run");
    if (!lua_istable(L, -1)) return fail("returns no table");
    const int root = lua_gettop(L);
    WetBook book;
    WetDrying& d = book.drying;
    d.soakMm = static_cast<float>(numField(L, root, "soak_mm", d.soakMm));
    if (!(d.soakMm > 0.0f)) return fail("soak_mm: above 0");
    lua_getfield(L, root, "dry");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        d.baseMmH = static_cast<float>(numField(L, t, "base_mm_h", d.baseMmH));
        d.windPerMs = static_cast<float>(numField(L, t, "wind_per_ms", d.windPerMs));
        d.sun = static_cast<float>(numField(L, t, "sun", d.sun));
        d.doublePerC = static_cast<float>(numField(L, t, "double_per_c", d.doublePerC));
    }
    lua_pop(L, 1);
    if (d.baseMmH < 0.0f || d.windPerMs < 0.0f || d.sun < 0.0f || !(d.doublePerC > 0.0f))
        return fail("dry: base_mm_h, wind_per_ms, sun >= 0, double_per_c above 0");
    Renderer::WetLook& w = book.look;
    lua_getfield(L, root, "look");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        w.darken = static_cast<float>(numField(L, t, "darken", w.darken));
        w.soakedAt = static_cast<float>(numField(L, t, "soaked_at", w.soakedAt));
        w.filmFrom = static_cast<float>(numField(L, t, "film_from", w.filmFrom));
        w.filmRoughness = static_cast<float>(numField(L, t, "film_roughness", w.filmRoughness));
        w.wallFilm = static_cast<float>(numField(L, t, "wall_film", w.wallFilm));
        w.porousSmooth = static_cast<float>(numField(L, t, "porous_smooth", w.porousSmooth));
        w.porousFilmRoughness = static_cast<float>(numField(L, t, "porous_film_roughness", w.porousFilmRoughness));
        w.porousRelief = static_cast<float>(numField(L, t, "porous_relief", w.porousRelief));
    }
    lua_pop(L, 1);
    auto unit = [](float v) { return v >= 0.0f && v <= 1.0f; };
    if (!unit(w.darken) || !(w.soakedAt > 0.0f && w.soakedAt <= 1.0f) || !(w.filmFrom >= 0.0f && w.filmFrom < 1.0f) ||
        !(w.filmRoughness >= 0.02f && w.filmRoughness <= 1.0f) || !unit(w.wallFilm) || !unit(w.porousSmooth) ||
        !(w.porousFilmRoughness >= 0.02f && w.porousFilmRoughness <= 1.0f) || !unit(w.porousRelief))
        return fail("look: darken, wall_film, porous_smooth, porous_relief 0..1; soaked_at 0..1 above 0; film_from "
                    "0..1 below 1; film_roughness, porous_film_roughness 0.02..1");
    // by surface name: every surface the levels name (renderer.h surfaceFromName); "terrain" is the natural ground,
    // the plain surface and its layers both
    lua_getfield(L, root, "porosity");
    if (!lua_istable(L, -1)) return fail("porosity: a table by surface name");
    const int por = lua_gettop(L);
    lua_pushnil(L);
    while (lua_next(L, por) != 0) {
        if (lua_type(L, -2) != LUA_TSTRING || !lua_isnumber(L, -1)) return fail("porosity: name = number");
        const std::string name = lua_tostring(L, -2);
        const float v = static_cast<float>(lua_tonumber(L, -1));
        lua_pop(L, 1);
        if (!unit(v)) return fail("porosity." + name + ": 0..1");
        const RenderMaterial::Surface s = surfaceFromName(name);
        if (s == RenderMaterial::Surface::None) return fail("porosity." + name + ": no such surface");
        const uint32_t id = static_cast<uint32_t>(s);
        if (id >= 24u) return fail("porosity." + name + ": surface id past the table");
        w.porosity[id] = v;
        if (s == RenderMaterial::Surface::TerrainGround) w.porosity[static_cast<uint32_t>(RenderMaterial::Surface::TerrainLayers)] = v;
    }
    lua_pop(L, 1);
    // the film's share by surface name, and for grass and foliage (absent: 1, the whole film)
    lua_getfield(L, root, "film");
    if (lua_istable(L, -1)) {
        const int fil = lua_gettop(L);
        lua_pushnil(L);
        while (lua_next(L, fil) != 0) {
            if (lua_type(L, -2) != LUA_TSTRING || !lua_isnumber(L, -1)) return fail("film: name = number");
            const std::string name = lua_tostring(L, -2);
            const float v = static_cast<float>(lua_tonumber(L, -1));
            lua_pop(L, 1);
            if (!unit(v)) return fail("film." + name + ": 0..1");
            if (name == "grass") { w.filmGrass = v; continue; }
            if (name == "foliage") { w.filmFoliage = v; continue; }
            const RenderMaterial::Surface s = surfaceFromName(name);
            if (s == RenderMaterial::Surface::None) return fail("film." + name + ": no such surface (or grass, foliage)");
            if (static_cast<uint32_t>(s) >= 24u) return fail("film." + name + ": surface id past the table");
            w.film[static_cast<uint32_t>(s)] = v;
            if (s == RenderMaterial::Surface::TerrainGround) w.film[static_cast<uint32_t>(RenderMaterial::Surface::TerrainLayers)] = v;
        }
    }
    lua_pop(L, 1);
    // people (ADR-0616)
    lua_getfield(L, root, "people");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        book.personSoakMm = static_cast<float>(numField(L, t, "soak_mm", book.personSoakMm));
        book.personDryIndoorsH = static_cast<float>(numField(L, t, "dry_indoors_h", book.personDryIndoorsH));
        book.personDryOutdoorsH = static_cast<float>(numField(L, t, "dry_outdoors_h", book.personDryOutdoorsH));
        book.look.clothes = static_cast<float>(numField(L, t, "clothes", book.look.clothes));
        book.look.clothesFilmRoughness = static_cast<float>(numField(L, t, "film_roughness", book.look.clothesFilmRoughness));
        if (book.look.clothes < 0.0f || book.look.clothes > 1.0f || !(book.look.clothesFilmRoughness >= 0.02f && book.look.clothesFilmRoughness <= 1.0f))
            return fail("people: clothes 0..1, film_roughness 0.02..1");
        if (!(book.personSoakMm > 0.0f) || !(book.personDryIndoorsH > 0.0f) || !(book.personDryOutdoorsH > 0.0f))
            return fail("people: soak_mm, dry_indoors_h, dry_outdoors_h above 0");
    }
    lua_pop(L, 1);
    // the puddles (ADR-0615)
    lua_getfield(L, root, "puddles");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        w.puddleStart = static_cast<float>(numField(L, t, "start", w.puddleStart));
        d.puddleFillMm = static_cast<float>(numField(L, t, "fill_mm", d.puddleFillMm));
        if (!(d.puddleFillMm > 0.0f)) return fail("puddles.fill_mm: above 0");
        w.puddleCover = static_cast<float>(numField(L, t, "cover", w.puddleCover));
        w.puddleDipM = static_cast<float>(numField(L, t, "dip_m", w.puddleDipM));
        w.puddleGutter = static_cast<float>(numField(L, t, "gutter", w.puddleGutter));
        w.puddleDarken = static_cast<float>(numField(L, t, "darken", w.puddleDarken));
        w.ripple = static_cast<float>(numField(L, t, "ripple", w.ripple));
        w.rippleM = static_cast<float>(numField(L, t, "ripple_m", w.rippleM));
        w.puddleReflect = static_cast<float>(numField(L, t, "reflect", w.puddleReflect));
        w.puddleEdge = static_cast<float>(numField(L, t, "edge", w.puddleEdge));
        w.puddleRim = static_cast<float>(numField(L, t, "rim", w.puddleRim));
        if (!(w.puddleStart >= 0.0f && w.puddleStart < 1.0f) || !unit(w.puddleCover) || !(w.puddleDipM > 0.0f) ||
            !unit(w.puddleGutter) || !unit(w.puddleDarken) || w.ripple < 0.0f || !(w.rippleM > 0.0f) ||
            !(w.puddleReflect >= 0.0f && w.puddleReflect <= 0.2f) || !(w.puddleEdge > 0.0f && w.puddleEdge <= 0.2f) ||
            !unit(w.puddleRim))
            return fail("puddles: start 0..1 below 1, cover/gutter/darken/rim 0..1, dip_m and ripple_m above 0, ripple "
                        ">= 0, reflect 0..0.2, edge above 0 to 0.2");
        lua_getfield(L, t, "by_surface");
        if (lua_istable(L, -1)) {
            const int bs = lua_gettop(L);
            lua_pushnil(L);
            while (lua_next(L, bs) != 0) {
                if (lua_type(L, -2) != LUA_TSTRING || !lua_isnumber(L, -1)) return fail("puddles.by_surface: name = number");
                const std::string name = lua_tostring(L, -2);
                const float v = static_cast<float>(lua_tonumber(L, -1));
                lua_pop(L, 1);
                const RenderMaterial::Surface s = surfaceFromName(name);
                if (!unit(v) || s == RenderMaterial::Surface::None)
                    return fail("puddles.by_surface." + name + ": a surface that exists, 0..1");
                if (static_cast<uint32_t>(s) >= 24u) return fail("puddles.by_surface." + name + ": surface id past the table");
                w.puddle[static_cast<uint32_t>(s)] = v;
            }
        }
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    lua_getfield(L, root, "classes");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        w.metal = static_cast<float>(numField(L, t, "metal", w.metal));
        w.glass = static_cast<float>(numField(L, t, "glass", w.glass));
        w.paint = static_cast<float>(numField(L, t, "paint", w.paint));
        w.foliage = static_cast<float>(numField(L, t, "foliage", w.foliage));
        w.grass = static_cast<float>(numField(L, t, "grass", w.grass));
    }
    lua_pop(L, 1);
    if (!unit(w.metal) || !unit(w.glass) || !unit(w.paint) || !unit(w.foliage) || !unit(w.grass))
        return fail("classes: 0..1");
    // THE RAIN AS SEEN (ADR-0633): the drops by mm an hour, and the wind's carry
    lua_getfield(L, root, "rain");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        RainLook& r = book.rain;
        r.carry = static_cast<float>(numField(L, t, "carry", r.carry));
        r.carryMaxMs = static_cast<float>(numField(L, t, "carry_max_ms", r.carryMaxMs));
        r.slantMax = static_cast<float>(numField(L, t, "slant_max", r.slantMax));
        r.endJitter = static_cast<float>(numField(L, t, "end_jitter", r.endJitter));
        r.hazePerKm = static_cast<float>(numField(L, t, "haze_per_km", r.hazePerKm));
        r.hazePower = static_cast<float>(numField(L, t, "haze_power", r.hazePower));
        r.onsetS = static_cast<float>(numField(L, t, "onset_s", r.onsetS));
        if (!(r.onsetS >= 0.0f)) return fail("rain.onset_s: >= 0");
        r.sunShowerMmH = static_cast<float>(numField(L, t, "sun_shower_mm_h", r.sunShowerMmH));
        r.heaviestMmH = static_cast<float>(numField(L, t, "heaviest_mm_h", r.heaviestMmH));
        r.hereRadiusM = static_cast<float>(numField(L, t, "here_radius_m", r.hereRadiusM));
        r.hereFadeS = static_cast<float>(numField(L, t, "here_fade_s", r.hereFadeS));
        r.dripsFadeS = static_cast<float>(numField(L, t, "drips_fade_s", r.dripsFadeS));
        lua_getfield(L, t, "splashes");
        if (lua_istable(L, -1)) {
            const int sp = lua_gettop(L);
            r.splashPerM2At10 = static_cast<float>(numField(L, sp, "per_m2_at_10", r.splashPerM2At10));
            r.splashPower = static_cast<float>(numField(L, sp, "power", r.splashPower));
            r.splashNearM = static_cast<float>(numField(L, sp, "near_m", r.splashNearM));
            r.splashRingM = static_cast<float>(numField(L, sp, "ring_m", r.splashRingM));
            r.splashSizeMost = static_cast<float>(numField(L, sp, "size_most", r.splashSizeMost));
            r.splashRaysPerFrame = static_cast<int>(numField(L, sp, "rays_per_frame", r.splashRaysPerFrame));
            r.splashRoofsPerFrame = static_cast<int>(numField(L, sp, "roofs_per_frame", r.splashRoofsPerFrame));
            r.splashRoofSize = static_cast<float>(numField(L, sp, "roof_size", r.splashRoofSize));
        }
        lua_pop(L, 1);
        if (!(r.splashPerM2At10 >= 0.0f) || !(r.splashNearM > 0.0f && r.splashRingM >= r.splashNearM) || r.splashRaysPerFrame < 0 ||
            r.splashRoofsPerFrame < 0 || !(r.splashSizeMost >= 0.6f) || !(r.splashRoofSize > 0.0f))
            return fail("rain.splashes: per_m2_at_10 >= 0, 0 < near_m <= ring_m, rays/roofs_per_frame >= 0, size_most >= 0.6");
        lua_getfield(L, t, "thick_cloud");
        if (lua_istable(L, -1)) {
            lua_rawgeti(L, -1, 1);
            lua_rawgeti(L, -2, 2);
            if (lua_isnumber(L, -2) && lua_isnumber(L, -1)) {
                r.thickFrom = static_cast<float>(lua_tonumber(L, -2));
                r.thickFull = static_cast<float>(lua_tonumber(L, -1));
            }
            lua_pop(L, 2);
        }
        lua_pop(L, 1);
        if (r.sunShowerMmH < 0.0f || !(r.heaviestMmH > r.sunShowerMmH) || !(r.thickFrom >= 0.0f && r.thickFull > r.thickFrom && r.thickFull <= 1.0f) ||
            !(r.hereRadiusM > 0.0f) || r.hereFadeS < 0.0f)
            return fail("rain: sun_shower_mm_h >= 0 < heaviest_mm_h, thick_cloud { from, full } within 0..1, from < full, "
                        "here_radius_m above 0, here_fade_s >= 0");
        if (r.hazePerKm < 0.0f || !(r.hazePower > 0.0f && r.hazePower <= 2.0f))
            return fail("rain: haze_per_km >= 0, haze_power 0..2");
        if (!unit(r.carry) || r.carryMaxMs < 0.0f || !(r.slantMax >= 0.0f && r.slantMax <= 3.0f) || !unit(r.endJitter))
            return fail("rain: carry, end_jitter 0..1, carry_max_ms >= 0, slant_max 0..3");
        lua_getfield(L, t, "drops");
        if (lua_istable(L, -1)) {
            const int dt = lua_gettop(L);
            r.drops.clear();
            const int n = static_cast<int>(lua_rawlen(L, dt));
            for (int i = 1; i <= n; ++i) {
                lua_rawgeti(L, dt, i);
                if (!lua_istable(L, -1)) return fail("rain.drops: a list of {mm_h = .., ...}");
                const int e = lua_gettop(L);
                RainDrops d;
                d.mmH = static_cast<float>(numField(L, e, "mm_h", -1.0));
                d.fallMs = static_cast<float>(numField(L, e, "fall_ms", d.fallMs));
                d.size = static_cast<float>(numField(L, e, "size", d.size));
                d.length = static_cast<float>(numField(L, e, "length", d.length));
                d.bright = static_cast<float>(numField(L, e, "bright", d.bright));
                d.density = static_cast<float>(numField(L, e, "density", d.density));
                d.aloft = static_cast<float>(numField(L, e, "aloft", d.aloft));
                lua_pop(L, 1);
                if (!(d.mmH >= 0.0f) || (!r.drops.empty() && d.mmH <= r.drops.back().mmH))
                    return fail("rain.drops: mm_h from 0, ascending");
                if (!(d.fallMs > 0.5f) || !(d.size > 0.0f) || !(d.length > 0.0f) || !(d.bright >= 0.0f && d.bright <= 2.0f) ||
                    !unit(d.density) || d.aloft < 0.0f)
                    return fail("rain.drops: fall_ms above 0.5, size and length above 0, bright 0..2, density 0..1, aloft >= 0");
                r.drops.push_back(d);
            }
        }
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    book.loaded = true;
    out = book;
    return true;
}

const WetBook& wetBook() {
    static WetBook book;
    static std::once_flag once;
    std::call_once(once, [] {
        const std::string code = loadScriptCode("wetness.lua", "");
        if (code.empty()) { LOG_WARN << "[wetness] no wetness.lua: the defaults stand"; return; }
        std::string err;
        if (!loadWetnessSource(code, book, &err)) { LOG_WARN << "[wetness] " << err << " (the defaults stand)"; return; }
        LOG_INFO << "[wetness] soaked at " << book.drying.soakMm << " mm (wetness.lua)";
    });
    return book;
}

}  // namespace engine
