#include "gameplay_bindings.h"

#include "lua_state.h"
#include "lua_helpers.h"            // unpackEntity, checkVec3/pushVec3, optField
#include "lua_json.h"               // event fields as tables
#include "procgen_mesh.h"           // luaToMesh
#include "../audio/audio_engine.h"  // PlaySound (the sound.play cue)
#include "../event_bus.h"
#include "../control/control_commands.h"
#include "../world.h"
#include "../components.h"          // Transform, PrevTransform
#include "../model_motion.h"        // a model instance's moving nodes
#include "../input/input_map.h"
#include "../../renderer/renderer.h"  // CameraState, RenderMesh
#include "../../rt_math.h"
#include "../../log.h"

#include <cstdint>
#include <utility>

namespace engine {
namespace {

// Registry key under which the active GameplayContext pointer lives during a tick.
constexpr const char* kCtxKey = "engine.gameplay.ctx";

GameplayContext* gameplayCtx(lua_State* L) {
    lua_getfield(L, LUA_REGISTRYINDEX, kCtxKey);
    auto* g = static_cast<GameplayContext*>(lua_touserdata(L, -1));
    lua_pop(L, 1);
    return g;
}

// packEntity/unpackEntity, checkVec3/pushVec3, and optField come from
// lua_helpers.h — one definition shared by every binding surface.

Vec3 fieldVec3(lua_State* L, int idx, const char* key) {
    idx = lua_absindex(L, idx);
    lua_getfield(L, idx, key);
    Vec3 v = checkVec3(L, -1);
    lua_pop(L, 1);
    return v;
}

Vec3 optFieldVec3(lua_State* L, int idx, const char* key, Vec3 fallback) {
    idx = lua_absindex(L, idx);
    lua_getfield(L, idx, key);
    Vec3 v = lua_isnoneornil(L, -1) ? fallback : checkVec3(L, -1);
    lua_pop(L, 1);
    return v;
}

World* requireWorld(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->world == nullptr) {
        luaL_error(L, "no active world (gameplay call outside a tick)");
    }
    return g->world;
}

Transform* checkTransform(lua_State* L, int idx) {
    World* world = requireWorld(L);
    Entity e = unpackEntity(luaL_checkinteger(L, idx));
    Transform* t = world->get<Transform>(e);
    if (t == nullptr) luaL_error(L, "entity has no Transform (or is dead)");
    return t;
}

// --- log / entity.* ---

int l_log(lua_State* L) {
    LOG_INFO << "[script] " << luaL_checkstring(L, 1);
    return 0;
}

int l_entity_alive(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    bool alive = g != nullptr && g->world != nullptr &&
                 g->world->alive(unpackEntity(luaL_checkinteger(L, 1)));
    lua_pushboolean(L, alive);
    return 1;
}
int l_entity_get_position(lua_State* L) {
    pushVec3(L, checkTransform(L, 1)->position);
    return 1;
}
int l_entity_set_position(lua_State* L) {
    checkTransform(L, 1)->position = checkVec3(L, 2);
    return 0;
}
int l_entity_translate(lua_State* L) {
    Transform* t = checkTransform(L, 1);
    t->position = t->position + checkVec3(L, 2);
    return 0;
}
int l_entity_set_yaw(lua_State* L) {
    checkTransform(L, 1)->orientation =
        Quat::fromAxisAngle(Vec3(0, 1, 0), luaL_checknumber(L, 2));
    return 0;
}

// --- a model instance's moving nodes (#191 step 8; engine/model_motion.h) ---
// Lua speaks degrees for a turn and metres for a slide; the engine keeps radians.
Real modelUnit(lua_State* L, Entity e, const char* node) {
    const ModelInstance* mi = requireWorld(L)->get<ModelInstance>(e);
    if (mi == nullptr || mi->model == nullptr) luaL_error(L, "entity is not a model instance (a stamped prefab)");
    const ProcNode* joint = mi->model->jointAt(node);
    if (joint == nullptr) luaL_error(L, "the model has no moving node named '%s'", node);
    return joint->motion.kind == ProcMotion::Kind::Turn ? Real(3.14159265358979323846 / 180.0) : Real(1);
}
// entity.model_set(e, "boom", 40 [, speed]): head for 40 degrees (a slide: metres), `speed` degrees (metres) a
// second; no speed: be there at once. The model's limits stop it.
int l_entity_model_set(lua_State* L) {
    const Entity e = unpackEntity(luaL_checkinteger(L, 1));
    const char* node = luaL_checkstring(L, 2);
    const Real unit = modelUnit(L, e, node);
    const Real value = luaL_checknumber(L, 3) * unit;
    const Real speed = lua_isnoneornil(L, 4) ? Real(0) : luaL_checknumber(L, 4) * unit;
    std::string why;
    if (!setModelTarget(*requireWorld(L), e, node, value, speed, &why)) luaL_error(L, "%s", why.c_str());
    return 0;
}
// entity.model_get(e, "boom") -> where the node is now, in degrees (a slide: metres).
int l_entity_model_get(lua_State* L) {
    const Entity e = unpackEntity(luaL_checkinteger(L, 1));
    const char* node = luaL_checkstring(L, 2);
    const Real unit = modelUnit(L, e, node);
    lua_pushnumber(L, modelValue(*requireWorld(L), e, node) / unit);
    return 1;
}
// entity.model_marker(e, "hook") -> the marker's place in the world now, or nil when the model has none of that name.
int l_entity_model_marker(lua_State* L) {
    const Entity e = unpackEntity(luaL_checkinteger(L, 1));
    Vec3 position;
    Quat rotation;
    if (!modelMarkerWorld(*requireWorld(L), e, luaL_checkstring(L, 2), position, rotation)) { lua_pushnil(L); return 1; }
    pushVec3(L, position);
    return 1;
}

// Orientation that faces local +Z along `fwd` (object's barrel/forward), with +Y
// toward `up`. Degenerate (fwd parallel to up) falls back to a fixed right axis.
Quat orientationFacing(const Vec3& fwd, const Vec3& up) {
    Vec3 f = normalize(fwd);
    Vec3 r = cross(up, f);
    r = (r.length() < 1e-4) ? Vec3(1, 0, 0) : normalize(r);
    Vec3 u = cross(f, r);
    Mat4 m;                       // identity; fill the basis as columns
    m.m[0][0] = r.x; m.m[1][0] = r.y; m.m[2][0] = r.z;
    m.m[0][1] = u.x; m.m[1][1] = u.y; m.m[2][1] = u.z;
    m.m[0][2] = f.x; m.m[1][2] = f.y; m.m[2][2] = f.z;
    return Quat::fromRotationMatrix(m);
}
int l_entity_look_along(lua_State* L) {
    Transform* t = checkTransform(L, 1);
    Vec3 fwd = checkVec3(L, 2);
    Vec3 up = lua_isnoneornil(L, 3) ? Vec3(0, 1, 0) : checkVec3(L, 3);
    t->orientation = orientationFacing(fwd, up);
    return 0;
}
// Snap PrevTransform to the current Transform so a teleporting entity (e.g. a
// camera-following viewmodel) renders at its new pose without interpolation smear.
int l_entity_snap_prev(lua_State* L) {
    World* world = requireWorld(L);
    Entity e = unpackEntity(luaL_checkinteger(L, 1));
    Transform* t = world->get<Transform>(e);
    PrevTransform* p = world->get<PrevTransform>(e);
    if (t != nullptr && p != nullptr) p->value = *t;
    return 0;
}

// --- input.* ---

InputMap* requireInput(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->input == nullptr) luaL_error(L, "input unavailable");
    return g->input;
}
int l_input_pressed(lua_State* L) {
    lua_pushboolean(L, requireInput(L)->pressed(luaL_checkstring(L, 1)));
    return 1;
}
int l_input_held(lua_State* L) {
    lua_pushboolean(L, requireInput(L)->held(luaL_checkstring(L, 1)));
    return 1;
}
int l_input_axis(lua_State* L) {
    lua_pushnumber(L, requireInput(L)->axis(luaL_checkstring(L, 1)));
    return 1;
}

// --- camera.* (the active view; aim source for the gun) ---

const CameraState& requireCamera(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->camera == nullptr) luaL_error(L, "camera unavailable");
    return *g->camera;
}
int l_camera_eye(lua_State* L) {
    pushVec3(L, requireCamera(L).position);
    return 1;
}
int l_camera_forward(lua_State* L) {
    const CameraState& c = requireCamera(L);
    pushVec3(L, normalize(c.target - c.position));
    return 1;
}
int l_camera_right(lua_State* L) {
    const CameraState& c = requireCamera(L);
    Vec3 fwd = normalize(c.target - c.position);
    pushVec3(L, normalize(cross(fwd, c.up)));
    return 1;
}
int l_input_pointer_free(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    lua_pushboolean(L, g == nullptr || g->pointerFree);
    return 1;
}
int l_camera_hands_free(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    lua_pushboolean(L, g == nullptr || g->handsFree);
    return 1;
}
int l_camera_first_person(lua_State* L) {
    // True when the view is the player's own eyes (see GameplayContext) — the
    // gun viewmodel/fire gate. Without a context (headless), report first
    // person so existing script tests behave unchanged.
    GameplayContext* g = gameplayCtx(L);
    lua_pushboolean(L, g == nullptr || g->firstPersonView);
    return 1;
}

// --- spawn.* (deferred; applied by ScriptSystem after iteration) ---

int l_spawn_block(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->spawns == nullptr) {
        return luaL_error(L, "spawn unavailable outside a gameplay tick");
    }
    luaL_checktype(L, 1, LUA_TTABLE);
    SpawnCommand c;
    c.position = fieldVec3(L, 1, "position");
    c.velocity = fieldVec3(L, 1, "velocity");
    c.size = optField(L, 1, "size", c.size);
    c.restitution = optField(L, 1, "restitution", c.restitution);
    c.friction = optField(L, 1, "friction", c.friction);
    c.color = optFieldVec3(L, 1, "color", c.color);
    c.emission = optFieldVec3(L, 1, "emission", c.emission);
    lua_getfield(L, 1, "origin");
    if (lua_istable(L, -1)) {
        c.origin = fieldVec3(L, 1, "origin");
        c.hasOrigin = true;
    }
    lua_pop(L, 1);
    lua_getfield(L, 1, "ccd");
    c.ccd = lua_toboolean(L, -1);
    lua_pop(L, 1);
    g->spawns->push_back(c);
    return 0;
}

int l_spawn_model(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->spawns == nullptr) {
        return luaL_error(L, "spawn unavailable outside a gameplay tick");
    }
    luaL_checktype(L, 1, LUA_TTABLE);

    lua_getfield(L, 1, "mesh");
    std::shared_ptr<RenderMesh> mesh = luaToMesh(L, -1);
    lua_pop(L, 1);
    if (mesh == nullptr) {
        return luaL_error(L, "spawn.model: 'mesh' must be a procgen mesh");
    }

    SpawnCommand c;
    c.kind = SpawnKind::Model;
    c.mesh = std::move(mesh);
    c.position = optFieldVec3(L, 1, "position", Vec3(0, 0, 0));
    c.color = optFieldVec3(L, 1, "color", Vec3(1, 1, 1));
    c.emission = optFieldVec3(L, 1, "emission", Vec3(0, 0, 0));
    c.metallic = optField(L, 1, "metallic", 0.0);
    c.roughness = optField(L, 1, "roughness", 0.5);
    lua_getfield(L, 1, "script");
    if (lua_isstring(L, -1)) c.script = lua_tostring(L, -1);
    lua_pop(L, 1);

    g->spawns->push_back(std::move(c));
    return 0;
}

// --- physics.* ---

int l_physics_push(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr) return luaL_error(L, "physics unavailable outside a gameplay tick");
    luaL_checktype(L, 1, LUA_TTABLE);
    const Vec3 from = fieldVec3(L, 1, "from"), along = fieldVec3(L, 1, "along");
    const double reach = optField(L, 1, "reach", 0.0), across = optField(L, 1, "across", 0.1), impulse = optField(L, 1, "impulse", 0.0);
    const bool aims = along.lengthSquared() > 0 && reach > 0;
    lua_pushboolean(L, aims && g->push && g->push(from, normalize(along) * reach, across, impulse, optField(L, 1, "speed", 0.0)));
    return 1;
}

// --- sound.* (cues on the EventBus; AudioSystem plays them, ADR-0069/0071) ---

int l_sound_play(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->events == nullptr) {
        return luaL_error(L, "sound unavailable outside a gameplay tick");
    }
    luaL_checktype(L, 1, LUA_TTABLE);

    PlaySound cue;
    lua_getfield(L, 1, "clip");
    if (!lua_isstring(L, -1)) {
        return luaL_error(L, "sound.play: 'clip' (path or registered name) required");
    }
    cue.clip = lua_tostring(L, -1);
    lua_pop(L, 1);

    cue.volume = static_cast<float>(optField(L, 1, "volume", cue.volume));
    cue.pitch = static_cast<float>(optField(L, 1, "pitch", cue.pitch));
    cue.range = optField(L, 1, "range", cue.range);

    // A position makes the cue spatial; without one it plays flat (UI, the
    // player's own gun).
    lua_getfield(L, 1, "position");
    if (!lua_isnoneornil(L, -1)) {
        cue.position = checkVec3(L, -1);
        cue.spatial = true;
    }
    lua_pop(L, 1);

    lua_getfield(L, 1, "music");
    if (lua_toboolean(L, -1)) cue.bus = AudioBus::Music;
    lua_pop(L, 1);

    // Deferred like spawns: delivered at the frame's queued dispatch.
    g->events->enqueue(cue);
    return 0;
}

// --- control.* (the control channel's verbs, ADR-0253) ---

int l_control_command(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || !g->addCommand) return luaL_error(L, "control.command: no command table here");
    luaL_checktype(L, 1, LUA_TTABLE);
    const std::string name = strField(L, 1, "name");
    if (name.empty()) return luaL_error(L, "control.command: 'name' required");
    lua_getfield(L, 1, "run");
    if (!lua_isfunction(L, -1)) return luaL_error(L, "control.command: 'run' must be a function");
    const int fnRef = luaL_ref(L, LUA_REGISTRYINDEX);   // pops it; the host owns the ref from here
    const std::string usage = strField(L, 1, "usage");
    const std::string refused = g->addCommand(name, usage.empty() ? name : usage, strField(L, 1, "summary"), fnRef);
    if (!refused.empty()) {
        lua_pushnil(L);
        lua_pushstring(L, refused.c_str());
        return 2;
    }
    lua_pushboolean(L, 1);
    return 1;
}

int l_control_run(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->commands == nullptr) return luaL_error(L, "control.run: no command table here");
    const std::string reply = g->commands->run(parseControlCommand(luaL_checkstring(L, 1)));
    lua_pushstring(L, reply.c_str());
    return 1;
}

// --- events.* (named events on the bus, ADR-0253) ---

int l_events_publish(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || g->events == nullptr) return luaL_error(L, "events.publish: no event bus here");
    const std::string name = luaL_checkstring(L, 1);
    const std::string fields = lua_isnoneornil(L, 2) ? std::string("{}") : luaToJson(L, 2).dump();
    std::string error;
    if (!g->events->publishNamed(name, fields, /*queued=*/true, &error)) {
        lua_pushnil(L);
        lua_pushstring(L, error.c_str());
        return 2;
    }
    lua_pushboolean(L, 1);
    return 1;
}

int l_events_on(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || !g->subscribe) return luaL_error(L, "events.on: no event bus here");
    const std::string name = luaL_checkstring(L, 1);
    luaL_checktype(L, 2, LUA_TFUNCTION);
    lua_pushvalue(L, 2);
    const int fnRef = luaL_ref(L, LUA_REGISTRYINDEX);   // the host owns it from here
    std::string error;
    const uint64_t id = g->subscribe(name, fnRef, &error);
    if (id == 0) {
        lua_pushnil(L);
        lua_pushstring(L, error.c_str());
        return 2;
    }
    lua_pushinteger(L, static_cast<lua_Integer>(id));
    return 1;
}

int l_events_off(lua_State* L) {
    GameplayContext* g = gameplayCtx(L);
    if (g == nullptr || !g->unsubscribe) return luaL_error(L, "events.off: no event bus here");
    lua_pushboolean(L, g->unsubscribe(static_cast<uint64_t>(luaL_checkinteger(L, 1))));
    return 1;
}

}  // namespace

// game.hour() -> the hour of the game's day, 0 to 24 (the day and night cycle's; GameClock), or nil in a level that
// has no cycle. What a clock on a wall shows.
int l_game_hour(lua_State* L) {
    bool found = false;
    double hour = 0;
    requireWorld(L)->each<GameClock>([&](Entity, GameClock& c) { found = true; hour = c.hour; });
    if (!found) { lua_pushnil(L); return 1; }
    lua_pushnumber(L, hour);
    return 1;
}

void openGameplayLibrary(ScriptVM& vm) {
    lua_State* L = luaState(vm);

    static const luaL_Reg kGameFns[] = {
        {"hour", l_game_hour},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kGameFns);
    lua_setglobal(L, "game");

    lua_pushcfunction(L, l_log);
    lua_setglobal(L, "log");

    static const luaL_Reg kEntityFns[] = {
        {"alive", l_entity_alive},
        {"get_position", l_entity_get_position},
        {"set_position", l_entity_set_position},
        {"translate", l_entity_translate},
        {"set_yaw", l_entity_set_yaw},
        {"look_along", l_entity_look_along},
        {"snap_prev", l_entity_snap_prev},
        {"model_set", l_entity_model_set},
        {"model_get", l_entity_model_get},
        {"model_marker", l_entity_model_marker},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kEntityFns);
    lua_setglobal(L, "entity");

    static const luaL_Reg kInputFns[] = {
        {"pressed", l_input_pressed},
        {"held", l_input_held},
        {"axis", l_input_axis},
        {"pointer_free", l_input_pointer_free},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kInputFns);
    lua_setglobal(L, "input");

    static const luaL_Reg kCameraFns[] = {
        {"eye", l_camera_eye},
        {"forward", l_camera_forward},
        {"right", l_camera_right},
        {"first_person", l_camera_first_person},
        {"hands_free", l_camera_hands_free},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kCameraFns);
    lua_setglobal(L, "camera");

    static const luaL_Reg kSoundFns[] = {
        {"play", l_sound_play},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kSoundFns);
    lua_setglobal(L, "sound");

    static const luaL_Reg kSpawnFns[] = {
        {"block", l_spawn_block},
        {"model", l_spawn_model},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kSpawnFns);
    lua_setglobal(L, "spawn");

    static const luaL_Reg kPhysicsFns[] = {
        {"push", l_physics_push},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kPhysicsFns);
    lua_setglobal(L, "physics");

    static const luaL_Reg kControlFns[] = {
        {"command", l_control_command},
        {"run", l_control_run},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kControlFns);
    lua_setglobal(L, "control");

    static const luaL_Reg kEventFns[] = {
        {"publish", l_events_publish},
        {"on", l_events_on},
        {"off", l_events_off},
        {nullptr, nullptr},
    };
    luaL_newlib(L, kEventFns);
    lua_setglobal(L, "events");
}

void setGameplayContext(ScriptVM& vm, GameplayContext* ctx) {
    lua_State* L = luaState(vm);
    if (ctx != nullptr) {
        lua_pushlightuserdata(L, ctx);
    } else {
        lua_pushnil(L);
    }
    lua_setfield(L, LUA_REGISTRYINDEX, kCtxKey);
}

GameplayContext* gameplayContext(ScriptVM& vm) {
    return gameplayCtx(luaState(vm));
}

}  // namespace engine
