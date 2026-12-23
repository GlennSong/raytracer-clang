#include "lua_state.h"

#include "../../check.h"

#include <mutex>
#include <unordered_map>

namespace engine {

namespace {

// Open only the pure standard libraries — the procgen sandbox (ADR-0023).
// Deliberately excludes io, os, package/require, and debug: no filesystem, no
// clock/ambient entropy, no native loading. base/table/string/math/utf8 are
// pure, so a script stays a deterministic (params, seed) -> content function.
void openSandboxLibs(lua_State* L) {
    static const luaL_Reg kLibs[] = {
        {LUA_GNAME, luaopen_base},
        {LUA_TABLIBNAME, luaopen_table},
        {LUA_STRLIBNAME, luaopen_string},
        {LUA_MATHLIBNAME, luaopen_math},
        {LUA_UTF8LIBNAME, luaopen_utf8},
        {nullptr, nullptr},
    };
    for (const luaL_Reg* lib = kLibs; lib->func != nullptr; ++lib) {
        luaL_requiref(L, lib->name, lib->func, 1);
        lua_pop(L, 1);  // requiref leaves the module on the stack
    }

    // `dofile` and `loadfile` are part of the BASE library, not io/package
    // (lbaselib.c `base_funcs`), so opening base alone hands a script two
    // functions that read an arbitrary path off disk. The sandbox comment above
    // has always claimed "no filesystem"; until this line it was not true, and
    // the sandbox test only ever checked io/os/require. Drop them explicitly.
    //
    // Scripts that need a shared module use `require`, which is NOT this: it is
    // a host-supplied C closure (script_modules.h) taking an identifier, never a
    // path, and resolving it in C++ against a fixed root.
    for (const char* fn : {"dofile", "loadfile"}) {
        lua_pushnil(L);
        lua_setglobal(L, fn);
    }
}

int appendBytes(lua_State*, const void* bytes, std::size_t n, void* into) {
    static_cast<std::string*>(into)->append(static_cast<const char*>(bytes), n);
    return 0;
}

}  // namespace

int loadScriptChunk(lua_State* L, const std::string& code, const std::string& chunkName) {
    static std::mutex mutex;
    static std::unordered_map<std::string, std::shared_ptr<const std::string>> compiled;   // by name and text
    constexpr std::size_t kKept = 512;   // (scripts are few; text made up per call must not pile up)
    const std::string key = chunkName + '\n' + code;
    std::shared_ptr<const std::string> kept;
    {
        const std::lock_guard<std::mutex> lock(mutex);
        const std::unordered_map<std::string, std::shared_ptr<const std::string>>::const_iterator it = compiled.find(key);
        if (it != compiled.end()) kept = it->second;
    }
    if (kept != nullptr) return luaL_loadbufferx(L, kept->data(), kept->size(), chunkName.c_str(), "b");
    const int status = luaL_loadbufferx(L, code.data(), code.size(), chunkName.c_str(), "t");
    if (status != LUA_OK) return status;
    std::shared_ptr<std::string> bytes = std::make_shared<std::string>();
    if (lua_dump(L, appendBytes, bytes.get(), 0) == 0) {   // (0: names and lines kept, for errors)
        const std::lock_guard<std::mutex> lock(mutex);
        if (compiled.size() >= kKept) compiled.clear();
        compiled[key] = bytes;
    }
    return LUA_OK;
}

ScriptVM::ScriptVM() : impl_(std::make_unique<Impl>()) {
    impl_->L = luaL_newstate();
    CHECK(impl_->L != nullptr);  // only fails on OOM
    openSandboxLibs(impl_->L);
}

ScriptVM::~ScriptVM() {
    if (impl_ && impl_->L) lua_close(impl_->L);
}

ScriptVM::ScriptVM(ScriptVM&&) noexcept = default;
ScriptVM& ScriptVM::operator=(ScriptVM&&) noexcept = default;

bool ScriptVM::doString(const std::string& code, std::string* error) {
    lua_State* L = impl_->L;
    if (luaL_loadstring(L, code.c_str()) != LUA_OK ||
        lua_pcall(L, 0, 0, 0) != LUA_OK) {
        if (error != nullptr) {
            const char* msg = lua_tostring(L, -1);
            *error = msg != nullptr ? msg : "unknown Lua error";
        }
        lua_pop(L, 1);  // error message
        return false;
    }
    return true;
}

void ScriptVM::setGlobalNumber(const std::string& name, double value) {
    lua_State* L = impl_->L;
    lua_pushnumber(L, value);
    lua_setglobal(L, name.c_str());
}

bool ScriptVM::getGlobalNumber(const std::string& name, double& out) const {
    lua_State* L = impl_->L;
    lua_getglobal(L, name.c_str());
    const bool ok = lua_isnumber(L, -1) != 0;
    if (ok) out = lua_tonumber(L, -1);
    lua_pop(L, 1);
    return ok;
}

bool ScriptVM::getGlobalBool(const std::string& name, bool& out) const {
    lua_State* L = impl_->L;
    lua_getglobal(L, name.c_str());
    const bool ok = lua_isboolean(L, -1);
    if (ok) out = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    return ok;
}

}  // namespace engine
