#include "rig_roles.h"

#include "../../log.h"
#include "../script_assets.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/lua_state.h"
#include "../scripting/script_vm.h"
#endif

#include <algorithm>

namespace engine {
namespace anim {

int RigTable::roleIndex(const std::string& role) const {
    for (size_t i = 0; i < roles.size(); i++)
        if (roles[i].name == role) return static_cast<int>(i);
    return -1;
}

RigTable parseRigTable(const std::string& source, const std::string& kind, std::string* error) {
    RigTable out;
#ifdef RT_ENABLE_SCRIPTING
    // rigs.lua is a module (`return rigs`): run the chunk and keep what it returns.
    ScriptVM vm;
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    if (luaL_loadbuffer(L, source.data(), source.size(), "rigs.lua") != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK) {
        if (error) *error = lua_isstring(L, -1) ? lua_tostring(L, -1) : "rigs.lua did not run";
        lua_settop(L, base);
        return {};
    }
    if (!lua_istable(L, -1)) {
        if (error) *error = "rigs.lua returns no table";
        lua_settop(L, base);
        return {};
    }
    // kinds[kind] = { { name = "hips", need = true }, { name = "spine", parent = "hips", ... }, ... }
    lua_getfield(L, -1, "kinds");
    if (lua_istable(L, -1)) {
        lua_getfield(L, -1, kind.c_str());
        if (lua_istable(L, -1)) {
            const lua_Integer n = static_cast<lua_Integer>(lua_rawlen(L, -1));
            for (lua_Integer i = 1; i <= n; i++) {
                lua_rawgeti(L, -1, i);
                if (lua_istable(L, -1)) {
                    RigTable::Role role;
                    lua_getfield(L, -1, "name");
                    if (lua_type(L, -1) == LUA_TSTRING) role.name = lua_tostring(L, -1);
                    lua_pop(L, 1);
                    lua_getfield(L, -1, "set");
                    if (lua_type(L, -1) == LUA_TSTRING) role.set = lua_tostring(L, -1);
                    lua_pop(L, 1);
                    lua_getfield(L, -1, "need");
                    role.need = lua_toboolean(L, -1);
                    lua_pop(L, 1);
                    lua_getfield(L, -1, "parent");   // (parents come first)
                    if (lua_type(L, -1) == LUA_TSTRING) role.parent = out.roleIndex(lua_tostring(L, -1));
                    lua_pop(L, 1);
                    if (!role.name.empty()) out.roles.push_back(role);
                }
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    // sources[kind] = { family = { prefix = "...", joint = "its name", ... } }
    lua_getfield(L, -1, "sources");
    if (lua_istable(L, -1)) {
        lua_getfield(L, -1, kind.c_str());
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                    RigTable::Family family;
                    lua_pushnil(L);
                    while (lua_next(L, -2)) {
                        if (lua_type(L, -2) == LUA_TSTRING && lua_type(L, -1) == LUA_TSTRING) {
                            const std::string key = lua_tostring(L, -2);
                            if (key == "prefix") family.prefix = lua_tostring(L, -1);
                            else family.names[key] = lua_tostring(L, -1);
                        }
                        lua_pop(L, 1);
                    }
                    out.families[lua_tostring(L, -2)] = std::move(family);
                }
                lua_pop(L, 1);
            }
        }
    }
    lua_settop(L, base + 1);
    // (fields of the table on top of the stack)
    const auto text = [&](const char* field) {
        lua_getfield(L, -1, field);
        const std::string s = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "";
        lua_pop(L, 1);
        return s;
    };
    const auto number = [&](const char* field) {
        lua_getfield(L, -1, field);
        const Real n = static_cast<Real>(lua_tonumber(L, -1));
        lua_pop(L, 1);
        return n;
    };
    const auto names = [&] {   // (the table itself, a list)
        std::vector<std::string> list;
        const lua_Integer n = static_cast<lua_Integer>(lua_rawlen(L, -1));
        for (lua_Integer i = 1; i <= n; i++) {
            lua_rawgeti(L, -1, i);
            if (lua_type(L, -1) == LUA_TSTRING) list.push_back(lua_tostring(L, -1));
            lua_pop(L, 1);
        }
        return list;
    };
    // fits[kind] = { line_up = { role = the role it points at }, sizes = { set = { role, role, ... } },
    //                skin = { { of = { role, ... }, from =, to =, begins =, ends = }, ... } }
    lua_getfield(L, -1, "fits");
    if (lua_istable(L, -1)) lua_getfield(L, -1, kind.c_str());
    if (lua_istable(L, -1)) {
        lua_getfield(L, -1, "line_up");
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_type(L, -1) == LUA_TSTRING) out.lineUp[lua_tostring(L, -2)] = lua_tostring(L, -1);
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
        lua_getfield(L, -1, "sizes");
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) out.sizes[lua_tostring(L, -2)] = names();
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
        lua_getfield(L, -1, "skin");
        const lua_Integer n = lua_istable(L, -1) ? static_cast<lua_Integer>(lua_rawlen(L, -1)) : 0;
        for (lua_Integer i = 1; i <= n; i++) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) {
                RigTable::Roll roll{{}, text("from"), text("to"), number("begins"), number("ends")};
                lua_getfield(L, -1, "of");
                if (lua_istable(L, -1)) roll.of = names();
                lua_pop(L, 1);
                if (roll.ends > roll.begins) out.skin.push_back(roll);
            }
            lua_pop(L, 1);
        }
    }
    lua_settop(L, base + 1);
    // limbs[kind] = { { upper =, lower =, ["end"] =, least =, most =, leg = }, ..., stance = { ankle =, ... } }
    lua_getfield(L, -1, "limbs");
    if (lua_istable(L, -1)) lua_getfield(L, -1, kind.c_str());
    if (lua_istable(L, -1)) {
        const lua_Integer n = static_cast<lua_Integer>(lua_rawlen(L, -1));
        for (lua_Integer i = 1; i <= n; i++) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) {
                RigTable::LimbRule limb{text("upper"), text("lower"), text("end"), number("least"), number("most"), false};
                lua_getfield(L, -1, "leg");
                limb.leg = lua_toboolean(L, -1);
                lua_pop(L, 1);
                out.limbs.push_back(limb);
            }
            lua_pop(L, 1);
        }
        lua_getfield(L, -1, "stance");
        if (lua_istable(L, -1))
            out.stance = {number("ankle"), number("drop"), number("step"), number("lifted"), number("settle"), number("hold"), number("touches"), number("leans")};
    }
    lua_settop(L, base + 1);
    // solids[kind] = { build =, pieces = { { joint = role, weight =, middle = { x, y, z }, ahead =, ... }, ... } }
    lua_getfield(L, -1, "solids");
    if (lua_istable(L, -1)) lua_getfield(L, -1, kind.c_str());
    if (lua_istable(L, -1)) {
        out.build = number("build");
        lua_getfield(L, -1, "muscles");
        if (lua_istable(L, -1)) {
            out.muscles = {number("quick"), number("legs"), number("upright"), number("rights"), number("grips"), number("late"), number("reach"), number("back"), {}, {}, {}};
            lua_getfield(L, -1, "bumped");
            if (lua_istable(L, -1)) out.muscles.bumped = {number("share"), number("least"), number("again")};
            lua_pop(L, 1);
            lua_getfield(L, -1, "step");
            if (lua_istable(L, -1)) out.muscles.step = {number("from"), number("most"), number("over"), number("lift"), number("round"), number("opens")};
            lua_pop(L, 1);
            lua_getfield(L, -1, "shaken");
            if (lua_istable(L, -1)) out.muscles.shaken = {number("off"), number("quick"), number("settle")};
            lua_pop(L, 1);
        }
        lua_pop(L, 1);
        lua_getfield(L, -1, "pieces");
        const lua_Integer n = lua_istable(L, -1) ? static_cast<lua_Integer>(lua_rawlen(L, -1)) : 0;
        for (lua_Integer i = 1; i <= n; i++) {
            lua_rawgeti(L, -1, i);
            if (lua_istable(L, -1)) {
                RigTable::Piece piece;
                piece.joint = text("joint");
                lua_getfield(L, -1, "middle");
                for (int k = 0; k < 3 && lua_istable(L, -1); ++k) {
                    lua_rawgeti(L, -1, k + 1);
                    (k == 0 ? piece.middle.x : k == 1 ? piece.middle.y : piece.middle.z) = static_cast<Real>(lua_tonumber(L, -1));
                    lua_pop(L, 1);
                }
                lua_pop(L, 1);
                lua_getfield(L, -1, "bare");
                piece.bare = lua_toboolean(L, -1);
                lua_pop(L, 1);
                piece.weight = number("weight");
                piece.ahead = number("ahead");
                piece.aside = number("aside");
                piece.round = number("round");
                piece.stiff = number("stiff");
                piece.strong = number("strong");
                if (!piece.joint.empty()) out.pieces.push_back(std::move(piece));
            }
            lua_pop(L, 1);
        }
    }
    lua_settop(L, base);
    if (out.roles.empty() && error) *error = "rigs.kinds." + kind + " lists no joints";
#else
    (void)source;
    (void)kind;
    if (error) *error = "built without Lua";
#endif
    return out;
}

const RigTable& humanoidRig() {
    static const RigTable table = [] {
        const std::string code = loadScriptCode("rigs.lua", "");
        if (code.empty()) {
            LOG_WARN << "[rigs] no rigs.lua: no character can be mapped onto the humanoid";
            return RigTable{};
        }
        std::string err;
        RigTable t = parseRigTable(code, "humanoid", &err);
        if (!t.valid()) LOG_WARN << "[rigs] rigs.lua: " << err;
        else LOG_INFO << "[rigs] humanoid: " << t.roles.size() << " joints, " << t.families.size() << " source families";
        return t;
    }();
    return table;
}

int RoleMap::joint(const RigTable& table, const std::string& role) const {
    const int r = table.roleIndex(role);
    return r < 0 || r >= static_cast<int>(joints.size()) ? -1 : joints[r];
}

RoleMap mapRoles(const RigTable& table, const Skeleton& skeleton, const std::string& family) {
    RoleMap out;
    std::map<std::string, RigTable::Family>::const_iterator fam = table.families.find(family);
    if (fam == table.families.end()) {
        out.missing.push_back("(no rig family '" + family + "' in rigs.lua)");
        return out;
    }
    const RigTable::Family& f = fam->second;
    out.joints.assign(table.roles.size(), -1);
    for (size_t i = 0; i < table.roles.size(); i++) {
        const std::string& role = table.roles[i].name;
        std::string name = role;
        if (!f.names.empty()) {
            std::map<std::string, std::string>::const_iterator it = f.names.find(role);
            name = it == f.names.end() ? std::string() : it->second;
        }
        if (!name.empty()) out.joints[i] = skeleton.find(f.prefix + name);
        if (out.joints[i] < 0 && table.roles[i].need) out.missing.push_back(role);
    }
    return out;
}

int BoneSets::find(const std::string& name) const {
    const std::vector<std::string>::const_iterator it = std::find(names.begin(), names.end(), name);
    return it == names.end() ? -1 : static_cast<int>(it - names.begin());
}

int BoneSets::count(int set) const { return static_cast<int>(std::count(of.begin(), of.end(), set)); }

BoneSets sortBones(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::string& family,
                   const std::map<std::string, std::vector<std::string>>& own) {
    BoneSets out;
    out.of.assign(static_cast<size_t>(skeleton.jointCount()), -1);
    const auto place = [&](const std::string& name) {
        const int known = out.find(name);
        if (known >= 0) return known;
        out.names.push_back(name);
        return static_cast<int>(out.names.size()) - 1;
    };
    for (size_t i = 0; i < table.roles.size() && i < roles.joints.size(); i++)
        if (roles.joints[i] >= 0 && !table.roles[i].set.empty()) out.of[roles.joints[i]] = place(table.roles[i].set);

    const std::map<std::string, RigTable::Family>::const_iterator fam = table.families.find(family);
    const std::string prefix = fam == table.families.end() ? std::string() : fam->second.prefix;
    for (const std::pair<const std::string, std::vector<std::string>>& set : own) {
        int claimed = 0;
        for (int j = 0; j < skeleton.jointCount(); j++) {
            const std::string& name = skeleton.joint(j).name;
            const bool begins = std::any_of(set.second.begin(), set.second.end(), [&](const std::string& start) {
                return !start.empty() && name.compare(0, prefix.size() + start.size(), prefix + start) == 0;
            });
            if (!begins || out.of[j] >= 0) continue;
            out.of[j] = place(set.first);
            claimed++;
        }
        if (claimed == 0) LOG_WARN << "[rigs] no bone is in the set '" << set.first << "'";
    }

    for (int j = 0; j < skeleton.jointCount(); j++) {   // (parents come first, so theirs is settled)
        if (out.of[j] >= 0) continue;
        const int parent = skeleton.joint(j).parent;
        out.of[j] = parent >= 0 ? out.of[parent] : place(table.roles.empty() ? std::string() : table.roles.front().set);
    }
    return out;
}

}  // namespace anim
}  // namespace engine
