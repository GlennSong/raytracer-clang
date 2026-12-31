#include "character_kit.h"

#include "../../log.h"
#include "fit.h"
#include "../asset_root.h"
#include "../mesh_builder.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/lua_state.h"
#include "../scripting/script_vm.h"
#endif

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>

namespace engine {
namespace anim {

namespace {

#ifdef RT_ENABLE_SCRIPTING
std::vector<std::string> stringList(lua_State* L, int idx) {
    std::vector<std::string> out;
    if (!lua_istable(L, idx)) return out;
    const lua_Integer n = static_cast<lua_Integer>(lua_rawlen(L, idx));
    for (lua_Integer i = 1; i <= n; i++) {
        lua_rawgeti(L, idx, i);
        if (lua_type(L, -1) == LUA_TSTRING) out.push_back(lua_tostring(L, -1));
        lua_pop(L, 1);
    }
    return out;
}

bool vec3At(lua_State* L, int idx, Vec3& out) {
    if (!lua_istable(L, idx)) return false;
    Real c[3];
    for (int k = 0; k < 3; k++) {
        lua_rawgeti(L, idx, k + 1);
        c[k] = static_cast<Real>(lua_tonumber(L, -1));
        lua_pop(L, 1);
    }
    out = Vec3(c[0], c[1], c[2]);
    return true;
}

// The numbers the table on top of the stack has; the others stay as they are
void numbersAt(lua_State* L, const std::vector<std::pair<const char*, Real*>>& numbers) {
    for (const std::pair<const char*, Real*>& number : numbers) {
        lua_getfield(L, -1, number.first);
        if (lua_isnumber(L, -1)) *number.second = static_cast<Real>(lua_tonumber(L, -1));
        lua_pop(L, 1);
    }
}

std::map<std::string, CharacterKit::Outfit> outfits(lua_State* L, int idx) {
    std::map<std::string, CharacterKit::Outfit> out;
    if (!lua_istable(L, idx)) return out;
    lua_pushnil(L);
    while (lua_next(L, idx < 0 ? idx - 1 : idx)) {
        if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
            CharacterKit::Outfit o;
            lua_getfield(L, -1, "colours");
            o.colours = stringList(L, -1);
            lua_pop(L, 1);
            lua_getfield(L, -1, "hides");
            o.hides = stringList(L, -1);
            lua_pop(L, 1);
            lua_getfield(L, -1, "pieces");
            o.pieces = stringList(L, -1);
            lua_pop(L, 1);
            out[lua_tostring(L, -2)] = std::move(o);
        }
        lua_pop(L, 1);
    }
    return out;
}

std::map<std::string, std::string> stringMap(lua_State* L, int idx) {
    std::map<std::string, std::string> out;
    if (!lua_istable(L, idx)) return out;
    lua_pushnil(L);
    while (lua_next(L, idx < 0 ? idx - 1 : idx)) {
        if (lua_type(L, -2) == LUA_TSTRING && lua_type(L, -1) == LUA_TSTRING)
            out[lua_tostring(L, -2)] = lua_tostring(L, -1);
        lua_pop(L, 1);
    }
    return out;
}

std::map<std::string, CharacterKit::ClipSource> clipSources(lua_State* L, int idx) {
    std::map<std::string, CharacterKit::ClipSource> out;
    if (!lua_istable(L, idx)) return out;
    lua_pushnil(L);
    while (lua_next(L, idx < 0 ? idx - 1 : idx)) {
        if (lua_type(L, -2) == LUA_TSTRING) {
            CharacterKit::ClipSource from;
            if (lua_type(L, -1) == LUA_TSTRING) from.animation = lua_tostring(L, -1);
            if (lua_istable(L, -1)) {
                lua_getfield(L, -1, "file");
                if (lua_type(L, -1) == LUA_TSTRING) from.file = lua_tostring(L, -1);
                lua_pop(L, 1);
                lua_getfield(L, -1, "clip");
                if (lua_type(L, -1) == LUA_TSTRING) from.animation = lua_tostring(L, -1);
                lua_pop(L, 1);
                lua_getfield(L, -1, "hold");
                if (lua_isnumber(L, -1)) from.hold = std::max(static_cast<Real>(lua_tonumber(L, -1)), Real(0));
                lua_pop(L, 1);
                lua_getfield(L, -1, "fade");
                if (lua_isnumber(L, -1)) from.fade = std::max(static_cast<Real>(lua_tonumber(L, -1)), Real(0));
                lua_pop(L, 1);
                lua_getfield(L, -1, "blinks");
                from.blinks = lua_toboolean(L, -1) != 0;
                lua_pop(L, 1);
            }
            out[lua_tostring(L, -2)] = std::move(from);
        }
        lua_pop(L, 1);
    }
    return out;
}

// The clips of a body that come from files of their own, and the holds
void addClips(const CharacterKit& kit, const std::string& name, CharacterKit::Body& body) {
    for (const std::pair<const std::string, CharacterKit::ClipSource>& row : kit.clips) {
        const CharacterKit::ClipSource& from = row.second;
        if (from.file.empty()) {
            for (Clip& c : body.model.clips)
                if (c.name == from.animation) c.hold = from.hold;
            continue;
        }
        for (Clip& c : loadClips(kit.dir + "/" + from.file, body.model.skeleton)) {
            if (!from.animation.empty() && c.name != from.animation) continue;
            c.hold = from.hold;
            body.added[row.first] = std::move(c);
            break;
        }
        if (!body.added.count(row.first))
            LOG_WARN << "[characters] " << kit.dir << ": body '" << name << "' goes without the clip '" << row.first << "' (" << from.file << ")";
    }
}

// The numbers a manifest may set on a material (character.lua `materials`)
struct MaterialNumber {
    const char* name;
    float CpuMaterial::*field;
};
constexpr MaterialNumber kMaterialNumbers[] = {
    {"roughness", &CpuMaterial::roughness},   // (times the picture's, where the material has one)
    {"metallic", &CpuMaterial::metallic},     // (the same)
    {"coat", &CpuMaterial::clearCoat},
    {"coat_roughness", &CpuMaterial::clearCoatRoughness},
    {"strand_stretch", &CpuMaterial::strandStretch},   // (where the model says which way its strands run)
    {"scatter_red", &CpuMaterial::scatterRed},         // (mm light travels inside, as in skin)
    {"scatter_green", &CpuMaterial::scatterGreen},
    {"scatter_blue", &CpuMaterial::scatterBlue},
};

void applyMaterials(const CharacterKit& kit, const std::string& body, SkinnedModel& model) {
    for (const std::pair<const std::string, std::map<std::string, float>>& row : kit.materials) {
        bool worn = false;
        for (SkinnedMesh& mesh : model.meshes) {
            if (mesh.material.name != row.first) continue;
            worn = true;
            for (const MaterialNumber& n : kMaterialNumbers) {
                const std::map<std::string, float>::const_iterator v = row.second.find(n.name);
                if (v != row.second.end()) mesh.material.*n.field = v->second;
            }
        }
        if (!worn) LOG_WARN << "[characters] " << kit.dir << ": body '" << body << "' has no material '" << row.first << "'";
    }
}

bool readManifest(const std::string& source, CharacterKit& kit, std::map<std::string, std::string>& files,
                  std::string& err) {
    ScriptVM vm;
    if (!vm.doString(source, &err)) return false;
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    lua_getglobal(L, "character");
    if (!lua_istable(L, -1)) {
        err = "no global `character` table";
        lua_settop(L, base);
        return false;
    }
    auto str = [&](const char* field, const char* fallback) {
        lua_getfield(L, -1, field);
        std::string s = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : fallback;
        lua_pop(L, 1);
        return s;
    };
    kit.rig = str("rig", "ours");
    kit.forward = str("forward", "+z");
    lua_getfield(L, -1, "as_made");
    kit.asMade = lua_toboolean(L, -1) != 0;
    lua_pop(L, 1);
    lua_getfield(L, -1, "height");
    kit.height = lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : Real(0);
    lua_pop(L, 1);
    lua_getfield(L, -1, "stride");
    kit.stride = lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : Real(0);
    lua_pop(L, 1);
    lua_getfield(L, -1, "gives");
    kit.gives = lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : Real(0);
    lua_pop(L, 1);
    lua_getfield(L, -1, "materials");   // materials = { ["Leather"] = { coat = 0.5, coat_roughness = 0.25 } }
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                const std::string name = lua_tostring(L, -2);
                lua_pushnil(L);
                while (lua_next(L, -2)) {
                    const std::string key = lua_type(L, -2) == LUA_TSTRING ? lua_tostring(L, -2) : "";
                    const bool known = std::any_of(std::begin(kMaterialNumbers), std::end(kMaterialNumbers),
                                                   [&](const MaterialNumber& n) { return key == n.name; });
                    if (known && lua_type(L, -1) == LUA_TNUMBER)
                        kit.materials[name][key] = static_cast<float>(lua_tonumber(L, -1));
                    else
                        LOG_WARN << "[characters] " << kit.dir << ": material '" << name << "': '" << key << "' is not a number it can set";
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "sets");   // sets = { hair = { bones = "Hair" }, bows = { bones = { "Bow", "Cord" } } }
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                std::vector<std::string>& starts = kit.ownSets[lua_tostring(L, -2)];
                lua_getfield(L, -1, "bones");
                if (lua_type(L, -1) == LUA_TSTRING) starts.push_back(lua_tostring(L, -1));
                else starts = stringList(L, -1);
                lua_pop(L, 1);
                lua_getfield(L, -1, "with_thighs");
                if (lua_toboolean(L, -1)) kit.withThighs.push_back(lua_tostring(L, -3));
                lua_pop(L, 1);
                lua_getfield(L, -1, "hangs");   // hangs = { away = { 0, 0, 1 }, behind =, lift =, side =, damping = }
                if (lua_istable(L, -1)) {
                    HangRule& rule = kit.hangs[lua_tostring(L, -3)];
                    lua_getfield(L, -1, "away");
                    vec3At(L, -1, rule.away);
                    lua_pop(L, 1);
                    numbersAt(L, {{"behind", &rule.behind}, {"lift", &rule.lift}, {"side", &rule.side}, {"damping", &rule.damping}});
                }
                lua_pop(L, 1);
                lua_getfield(L, -1, "soft");   // soft = { rows = { "Skirt4_", ... }, spring =, tip =, ..., shaped = }
                if (lua_istable(L, -1)) {
                    SoftRule& rule = kit.soft[lua_tostring(L, -3)];
                    lua_getfield(L, -1, "rows");
                    if (lua_istable(L, -1)) rule.rows = stringList(L, -1);
                    lua_pop(L, 1);
                    lua_getfield(L, -1, "on");
                    if (lua_istable(L, -1)) rule.on = stringList(L, -1);
                    lua_pop(L, 1);
                    lua_getfield(L, -1, "shaped");
                    if (lua_isboolean(L, -1)) rule.shaped = lua_toboolean(L, -1) != 0;
                    lua_pop(L, 1);
                    numbersAt(L, {{"spring", &rule.spring}, {"tip", &rule.tip}, {"strays", &rule.strays}, {"sinks", &rule.sinks},
                                  {"damping", &rule.damping}, {"thick", &rule.thick}, {"along", &rule.along}, {"across", &rule.across},
                                  {"bend", &rule.bend}});
                }
                lua_pop(L, 1);
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "bodies");
    files = stringMap(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "clips");
    kit.clips = clipSources(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "idles");   // idles = { wait = { "look_about", ... } }
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING) kit.idleSets[lua_tostring(L, -2)] = stringList(L, -1);
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "pieces");
    kit.pieces = stringList(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "tops");
    kit.tops = outfits(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "bottoms");
    kit.bottoms = outfits(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "hairs");
    kit.hairs = stringList(L, -1);
    lua_pop(L, 1);
    lua_getfield(L, -1, "shoes");
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                Vec3 sole(0.5, 0.5, 0.5);
                lua_getfield(L, -1, "sole");
                vec3At(L, -1, sole);
                lua_pop(L, 1);
                kit.shoes[lua_tostring(L, -2)] = sole;
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "palettes");
    if (lua_istable(L, -1)) {
        lua_pushnil(L);
        while (lua_next(L, -2)) {
            if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                std::vector<Vec3> list;
                const lua_Integer n = static_cast<lua_Integer>(lua_rawlen(L, -1));
                for (lua_Integer i = 1; i <= n; i++) {
                    lua_rawgeti(L, -1, i);
                    Vec3 c;
                    if (vec3At(L, -1, c)) list.push_back(c);
                    lua_pop(L, 1);
                }
                kit.palettes[lua_tostring(L, -2)] = std::move(list);
            }
            lua_pop(L, 1);
        }
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "player");   // player = { body = "adult", top = "long", ..., colours = { skin = { r, g, b } } }
    if (lua_istable(L, -1)) {
        kit.player.body = str("body", "adult");
        kit.player.top = str("top", "");
        kit.player.bottom = str("bottom", "");
        kit.player.hair = str("hair", "");
        kit.player.shoe = str("shoe", "");
        lua_getfield(L, -1, "colours");
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                Vec3 c;
                if (lua_type(L, -2) == LUA_TSTRING && vec3At(L, -1, c)) kit.player.colour[lua_tostring(L, -2)] = c;
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
    }
    lua_pop(L, 1);
    lua_getfield(L, -1, "hair_palette");
    kit.hairPalette = stringMap(L, -1);
    lua_pop(L, 1);
    lua_settop(L, base);
    return true;
}
#endif

// A tiny deterministic stream (splitmix64): the same seed deals the same person on every platform.
struct Deal {
    uint64_t s;
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    size_t pick(size_t n) { return n ? static_cast<size_t>(next() % n) : 0; }
};

Vec3 linear(const Vec3& c) {
    return Vec3(std::pow(c.x, Real(2.2)), std::pow(c.y, Real(2.2)), std::pow(c.z, Real(2.2)));
}

template <class Map>
std::string pickKey(const Map& m, Deal& d) {
    if (m.empty()) return {};
    typename Map::const_iterator it = m.begin();
    std::advance(it, static_cast<long>(d.pick(m.size())));
    return it->first;
}

}  // namespace

const Clip* CharacterKit::clip(const std::string& body, const std::string& name) const {
    std::map<std::string, Body>::const_iterator b = bodies.find(body);
    if (b == bodies.end()) return nullptr;
    const std::map<std::string, ClipSource>::const_iterator from = clips.find(name);
    if (from == clips.end()) return b->second.model.clip(name);
    if (from->second.file.empty()) return b->second.model.clip(from->second.animation);
    const std::map<std::string, Clip>::const_iterator own = b->second.added.find(name);
    return own == b->second.added.end() ? nullptr : &own->second;
}

CharacterKit loadCharacterKitFrom(const std::string& dir) {
    CharacterKit kit;
    kit.dir = dir;
    const std::string manifest = dir + "/character.lua";
    std::ifstream in(manifest);
    if (!in) {
        LOG_WARN << "[characters] no " << manifest;
        return {};
    }
    std::stringstream ss;
    ss << in.rdbuf();
#ifdef RT_ENABLE_SCRIPTING
    std::map<std::string, std::string> files;
    std::string err;
    if (!readManifest(ss.str(), kit, files, err)) {
        LOG_WARN << "[characters] " << manifest << ": " << err;
        return {};
    }
    const RigTable& table = humanoidRig();
    for (const std::pair<const std::string, std::string>& entry : files) {
        const std::string& body = entry.first;
        const std::string& file = entry.second;
        CharacterKit::Body b;
        b.model = loadSkinnedModel(dir + "/" + file);
        if (!b.model.valid()) {
            LOG_WARN << "[characters] " << dir << ": body '" << body << "' (" << file << ") did not load";
            continue;
        }
        b.roles = mapRoles(table, b.model.skeleton, kit.rig);
        if (!b.roles.ok()) {
            std::string list;
            for (const std::string& m : b.roles.missing) list += (list.empty() ? "" : ", ") + m;
            LOG_WARN << "[characters] " << dir << ": body '" << body << "' lacks roles: " << list;
            continue;
        }
        b.sets = sortBones(table, b.roles, b.model.skeleton, kit.rig, kit.ownSets);
        applyMaterials(kit, body, b.model);
        addClips(kit, body, b);
        kit.bodies[body] = std::move(b);
    }
    if (kit.bodies.empty()) {
        LOG_WARN << "[characters] " << dir << ": no body loaded";
        return {};
    }
    LOG_INFO << "[characters] " << dir << ": " << kit.bodies.size() << " body type(s), " << kit.tops.size()
             << " tops, " << kit.bottoms.size() << " bottoms, " << kit.hairs.size() << " hairs";
#else
    LOG_WARN << "[characters] built without Lua: " << manifest << " not read";
    return {};
#endif
    return kit;
}

BodyShape kitShape(const CharacterKit& kit, const std::string& body) {
    const CharacterKit::Body& its = kit.bodies.at(body);
    BodyShape out = bodyShape(humanoidRig(), its.roles, its.model.skeleton, kitPersonMeshes(kit, dealKitPerson(kit, body, 0)));
    for (const std::string& name : kit.withThighs)
        for (size_t j = 0; j < its.sets.of.size(); ++j)
            if (its.sets.of[j] == its.sets.find(name)) out.limbs.skirt.push_back(static_cast<int>(j));
    out.limbs.opens = kit.gives * DEG_TO_RAD;
    return out;
}

LooseParts kitLoose(const CharacterKit& kit, const std::string& body) {
    const CharacterKit::Body& its = kit.bodies.at(body);
    const auto joints = [&](const std::string& set) {
        std::vector<int> of;
        for (size_t j = 0; j < its.sets.of.size(); ++j)
            if (its.sets.of[j] == its.sets.find(set)) of.push_back(static_cast<int>(j));
        return of;
    };
    LooseParts out;
    for (const std::pair<const std::string, HangRule>& hangs : kit.hangs)
        for (const int j : joints(hangs.first)) {
            const HangingBone bone = hangingBone(hangs.second, j, its.model.skeleton, its.model.meshes);
            if (bone.length > 0) out.hanging.push_back(bone);
        }
    for (const std::pair<const std::string, SoftRule>& soft : kit.soft) {
        const SoftNet net = softNet(soft.second, joints(soft.first), its.model.skeleton, its.model.meshes);
        if (!net.strands.empty()) out.nets.push_back(net);
    }
    return out;
}

SolidBody kitSolid(const CharacterKit& kit, const std::string& body, const LooseParts& loose) {
    const CharacterKit::Body& its = kit.bodies.at(body);
    const Skeleton& skeleton = its.model.skeleton;
    const std::vector<SkinnedMesh> meshes = kitPersonMeshes(kit, dealKitPerson(kit, body, 0));
    return solidBody(humanoidRig(), its.roles, skeleton, meshes, limbRig(humanoidRig(), its.roles, skeleton, meshes), standingHeight(kit, body),
                     loose.joints(skeleton));
}

bool isBorrowed(const std::string& clip) { return clip.find('/') != std::string::npos; }

bool borrowClip(const CharacterKit& kit, const std::string& body, const std::string& name, std::map<std::string, CharacterKit>& lenders,
                BorrowedClip& out, std::string& why) {
    const size_t slash = name.rfind('/');
    const std::map<std::string, CharacterKit::Body>::const_iterator its = kit.bodies.find(body);
    if (slash == std::string::npos || its == kit.bodies.end()) {
        why = "'" + name + "' is not another kit's clip, or there is no body '" + body + "'";
        return false;
    }
    const std::string theirName = name.substr(0, slash), clipName = name.substr(slash + 1);
    if (!lenders.count(theirName)) lenders[theirName] = loadCharacterKit(theirName);
    const CharacterKit& theirs = lenders.at(theirName);
    if (!theirs.valid()) {
        why = "no character kit '" + theirName + "' to borrow '" + clipName + "' from";
        return false;
    }
    std::map<std::string, CharacterKit::Body>::const_iterator from = theirs.bodies.find(body);
    if (from == theirs.bodies.end()) from = theirs.bodies.begin();
    const Clip* clip = theirs.clip(from->first, clipName);
    if (clip == nullptr || !clip->valid()) {
        why = "no clip '" + clipName + "' in the character kit '" + theirName + "'";
        return false;
    }
    if (theirs.forward != kit.forward) {
        why = "the kits '" + theirName + "' and '" + kit.dir + "' face different ways in their files";
        return false;
    }
    const Skeleton& skeleton = its->second.model.skeleton;
    Pose base = Pose::bind(skeleton), stands = base;
    if (const Clip* stand = kit.clip(body, "stand")) {
        stands = sampleClip(skeleton, *stand, 0);
        // (not the body's own bones: one the movement lacks is best left in line with what it hangs from)
        const BoneSets& sets = its->second.sets;
        const int main = sets.find("body");
        std::vector<char> asleep;
        for (const int set : sets.of) asleep.push_back(set == main ? 1 : 0);
        base = sampleClip(skeleton, *stand, 0, true, asleep);
    }
    const Fit fit = fitBetween(humanoidRig(), from->second.model.skeleton, from->second.roles, skeleton, its->second.roles);
    const Skeleton& other = from->second.model.skeleton;
    const BodyShape theirShape = kitShape(theirs, from->first), shape = kitShape(kit, body);
    // (how wide a stride comes out depends on where the feet land as well, so it is measured on the result)
    constexpr int kTries = 5;
    constexpr Real kOver = 1.03;
    const Real most = kit.stride * DEG_TO_RAD;
    Real by = 1;
    for (int k = 0; k < kTries; ++k) {
        out.clip = fitClip(fit, other, *clip, skeleton, base, [&](const Pose& theirPose, Pose& pose) {
            if (by < 1) shortenStride(shape.limbs, skeleton, by, pose);
            land(theirShape, other, theirPose, shape, skeleton, pose);
            carrySkirt(shape.limbs, skeleton, stands, pose);
        });
        const Real widest = most > 0 ? widestStride(shape.limbs, skeleton, out.clip) : Real(0);
        if (widest <= most * kOver) break;
        by *= most / widest;
    }
    out.clip.name = name;
    const std::map<std::string, CharacterKit::ClipSource>::const_iterator source = theirs.clips.find(clipName);
    out.source = source == theirs.clips.end() ? CharacterKit::ClipSource{} : source->second;
    return out.clip.valid();
}

CharacterKit loadCharacterKit(const std::string& name) {
    if (!name.empty() && name.front() == '/') return loadCharacterKitFrom(name);
    for (const std::string& dir : {assetPath("assets/characters/" + name), std::string("assets/characters/") + name,
                                   std::string("../assets/characters/") + name}) {
        std::error_code ec;
        if (std::filesystem::exists(dir + "/character.lua", ec)) return loadCharacterKitFrom(dir);
    }
    LOG_WARN << "[characters] no kit '" << name << "' under assets/characters";
    return {};
}

const CharacterKit& peopleKit() {
    static const CharacterKit kit = loadCharacterKit("lowpoly");
    return kit;
}

Real standingHeight(const CharacterKit& kit, const std::string& body) {
    std::map<std::string, CharacterKit::Body>::const_iterator b = kit.bodies.find(body);
    if (b == kit.bodies.end()) return 1.8;
    const Skeleton& sk = b->second.model.skeleton;
    const std::vector<Mat4> bind = skinningMatrices(sk, worldJointMatrices(sk, Pose::bind(sk)));
    Real top = 0;
    for (const SkinnedMesh& m : kitPersonMeshes(kit, dealKitPerson(kit, body, 17u)))
        for (const Vertex& v : skinMesh(m, bind).vertices) top = std::max(top, v.position.y);
    return top > 0 ? top : Real(1.8);
}

KitPerson dealKitPerson(const CharacterKit& kit, const std::string& body, uint64_t seed) {
    KitPerson p;
    Deal d{seed * 0x2545F4914F6CDD1DULL + 0x1234567ULL};
    p.body = body;
    p.top = pickKey(kit.tops, d);
    p.bottom = pickKey(kit.bottoms, d);
    p.hair = kit.hairs.empty() ? std::string() : kit.hairs[d.pick(kit.hairs.size())];
    p.shoe = pickKey(kit.shoes, d);
    auto from = [&](const std::string& palette) {
        std::map<std::string, std::vector<Vec3>>::const_iterator it = kit.palettes.find(palette);
        if (it == kit.palettes.end() || it->second.empty()) return Vec3(0.6, 0.6, 0.6);
        return it->second[d.pick(it->second.size())];
    };
    p.colour["skin"] = from("skin");
    p.colour["top"] = from("top");
    p.colour["bottom"] = from("bottom");
    p.colour["shoes"] = from("shoes");
    std::map<std::string, std::string>::const_iterator hp = kit.hairPalette.find(body);
    p.colour["hair"] = from(hp == kit.hairPalette.end() ? "hair" : hp->second);
    std::map<std::string, Vec3>::const_iterator sole = kit.shoes.find(p.shoe);
    p.colour["sole"] = sole == kit.shoes.end() ? Vec3(0.5, 0.5, 0.5) : sole->second;
    return p;
}

std::vector<SkinnedMesh> kitPersonMeshes(const CharacterKit& kit, const KitPerson& person) {
    std::vector<SkinnedMesh> out;
    std::map<std::string, CharacterKit::Body>::const_iterator b = kit.bodies.find(person.body);
    if (b == kit.bodies.end()) return out;
    if (kit.asMade) return b->second.model.meshes;
    const CharacterKit::Outfit none;
    auto outfit = [](const std::map<std::string, CharacterKit::Outfit>& m, const std::string& k,
                     const CharacterKit::Outfit& fallback) -> const CharacterKit::Outfit& {
        std::map<std::string, CharacterKit::Outfit>::const_iterator it = m.find(k);
        return it == m.end() ? fallback : it->second;
    };
    const CharacterKit::Outfit& top = outfit(kit.tops, person.top, none);
    const CharacterKit::Outfit& bottom = outfit(kit.bottoms, person.bottom, none);
    auto has = [](const std::vector<std::string>& v, const std::string& s) {
        return std::find(v.begin(), v.end(), s) != v.end();
    };
    std::set<std::string> pieces(kit.pieces.begin(), kit.pieces.end());
    for (const std::string& p : top.pieces) pieces.insert(p);
    for (const std::string& p : bottom.pieces) pieces.insert(p);
    if (!person.hair.empty()) pieces.insert(person.hair);
    if (!person.shoe.empty()) pieces.insert(person.shoe);
    auto colourOf = [&](const std::string& slot) {
        std::map<std::string, Vec3>::const_iterator it = person.colour.find(slot);
        return linear(it == person.colour.end() ? Vec3(0.6, 0.6, 0.6) : it->second);
    };
    const std::string regionTag = "region.", slotTag = "slot.";
    for (const SkinnedMesh& m : b->second.model.meshes) {
        std::string slot;
        if (m.name == "body") {
            if (m.material.name.rfind(regionTag, 0) != 0) continue;
            const std::string region = m.material.name.substr(regionTag.size());
            if (has(top.hides, region) || has(bottom.hides, region)) continue;
            slot = has(top.colours, region) ? "top" : has(bottom.colours, region) ? "bottom" : "skin";
        } else {
            if (!pieces.count(m.name)) continue;
            slot = m.material.name.rfind(slotTag, 0) == 0 ? m.material.name.substr(slotTag.size()) : "skin";
        }
        SkinnedMesh copy = m;
        copy.material.baseColor = colourOf(slot);
        MeshBuilder::paint(copy.bind, copy.material.baseColor);
        out.push_back(std::move(copy));
    }
    return out;
}

}  // namespace anim
}  // namespace engine
