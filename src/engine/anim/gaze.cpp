#include "gaze.h"

#include "../../hash.h"
#include "../../log.h"
#include "../script_assets.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/lua_state.h"
#include "../scripting/script_vm.h"
#endif

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

constexpr Real kRadians = DEG_TO_RAD;

#ifdef RT_ENABLE_SCRIPTING
// The table's field on top of the stack for as long as this lives
class Field {
public:
    Field(lua_State* L, const char* name) : L_(L) {
        if (lua_istable(L, -1)) lua_getfield(L, -1, name);
        else lua_pushnil(L);
    }
    ~Field() { lua_pop(L_, 1); }
    Field(const Field&) = delete;
    Field& operator=(const Field&) = delete;

private:
    lua_State* L_;
};

Real number(lua_State* L, const char* name) {
    const Field f(L, name);
    return lua_isnumber(L, -1) ? static_cast<Real>(lua_tonumber(L, -1)) : Real(0);
}

template <class Each>
void eachOf(lua_State* L, const char* name, Each each) {
    const Field list(L, name);
    const lua_Integer n = lua_istable(L, -1) ? static_cast<lua_Integer>(lua_rawlen(L, -1)) : 0;
    for (lua_Integer i = 1; i <= n; ++i) {
        lua_rawgeti(L, -1, i);
        each();
        lua_pop(L, 1);
    }
}

std::vector<GazeRules::Share> shares(lua_State* L, const char* name) {
    std::vector<GazeRules::Share> out;
    eachOf(L, name, [&] {
        GazeRules::Share s;
        s.share = number(L, "share");
        const Field role(L, "role");
        if (lua_type(L, -1) == LUA_TSTRING) s.role = lua_tostring(L, -1);
        if (!s.role.empty()) out.push_back(s);
    });
    return out;
}

GazeRules::Reach reach(lua_State* L) { return {number(L, "side"), number(L, "up"), number(L, "down")}; }
#endif

std::vector<Quat> turnsOf(const Skeleton& skeleton, const Pose& pose) {
    std::vector<Quat> out(static_cast<size_t>(skeleton.jointCount()));
    for (int j = 0; j < skeleton.jointCount(); ++j) {
        const int parent = skeleton.joint(j).parent;
        const Quat& local = pose.locals[static_cast<size_t>(j)].orientation;
        out[static_cast<size_t>(j)] = parent < 0 ? local : out[static_cast<size_t>(parent)] * local;
    }
    return out;
}

// The way a joint faces now: straight ahead, up, and to its side, as they were at rest and have turned with it
struct Facing {
    Vec3 ahead, up, side;

    Facing(const GazeRig& rig, int joint, const std::vector<Quat>& now) {
        const Quat turned = joint < 0 ? Quat() : now[static_cast<size_t>(joint)] * rig.rest[static_cast<size_t>(joint)].inverse();
        ahead = turned.rotate(rig.ahead);
        up = turned.rotate(rig.up);
        side = cross(ahead, up);
    }
    GazeAngle angle(const Vec3& way) const {
        const Vec3 d = normalize(way);
        return {std::atan2(dot(d, side), dot(d, ahead)), std::asin(std::clamp(dot(d, up), Real(-1), Real(1)))};
    }
    // The turn that carries straight ahead round to `a`
    Quat turn(const GazeAngle& a) const { return Quat::fromAxisAngle(up, -a.side) * Quat::fromAxisAngle(side, a.up); }
};

// Turns one joint by `by`, a turn in the skeleton's space, and everything that hangs from it with it
void turnJoint(const Skeleton& skeleton, int joint, const Quat& by, Pose& pose) {
    Quat above;
    for (int j = skeleton.joint(joint).parent; j >= 0; j = skeleton.joint(j).parent)
        above = pose.locals[static_cast<size_t>(j)].orientation * above;
    Quat& local = pose.locals[static_cast<size_t>(joint)].orientation;
    local = (above.inverse() * by * above * local).normalized();
}

GazeAngle within(const GazeAngle& a, const GazeRules::Reach& r) {
    return {std::clamp(a.side, -r.side * kRadians, r.side * kRadians), std::clamp(a.up, -r.down * kRadians, r.up * kRadians)};
}

// The part of a turn past a small one, which is left to the eyes
Real beyond(Real angle, Real small) { return std::copysign(std::max(std::abs(angle) - small, Real(0)), angle); }

// Pulls one angle towards `want` as a spring with nearly all its swing taken out, however long the step
void spring(Real want, Real speed, Real dt, Real& at, Real& moving) {
    constexpr Real kStep = 1.0 / 120, kDamping = 0.95;
    for (Real left = dt; left > 0; left -= kStep) {
        const Real h = std::min(left, kStep);
        moving += ((want - at) * speed * speed - 2 * kDamping * speed * moving) * h;
        at += moving * h;
    }
}

// The part of the way from rest to shut that a lid is
Real shutness(const Skeleton& skeleton, const GazeRig::Lid& lid, const Pose& pose) {
    if (lid.shut.lengthSquared() <= 0) return 0;
    const Quat from = skeleton.joint(lid.joint).bindLocal.orientation.inverse() * pose.locals[static_cast<size_t>(lid.joint)].orientation;
    Vec3 axis;
    Real angle = 0;
    from.toAxisAngle(axis, angle);
    if (angle > PI) angle -= TAU;
    return std::clamp(dot(axis * angle, lid.shut) / lid.shut.lengthSquared(), Real(0), Real(1));
}

}  // namespace

GazeRules parseGazeRules(const std::string& source, std::string* error) {
    GazeRules out;
#ifdef RT_ENABLE_SCRIPTING
    ScriptVM vm;
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    if (luaL_loadbuffer(L, source.data(), source.size(), "gaze.lua") != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK) {
        if (error) *error = lua_isstring(L, -1) ? lua_tostring(L, -1) : "gaze.lua did not run";
        lua_settop(L, base);
        return {};
    }
    {
        const Field look(L, "look");
        out.keep = number(L, "keep");
        out.catches = number(L, "catch");
        out.attention = number(L, "attention");
        out.lids = shares(L, "lids");
        {
            const Field head(L, "head");
            out.head = shares(L, "joints");
            out.headReach = reach(L);
            out.leave = number(L, "leave");
            out.speed = number(L, "speed");
        }
        const Field eyes(L, "eyes");
        out.eyeReach = reach(L);
        out.nearest = number(L, "nearest");
        out.jump = number(L, "jump");
        eachOf(L, "roles", [&] {
            if (lua_type(L, -1) == LUA_TSTRING) out.eyes.push_back(lua_tostring(L, -1));
        });
    }
    {
        const Field blink(L, "blink");
        out.every = number(L, "every");
        out.sway = number(L, "sway");
        out.twice = number(L, "twice");
        out.again = number(L, "again");
        out.shutting = number(L, "shutting");
        out.stays = number(L, "stays");
        out.opening = number(L, "opening");
        const Field shut(L, "shut");
        if (lua_istable(L, -1)) {
            lua_pushnil(L);
            while (lua_next(L, -2)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_istable(L, -1)) {
                    Real t[3];
                    for (int k = 0; k < 3; ++k) {
                        lua_rawgeti(L, -1, k + 1);
                        t[k] = static_cast<Real>(lua_tonumber(L, -1));
                        lua_pop(L, 1);
                    }
                    out.shut[lua_tostring(L, -2)] = Vec3(t[0], t[1], t[2]);
                }
                lua_pop(L, 1);
            }
        }
    }
    lua_settop(L, base);
    if (!out.valid() && error) *error = "gaze.look.head names no joints";
#else
    (void)source;
    if (error) *error = "built without Lua";
#endif
    return out;
}

const GazeRules& gazeRules() {
    static const GazeRules rules = [] {
        std::string err;
        GazeRules r = parseGazeRules(loadScriptCode("gaze.lua", ""), &err);
        if (!r.valid()) LOG_WARN << "[gaze] gaze.lua: " << err << ": nobody looks at anything";
        return r;
    }();
    return rules;
}

GazeRig gazeRig(const GazeRules& rules, const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const Vec3& ahead) {
    GazeRig out;
    out.ahead = ahead;
    out.up = Vec3(0, 1, 0);
    out.rest = turnsOf(skeleton, Pose::bind(skeleton));
    Real whole = 0;
    for (const GazeRules::Share& s : rules.head) {
        const int joint = roles.joint(table, s.role);
        if (joint < 0) continue;
        if (out.head.empty()) out.chest = skeleton.joint(joint).parent;
        out.head.push_back({joint, s.share});
        whole += s.share;
    }
    if (whole <= 0) out.head.clear();
    for (GazeRig::Turns& t : out.head) t.share /= whole;   // (a missing neck's part goes to the head)
    for (const std::string& role : rules.eyes) {
        const int joint = roles.joint(table, role);
        if (joint >= 0) out.eyes.push_back(joint);
    }
    for (const std::pair<const std::string, Vec3>& row : rules.shut) {
        const int joint = roles.joint(table, row.first);
        if (joint < 0) continue;
        GazeRig::Lid lid;
        lid.joint = joint;
        lid.shut = row.second * kRadians;
        for (const GazeRules::Share& s : rules.lids)
            if (s.role == row.first) lid.follows = s.share;
        out.lids.push_back(lid);
    }
    return out;
}

void lookAt(const GazeRules& rules, const GazeRig& rig, const Skeleton& skeleton, const Vec3* target, Real now, Gaze& gaze,
            Pose& pose, const std::vector<char>& asleep) {
    if (!rules.valid() || rig.head.empty()) return;
    constexpr Real kLongest = 0.4;   // (s: longer than this between two pictures and the time has jumped)
    const Real dt = now - gaze.last;
    const bool glides = gaze.last >= 0 && dt >= 0 && dt <= kLongest;
    gaze.last = now;
    const auto soft = [&](Real tau) { return glides ? 1 - std::exp(-dt / tau) : Real(1); };

    const int head = rig.head.back().joint;
    std::vector<Quat> turns = turnsOf(skeleton, pose);
    std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const auto place = [&](int joint) { return bones[static_cast<size_t>(joint)].transformPoint(Vec3(0, 0, 0)); };
    const auto between = [&] {
        Vec3 sum;
        for (const int e : rig.eyes) sum = sum + place(e);
        return rig.eyes.empty() ? place(head) : sum / static_cast<Real>(rig.eyes.size());
    };
    // (nearer than this the eyes would cross)
    const Real gap = rig.eyes.size() > 1 ? (place(rig.eyes.front()) - place(rig.eyes.back())).length() * rules.nearest : Real(0);
    const auto aim = [&](const Vec3& from) {
        const Vec3 way = *target - from;
        const Real far = way.length();
        return far > 0 && far < gap ? from + way * (gap / far) : *target;
    };

    // How far the head has to go, from where the clip has it and as far as a neck lets it
    GazeAngle want;
    gaze.sees = false;
    if (target != nullptr && (*target - between()).lengthSquared() > 0) {
        const Facing danced(rig, head, turns);
        const GazeAngle already = Facing(rig, rig.chest, turns).angle(danced.ahead), there = danced.angle(aim(between()) - between());
        const Real small = rules.leave * kRadians, sideways = rules.headReach.side * kRadians;
        want.side = std::clamp(beyond(there.side, small), std::min(-sideways - already.side, Real(0)), std::max(sideways - already.side, Real(0)));
        want.up = std::clamp(beyond(there.up, small), std::min(-rules.headReach.down * kRadians - already.up, Real(0)),
                             std::max(rules.headReach.up * kRadians - already.up, Real(0)));
        const Real side = std::abs(there.side - want.side), up = there.up - want.up;
        const Real over = std::max({side - rules.eyeReach.side * kRadians, up - rules.eyeReach.up * kRadians, -up - rules.eyeReach.down * kRadians});
        gaze.sees = over < (gaze.attention > 0.5 ? rules.keep : rules.catches) * kRadians;
        if (!gaze.sees) want = {};
    }
    if (glides) {
        spring(want.side, rules.speed, dt, gaze.head.side, gaze.headSpeed.side);
        spring(want.up, rules.speed, dt, gaze.head.up, gaze.headSpeed.up);
    } else {
        gaze.head = want;
        gaze.headSpeed = {};
    }
    for (const GazeRig::Turns& t : rig.head) {
        if (marked(asleep, t.joint)) continue;
        const Facing facing(rig, head, turnsOf(skeleton, pose));
        turnJoint(skeleton, t.joint, facing.turn({gaze.head.side * t.share, gaze.head.up * t.share}), pose);
    }

    // The eyes do the rest from where the head has got to
    if (rig.eyes.empty()) return;
    turns = turnsOf(skeleton, pose);
    bones = worldJointMatrices(skeleton, pose);
    const Facing face(rig, head, turns);
    const Real arrives = gaze.attention < 0.02 ? Real(1) : soft(rules.jump);   // (nothing to glide from: they start on it)
    gaze.eyes.resize(rig.eyes.size());
    if (gaze.sees)
        for (size_t e = 0; e < rig.eyes.size(); ++e) {
            const Vec3 from = place(rig.eyes[e]);
            const GazeAngle to = within(face.angle(aim(between()) - from), rules.eyeReach);
            gaze.eyes[e].side += (to.side - gaze.eyes[e].side) * arrives;
            gaze.eyes[e].up += (to.up - gaze.eyes[e].up) * arrives;
        }
    gaze.attention += ((gaze.sees ? 1 : 0) - gaze.attention) * soft(rules.attention);
    if (gaze.attention < 0.002) {
        gaze.attention = 0;
        return;
    }
    Real raised = 0;
    for (size_t e = 0; e < rig.eyes.size(); ++e) {
        const int joint = rig.eyes[e];
        if (marked(asleep, joint)) return;
        const GazeAngle was = face.angle(Facing(rig, joint, turns).ahead);
        const GazeAngle a = {was.side + (gaze.eyes[e].side - was.side) * gaze.attention, was.up + (gaze.eyes[e].up - was.up) * gaze.attention};
        turnJoint(skeleton, joint, face.turn(a) * face.turn(was).inverse(), pose);
        raised += (a.up - was.up) / static_cast<Real>(rig.eyes.size());
    }
    constexpr Real kShutting = 0.4, kShut = 0.8;   // (of the way shut: over this the lid stops following the eye)
    for (const GazeRig::Lid& lid : rig.lids) {
        if (marked(asleep, lid.joint)) continue;
        const Real follows = lid.follows * (1 - smoothstep(kShutting, kShut, shutness(skeleton, lid, pose)));
        turnJoint(skeleton, lid.joint, Quat::fromAxisAngle(face.side, raised * follows), pose);
    }
}

Real blinkAt(const GazeRules& rules, Real now, uint32_t who) {
    if (rules.every <= 0 || now < 0) return 0;
    const auto shut = [&](Real since) {
        if (since < 0) return Real(0);
        if (since < rules.shutting) return since / rules.shutting;
        const Real opens = since - rules.shutting - rules.stays;
        return opens <= 0 ? Real(1) : std::max(1 - opens / rules.opening, Real(0));
    };
    // One in every stretch of `every` seconds, off its middle by up to half of `sway`
    const long stretch = static_cast<long>(std::floor(now / rules.every));
    Real most = 0;
    for (long k = std::max(stretch - 1, 0L); k <= stretch; ++k) {
        const uint32_t dice = hashPair(who, static_cast<uint32_t>(k));
        const Real begins = (k + 0.5 + rules.sway * (unit24(dice) - 0.5)) * rules.every;
        most = std::max(most, shut(now - begins));
        if (unit24(lowbias32(dice)) < rules.twice) most = std::max(most, shut(now - begins - rules.again));
    }
    return most;
}

void shutLids(const GazeRig& rig, const Skeleton& skeleton, Real amount, Pose& pose, const std::vector<char>& asleep) {
    if (amount <= 0) return;
    for (const GazeRig::Lid& lid : rig.lids) {
        const Real angle = lid.shut.length();
        if (angle <= 0 || marked(asleep, lid.joint)) continue;
        Quat& local = pose.locals[static_cast<size_t>(lid.joint)].orientation;
        const Quat shut = skeleton.joint(lid.joint).bindLocal.orientation * Quat::fromAxisAngle(lid.shut, angle);
        local = Quat::slerp(local, shut, std::min(amount, Real(1)));
    }
}

}  // namespace anim
}  // namespace engine
