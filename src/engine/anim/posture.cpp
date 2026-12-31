#include "posture.h"

#include "../../log.h"
#include "../script_assets.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../scripting/lua_fields.h"
#include "../scripting/script_vm.h"
#endif

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

namespace {

// What falls.lua calls each number
struct WholeKnob {
    const char* name;
    Real Posture::*is;
};
constexpr WholeKnob kWhole[] = {{"pelvis", &Posture::pelvis}, {"chest", &Posture::chest}, {"head", &Posture::head},
                                {"up", &Posture::up},         {"ahead", &Posture::ahead}, {"stands", &Posture::stands}};
struct SideKnob {
    const char* name;
    Real Posture::Side::*is;
};
constexpr SideKnob kSide[] = {{"arm_ahead", &Posture::Side::armAhead}, {"arm_out", &Posture::Side::armOut},
                              {"arm_turn", &Posture::Side::armTurn},   {"elbow", &Posture::Side::elbow},
                              {"leg_ahead", &Posture::Side::legAhead}, {"leg_out", &Posture::Side::legOut},
                              {"knee", &Posture::Side::knee},          {"toes", &Posture::Side::toes},
                              {"foot_ahead", &Posture::Side::footAhead}, {"foot_tip", &Posture::Side::footTip},
                              {"knee_out", &Posture::Side::kneeOut},   {"kneels", &Posture::Side::kneels}};

Quat tipped(Real degrees) { return Quat::fromAxisAngle(Vec3(1, 0, 0), degrees * DEG_TO_RAD); }

// A limb's bone, at rest from `was` with its hinge `hinge`, now the way `goes` with its hinge `about`
Quat aimed(const Vec3& was, const Vec3& hinge, const Vec3& goes, const Vec3& about) {
    return hingedFrame(goes, about) * hingedFrame(was, hinge).inverse();
}

#ifdef RT_ENABLE_SCRIPTING
// What the table says; what it does not, stays as it was
void readPosture(lua_State* L, const std::vector<FallRules::Place>& places, Posture& out) {
    for (const WholeKnob& k : kWhole) out.*k.is = luaNumber(L, k.name, out.*k.is);
    for (int s = 0; s < 2; ++s) {
        Posture::Side& side = out.side[s];
        side.reach.resize(places.size(), 0);
        for (const char* where : {"both", s == 0 ? "left" : "right"}) {
            const LuaField its(L, where);
            for (const SideKnob& k : kSide) side.*k.is = luaNumber(L, k.name, side.*k.is);
            const LuaField reach(L, "reach");
            if (lua_isnil(L, -1)) continue;   // (false: to nothing)
            const std::string to = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "";
            for (size_t p = 0; p < places.size(); ++p) side.reach[p] = places[p].name == to ? 1 : 0;
        }
    }
}

FallRules::Phase readPhase(lua_State* L, const std::vector<FallRules::Place>& places, const FallRules::Phase& before) {
    FallRules::Phase out = before;
    out.over = luaNumber(L, "over");
    out.rest = luaNumber(L, "rest");
    out.quick = luaNumber(L, "quick", before.quick);
    readPosture(L, places, out.posture);
    return out;
}

FallRules::Way readWay(lua_State* L, const char* name, const std::vector<FallRules::Place>& places) {
    const LuaField its(L, name);
    FallRules::Way out;
    const auto phase = [&](const char* which) {
        const LuaField f(L, which);
        return readPhase(L, places, {});
    };
    out.brace = phase("brace");
    out.land = phase("land");
    out.lie = phase("lie");
    out.place = luaNumber(L, "place");
    FallRules::Phase before;
    before.posture.stands = 1;
    eachOfLua(L, "rise", [&] {
        before = readPhase(L, places, before);
        out.rise.push_back(before);
    });
    return out;
}
#endif

}  // namespace

Posture mixed(const Posture& a, const Posture& b, Real way) {
    Posture out = b;
    const auto mix = [&](Real from, Real to) { return from + (to - from) * way; };
    for (const WholeKnob& k : kWhole) out.*k.is = mix(a.*k.is, b.*k.is);
    for (int s = 0; s < 2; ++s) {
        for (const SideKnob& k : kSide) out.side[s].*k.is = mix(a.side[s].*k.is, b.side[s].*k.is);
        for (size_t p = 0; p < out.side[s].reach.size() && p < a.side[s].reach.size(); ++p) out.side[s].reach[p] = mix(a.side[s].reach[p], b.side[s].reach[p]);
    }
    return out;
}

FallRules parseFallRules(const std::string& source, std::string* error) {
    FallRules out;
#ifdef RT_ENABLE_SCRIPTING
    ScriptVM vm;
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    if (luaL_loadbuffer(L, source.data(), source.size(), "falls.lua") != LUA_OK || lua_pcall(L, 0, 1, 0) != LUA_OK) {
        if (error) *error = lua_isstring(L, -1) ? lua_tostring(L, -1) : "falls.lua did not run";
        lua_settop(L, base);
        return {};
    }
    eachOfLua(L, "trunk", [&] { out.trunk.push_back({luaText(L, "joint"), luaNumber(L, "place")}); });
    eachOfLua(L, "places", [&] {
        out.places.push_back({luaText(L, "name"), luaText(L, "on") == "knee", Vec3(luaNumber(L, "side"), luaNumber(L, "up"), luaNumber(L, "ahead"))});
    });
    out.shuts = luaNumber(L, "shuts");
    out.opens = luaNumber(L, "opens");
    out.lands = luaNumber(L, "lands");
    out.lost = luaNumber(L, "lost");
    out.grip = luaNumber(L, "grip");
    out.still = luaNumber(L, "still");
    out.waits = luaNumber(L, "waits");
    out.least = luaNumber(L, "least");
    out.most = luaNumber(L, "most");
    out.joins = luaNumber(L, "joins");
    out.turns = luaNumber(L, "turns") * DEG_TO_RAD;
    out.front = readWay(L, "front", out.places);
    out.back = readWay(L, "back", out.places);
    lua_settop(L, base);
    if (!out.valid() && error) *error = "falls.front.rise and falls.back.rise have to have stages";
#else
    (void)source;
    if (error) *error = "built without Lua";
#endif
    return out;
}

const FallRules& fallRules() {
    static const FallRules rules = [] {
        std::string err;
        FallRules r = parseFallRules(loadScriptCode("falls.lua", ""), &err);
        if (!r.valid()) LOG_WARN << "[falls] falls.lua: " << err << ": nobody braces, and nobody gets up";
        return r;
    }();
    return rules;
}

Rising risingAt(const FallRules::Way& way, Real since) {
    Rising out;
    for (size_t s = 0; s < way.rise.size(); ++s) {
        const FallRules::Phase &to = way.rise[s], &from = way.rise[s > 0 ? s - 1 : 0];
        const Real part = to.over > 0 ? smoothstep01(std::clamp(since / to.over, Real(0), Real(1))) : Real(1);
        out.posture = mixed(from.posture, to.posture, part);
        out.quick = (s > 0 ? from.quick : way.lie.quick) + (to.quick - (s > 0 ? from.quick : way.lie.quick)) * part;
        since -= to.over + to.rest;
        if (since < 0) return out;
    }
    out.done = true;
    return out;
}

Pose posturePose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton) {
    Pose pose = Pose::bind(skeleton);
    if (limbs.hips < 0) return pose;
    const std::vector<Mat4> made = worldJointMatrices(skeleton, pose);
    const Vec3 hips = placeOf(made, limbs.hips);
    const auto restOf = [&](int joint) { return limbs.rest[static_cast<size_t>(joint)]; };
    const auto turned = [&](int joint, const Quat& by) { turnTo(skeleton, joint, by * restOf(joint), pose); };

    // The trunk, from the hips up (rules.trunk is in that order)
    const Quat pelvis = tipped(posture.pelvis), chest = tipped(posture.chest), head = tipped(posture.head);
    turned(limbs.hips, pelvis);
    for (const FallRules::Trunk& t : rules.trunk) {
        const int piece = solid.find(t.role);
        if (piece >= 0) turned(solid.pieces[static_cast<size_t>(piece)].joint, t.place <= 1 ? Quat::slerp(pelvis, chest, t.place) : Quat::slerp(chest, head, t.place - 1));
    }
    // The hips over the origin: under them it stands
    slideJoint(skeleton, limbs.hips, Vec3(-hips.x, posture.up * solid.tall, posture.ahead * solid.tall - hips.z), pose);

    struct Leg {
        const Limb* limb;
        const Posture::Side* is;
        Real out;
        Vec3 ankle;
        Quat foot;
    };
    std::vector<Leg> legs;
    for (const Limb& limb : limbs.limbs) {
        const Vec3 root = placeOf(made, limb.upper), middle = placeOf(made, limb.lower), end = placeOf(made, limb.end);
        const Real out = root.x >= hips.x ? 1 : -1;
        const Posture::Side& is = posture.side[out > 0 ? 0 : 1];
        if (!limb.leg) {
            const Real ahead = is.armAhead * DEG_TO_RAD, aside = is.armOut * DEG_TO_RAD, fold = is.elbow * DEG_TO_RAD;
            const Vec3 down(std::sin(aside) * out, -std::cos(aside) * std::cos(ahead), std::cos(aside) * std::sin(ahead));
            const Vec3 bends = Quat::fromAxisAngle(down, is.armTurn * DEG_TO_RAD * out).rotate(Vec3(0, std::sin(ahead), std::cos(ahead)));
            const Vec3 hinge = chest.rotate(cross(down, bends)), upper = chest.rotate(down);
            turned(limb.upper, aimed(middle - root, limb.hinge, upper, hinge));
            const Quat lower = aimed(end - middle, limb.hinge, Quat::fromAxisAngle(normalize(hinge), fold).rotate(upper), hinge);
            turned(limb.lower, lower);
            turned(limb.end, lower);
            continue;
        }
        const Quat splayed = Quat::fromAxisAngle(Vec3(0, 0, 1), is.legOut * DEG_TO_RAD * out);
        const Quat thigh = pelvis * splayed * tipped(-is.legAhead), shin = thigh * tipped(is.knee);
        const Quat foot = Quat::slerp(shin * tipped(is.toes), tipped(is.footTip), posture.stands);
        // The way its knee points: ahead, and out by as much. The leg is first bent that way, and then taken to its foot
        const Quat points = Quat::fromAxisAngle(Vec3(0, 1, 0), is.kneeOut * DEG_TO_RAD * out);
        const Quat bent = points * tipped(posture.pelvis * 0.5 - 40);
        turned(limb.upper, Quat::slerp(thigh, bent, posture.stands));
        turned(limb.lower, Quat::slerp(shin, bent * tipped(80), posture.stands));
        turned(limb.end, foot);
        // A foot tipped onto its toes stands on their ball; on its heel, on that
        const Vec3 pivot = limb.sole[is.footTip >= 0 ? 1 : 0].in(made);
        const Vec3 ankle = pivot + tipped(is.footTip).rotate(end - pivot) + Vec3(-hips.x, 0, is.footAhead * solid.tall - hips.z);
        legs.push_back({&limb, &is, out, ankle, foot * restOf(limb.end)});
    }
    if (posture.stands <= 0) return pose;

    // The hips: up off the knees that are on the floor, and down as far as the feet need
    std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    Real kneeling = 0, lifts = 0, room = 1e9;
    for (const Leg& leg : legs) {
        const Vec3 hip = placeOf(bones, leg.limb->upper), knee = placeOf(bones, leg.limb->lower), ankle = placeOf(bones, leg.limb->end);
        const Real thigh = (knee - hip).length(), shin = (ankle - knee).length();
        room = std::min(room, legRoom(*leg.limb, bones, leg.ankle));
        if (leg.is->kneels <= 0) continue;
        constexpr Real kKnee = 0.034;   // (how tall: the middle of a knee is this far off what it kneels on)
        const Real high = kKnee * solid.tall, rise = leg.ankle.y - high;
        const Vec3 to = normalize(Vec3(hip.x - leg.ankle.x, 0, hip.z - leg.ankle.z) + Vec3(0, 0, 1e-6));
        const Vec3 on = Vec3(leg.ankle.x, high, leg.ankle.z) + to * std::sqrt(std::max(shin * shin - rise * rise, Real(0)));
        const Real aside = Vec3(hip.x - on.x, 0, hip.z - on.z).lengthSquared();
        lifts += (high + std::sqrt(std::max(thigh * thigh - aside, Real(0))) - hip.y) * leg.is->kneels;
        kneeling += leg.is->kneels;
    }
    Real shift = kneeling > 0 ? lifts / kneeling * std::min(kneeling, Real(1)) : Real(0);
    shift = std::min(shift, room) * posture.stands;
    slideJoint(skeleton, limbs.hips, Vec3(0, shift, 0), pose);
    for (const Leg& leg : legs) {
        const Vec3 is = placeOf(worldJointMatrices(skeleton, pose), leg.limb->end);
        bringEnd(limbs, *leg.limb, skeleton, is + (leg.ankle - is) * posture.stands, pose);
        turnTo(skeleton, leg.limb->end, leg.foot, pose);
    }
    // The hands, on the floor or over a knee
    for (const Limb& limb : limbs.limbs) {
        if (limb.leg) continue;
        const Real out = placeOf(made, limb.upper).x >= hips.x ? 1 : -1;
        const Posture::Side& is = posture.side[out > 0 ? 0 : 1];
        Vec3 at;
        Real all = 0;
        bones = worldJointMatrices(skeleton, pose);
        for (size_t p = 0; p < is.reach.size(); ++p) {
            if (is.reach[p] <= 0) continue;
            const FallRules::Place& place = rules.places[p];
            Vec3 there = Vec3(place.at.x * out, place.at.y, place.at.z) * solid.tall;
            if (place.knee)
                for (const Leg& leg : legs)
                    if (leg.out == out) there = there + placeOf(bones, leg.limb->lower);
            at = at + there * is.reach[p];
            all += is.reach[p];
        }
        if (all > 0) layHand(limbs, limb, skeleton, at / all, Vec3(0, 1, 0), std::min(all, Real(1)) * posture.stands, pose);
    }
    return pose;
}

}  // namespace anim
}  // namespace engine
