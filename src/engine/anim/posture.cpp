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
                                {"up", &Posture::up},         {"ahead", &Posture::ahead}, {"stands", &Posture::stands},
                                {"hop", &Posture::hop}};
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

namespace {

// A posture whose every number is `made` of the same number of others: `made` is given what reads it from one
template <class Made>
Posture eachNumber(Posture out, const Made& made) {
    for (const WholeKnob& k : kWhole) out.*k.is = made([&](const Posture& p) { return p.*k.is; });
    for (int s = 0; s < 2; ++s) {
        for (const SideKnob& k : kSide) out.side[s].*k.is = made([&](const Posture& p) { return p.side[s].*k.is; });
        for (size_t r = 0; r < out.side[s].reach.size(); ++r)
            out.side[s].reach[r] = made([&](const Posture& p) { return r < p.side[s].reach.size() ? p.side[s].reach[r] : Real(0); });
    }
    return out;
}

// How fast a number goes through a value it reached by `came` in `before` seconds and leaves by `goes` in `after` (Fritsch and
// Butland's rule): not at all where it turns back, and never so fast that it would swing past either of its neighbours
Real through(Real came, Real before, Real goes, Real after) {
    if (before <= 0 || after <= 0 || came * goes <= 0) return 0;
    return 3 * (before + after) / ((2 * after + before) * before / came + (after + 2 * before) * after / goes);
}

}  // namespace

Posture mixed(const Posture& a, const Posture& b, Real way) {
    return eachNumber(b, [&](const auto& of) { return of(a) + (of(b) - of(a)) * way; });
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
        out.places.push_back({luaText(L, "name"), luaNumber(L, "side"), luaNumber(L, "ahead")});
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
        const FallRules::Phase &to = way.rise[s], &from = way.rise[s > 0 ? s - 1 : 0], &first = way.rise[s > 1 ? s - 2 : 0], &next = way.rise[std::min(s + 1, way.rise.size() - 1)];
        const Real t = to.over > 0 ? std::clamp(since / to.over, Real(0), Real(1)) : Real(1), part = smoothstep01(t);
        out.posture = eachNumber(to.posture, [&](const auto& of) {
            const Real a = of(from.posture), b = of(to.posture);
            const Real leaves = from.rest > 0 ? Real(0) : through(a - of(first.posture), from.over, b - a, to.over);
            const Real comes = to.rest > 0 ? Real(0) : through(b - a, to.over, of(next.posture) - b, next.over);
            return a + (b - a) * part + to.over * t * (1 - t) * (leaves * (1 - t) - comes * t);
        });
        out.quick = (s > 0 ? from.quick : way.lie.quick) + (to.quick - (s > 0 ? from.quick : way.lie.quick)) * part;
        since -= to.over + to.rest;
        if (since < 0) return out;
    }
    out.done = true;
    return out;
}

Footing slopeOf(const std::vector<Footing>& found, const Vec3& middle, Real near) {
    Footing out{true, middle, Vec3(0, 1, 0)};
    Vec3 mean;
    Real n = 0;
    for (const Footing& f : found)
        if (f.found) {
            mean = mean + f.at;
            n += 1;
        }
    if (n <= 0) return out;
    mean = mean / n;
    // The plane nearest to them all, up and down (least squares)
    Real xx = 0, xz = 0, zz = 0, xy = 0, zy = 0;
    for (const Footing& f : found) {
        if (!f.found) continue;
        const Vec3 d = f.at - mean;
        xx += d.x * d.x;
        xz += d.x * d.z;
        zz += d.z * d.z;
        xy += d.x * d.y;
        zy += d.z * d.y;
    }
    constexpr Real kLine = 1e-6;   // (of what it would be: as good as in one line, and any plane goes through that)
    const Real spans = xx * zz - xz * xz;
    if (spans > kLine * (xx + zz) * (xx + zz)) out.out = normalize(Vec3(-(xy * zz - zy * xz) / spans, 1, -(zy * xx - xy * xz) / spans));
    out.at = mean;
    Real lifts = -1e9;
    for (const Footing& f : found)
        if (f.found && Vec3(f.at.x - middle.x, 0, f.at.z - middle.z).length() <= near) lifts = std::max(lifts, f.at.y - out.under(f.at));
    if (lifts > -1e9) out.at.y += lifts;
    return out;
}

Pose writtenPose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton, const Floor* floor) {
    const Vec3 up(0, 1, 0);
    // The ground just there; where none is found, the slope goes on
    const auto ground = [&](const Vec3& p) {
        if (floor == nullptr) return Footing{true, Vec3(p.x, 0, p.z), Vec3(0, 1, 0)};
        const Footing f = floor->under ? floor->under(p) : Footing();
        return f.found ? f : Footing{true, Vec3(p.x, floor->whole.under(p), p.z), floor->whole.out};
    };
    // Tipped so far from upright, and along the slope by as much as that is lying down
    const auto leans = [&](Real degrees) {
        if (floor == nullptr) return tipped(degrees);
        return Quat::slerp(Quat(), Quat::between(up, floor->whole.out), std::abs(std::sin(degrees * DEG_TO_RAD))) * tipped(degrees);
    };
    Pose pose = Pose::bind(skeleton);
    if (limbs.hips < 0) return pose;
    const std::vector<Mat4> made = worldJointMatrices(skeleton, pose);
    const Vec3 hips = placeOf(made, limbs.hips);
    const auto restOf = [&](int joint) { return limbs.rest[static_cast<size_t>(joint)]; };
    const auto turned = [&](int joint, const Quat& by) { turnTo(skeleton, joint, by * restOf(joint), pose); };

    // The trunk, from the hips up (rules.trunk is in that order)
    const Quat pelvis = leans(posture.pelvis), chest = leans(posture.chest), head = leans(posture.head);
    turned(limbs.hips, pelvis);
    for (const FallRules::Trunk& t : rules.trunk) {
        const int piece = solid.find(t.role);
        if (piece >= 0) turned(solid.pieces[static_cast<size_t>(piece)].joint, t.place <= 1 ? Quat::slerp(pelvis, chest, t.place) : Quat::slerp(chest, head, t.place - 1));
    }
    // The hips over the origin: under them it stands. Low down, they are over the slope; standing, over the feet
    Real below = 0;
    if (floor != nullptr) {
        constexpr Real kSits = 0.8;   // (leg lengths: down by that much, it is on the ground)
        const Real low = std::clamp(-posture.up / kSits, Real(0), Real(1));
        below = floor->whole.under(Vec3(0, 0, posture.ahead * limbs.leg)) - (1 - low) * floor->whole.under(Vec3());
    }
    slideJoint(skeleton, limbs.hips, Vec3(-hips.x, posture.up * limbs.leg + below, posture.ahead * limbs.leg - hips.z), pose);

    struct Leg {
        const Limb* limb;
        const Posture::Side* is;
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
        // A foot tipped onto its toes stands on their ball; on its heel, on that
        const Vec3 pivot = limb.sole[is.footTip >= 0 ? 1 : 0].in(made), put = pivot + Vec3(-hips.x, 0, is.footAhead * limbs.leg - hips.z);
        const Footing on = ground(put);
        const Quat stands = floor == nullptr ? tipped(is.footTip) : Quat::between(up, on.out) * tipped(is.footTip);
        const Quat foot = Quat::slerp(shin * tipped(is.toes), stands, posture.stands);
        // The way its knee points: ahead, and out by as much. The leg is first bent that way, and then taken to its foot
        const Quat points = Quat::fromAxisAngle(Vec3(0, 1, 0), is.kneeOut * DEG_TO_RAD * out);
        const Quat bent = points * tipped(posture.pelvis * 0.5 - 40);
        turned(limb.upper, Quat::slerp(thigh, bent, posture.stands));
        turned(limb.lower, Quat::slerp(shin, bent * tipped(80), posture.stands));
        turned(limb.end, foot);
        Vec3 ankle = put + stands.rotate(end - pivot) + up * on.under(put);
        if (floor != nullptr) {
            // Half on a step, it stands on the step: no part of the sole goes into what is higher there
            Real lifts = 0;
            for (const BodyPoint& p : limb.sole) {
                const Vec3 at = ankle + stands.rotate(p.in(made) - end);
                lifts = std::max(lifts, ground(at).under(at) - std::max(at.y, on.under(at)));
            }
            ankle.y += lifts;
        }
        legs.push_back({&limb, &is, ankle, foot * restOf(limb.end)});
    }
    if (posture.stands <= 0) return pose;

    // The hips: up off the knees that are on the floor, and down as far as the feet need
    std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    Real kneeling = 0, lifts = 0, room = 1e9;
    for (Leg& leg : legs) {
        const Vec3 hip = placeOf(bones, leg.limb->upper), knee = placeOf(bones, leg.limb->lower), ankle = placeOf(bones, leg.limb->end);
        const Real thigh = (knee - hip).length(), shin = (ankle - knee).length();
        // A foot too far off for that has the hips come down to it, but not to the floor: from there it is the foot that comes nearer
        constexpr Real kLow = 0.4, kStraight = 0.995;   // (of how long the leg is)
        const Real reach = kStraight * (thigh + shin), above = std::min(std::abs(hip.y - leg.ankle.y), kLow * reach);
        const Vec3 off(leg.ankle.x - hip.x, 0, leg.ankle.z - hip.z);
        const Real most = std::sqrt(reach * reach - above * above);
        if (off.length() > most) leg.ankle = leg.ankle + off * (most / off.length() - 1);
        room = std::min(room, legRoom(*leg.limb, bones, leg.ankle));
        if (leg.is->kneels <= kneeling) continue;   // (one that is leaving the floor carries nothing)
        constexpr Real kKnee = 0.034;   // (how tall: the middle of a knee is this far off what it kneels on)
        const Vec3 to = normalize(Vec3(hip.x - leg.ankle.x, 0, hip.z - leg.ankle.z) + Vec3(0, 0, 1e-6));
        // (how far on from the foot it is goes by how high the ground is there, and that by where it is)
        Vec3 on = leg.ankle;
        for (int nearer = 0; nearer < (floor == nullptr ? 1 : 3); ++nearer) {
            const Real high = kKnee * solid.tall + ground(on).under(on), rise = leg.ankle.y - high;
            on = Vec3(leg.ankle.x, high, leg.ankle.z) + to * std::sqrt(std::max(shin * shin - rise * rise, Real(0)));
        }
        const Real aside = Vec3(hip.x - on.x, 0, hip.z - on.z).lengthSquared();
        lifts = (on.y + std::sqrt(std::max(thigh * thigh - aside, Real(0))) - hip.y) * leg.is->kneels;
        kneeling = leg.is->kneels;
    }
    const Real flies = std::max(lifts - room, Real(0)) * posture.hop, shift = (std::min(lifts, room) + flies) * posture.stands;
    slideJoint(skeleton, limbs.hips, Vec3(0, shift, 0), pose);
    for (Leg& leg : legs) {
        leg.ankle.y += flies;
        const Vec3 is = placeOf(worldJointMatrices(skeleton, pose), leg.limb->end);
        bringEnd(limbs, *leg.limb, skeleton, is + (leg.ankle - is) * posture.stands, pose);
        turnTo(skeleton, leg.limb->end, leg.foot, pose);
    }
    // The hands, on the floor
    for (const Limb& limb : limbs.limbs) {
        if (limb.leg) continue;
        const Real out = placeOf(made, limb.upper).x >= hips.x ? 1 : -1;
        const Posture::Side& is = posture.side[out > 0 ? 0 : 1];
        Vec3 at;
        Real all = 0;
        for (size_t p = 0; p < is.reach.size(); ++p) {
            if (is.reach[p] <= 0) continue;
            const FallRules::Place& place = rules.places[p];
            at = at + Vec3(place.side * out, 0, place.ahead) * solid.tall * is.reach[p];
            all += is.reach[p];
        }
        if (all <= 0) continue;
        at = at / all;
        const Footing on = ground(at);
        layHand(limbs, limb, skeleton, Vec3(at.x, on.under(at), at.z), on.out, std::min(all, Real(1)) * posture.stands, pose);
        // A palm is turned over by the forearm, not at the wrist
        for (const SolidPiece& hand : solid.pieces) {
            if (hand.joint != limb.end || hand.parent < 0 || solid.pieces[static_cast<size_t>(hand.parent)].joint != limb.lower) continue;
            const std::vector<Quat> turns = jointTurns(skeleton, pose);
            const Quat &fore = turns[static_cast<size_t>(limb.lower)], &palm = turns[static_cast<size_t>(limb.end)];
            turnTo(skeleton, limb.lower, Quat::fromAxisAngle((fore * hand.middle).rotate(Vec3(1, 0, 0)), jointBend(hand, fore, palm).round) * fore, pose);
            turnTo(skeleton, limb.end, palm, pose);
        }
    }
    return pose;
}

Pose posturePose(const FallRules& rules, const Posture& posture, const SolidBody& solid, const LimbRig& limbs, const Skeleton& skeleton, const Floor* floor) {
    Pose pose = writtenPose(rules, posture, solid, limbs, skeleton, floor);
    const std::vector<Quat> written = jointTurns(skeleton, pose);
    std::vector<Quat> is;   // (each piece hangs from one before it)
    for (const SolidPiece& piece : solid.pieces) {
        const Quat& own = written[static_cast<size_t>(piece.joint)];
        if (piece.parent < 0) {
            is.push_back(own);
            continue;
        }
        const size_t parent = static_cast<size_t>(piece.parent);
        const Quat& above = written[static_cast<size_t>(solid.pieces[parent].joint)];
        is.push_back(withinRange(piece, is[parent], (is[parent] * above.inverse() * own).normalized()));
        turnTo(skeleton, piece.joint, is.back(), pose);
    }
    return pose;
}

}  // namespace anim
}  // namespace engine
