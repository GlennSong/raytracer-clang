#include "people_lua.h"

#include <algorithm>

#include "../../../engine/scripting/lua_helpers.h"
#include "../../../engine/scripting/script_vm.h"

namespace engine {

namespace {

bool fail(std::string* err, const std::string& why) { if (err) *err = why; return false; }

// The { <name> = share } table at t[key], in the order of `names` (lua_next's order is not one); a name not in
// `names` is an error naming it.
bool shares(lua_State* L, int t, const char* key, const std::vector<std::string>& names,
            std::vector<std::pair<int, double>>& out, std::string& unknown) {
    out.clear();
    lua_getfield(L, t, key);
    if (!lua_istable(L, -1)) { lua_pop(L, 1); return true; }
    const int st = lua_gettop(L);
    for (std::size_t i = 0; i < names.size(); ++i) {
        const double s = numField(L, st, names[i].c_str(), 0);
        if (s > 0) out.push_back({static_cast<int>(i), s});
    }
    lua_pushnil(L);
    while (lua_next(L, st)) {
        lua_pop(L, 1);
        const std::string k = lua_type(L, -1) == LUA_TSTRING ? lua_tostring(L, -1) : "?";
        bool known = false;
        for (const std::string& n : names) known = known || n == k;
        if (!known && unknown.empty()) unknown = k;
    }
    lua_pop(L, 1);
    return unknown.empty();
}

// t[key] as { lo, hi } or one number for both; false when it is neither.
bool range(lua_State* L, int t, const char* key, int& lo, int& hi) {
    lua_getfield(L, t, key);
    bool ok = true;
    if (lua_isnumber(L, -1)) {
        lo = hi = static_cast<int>(lua_tointeger(L, -1));
    } else if (lua_istable(L, -1)) {
        lua_rawgeti(L, -1, 1);
        lua_rawgeti(L, -2, 2);
        ok = lua_isnumber(L, -2) && lua_isnumber(L, -1);
        if (ok) { lo = static_cast<int>(lua_tointeger(L, -2)); hi = static_cast<int>(lua_tointeger(L, -1)); }
        lua_pop(L, 2);
    } else {
        ok = false;
    }
    lua_pop(L, 1);
    return ok;
}

}  // namespace

bool loadPeopleCatalog(ScriptVM& vm, citysim::PeopleCatalog& out, std::string* err) {
    lua_State* L = luaState(vm);
    const int base = lua_gettop(L);
    auto bail = [&](const std::string& why) { lua_settop(L, base); return fail(err, "people.lua: " + why); };
    lua_getglobal(L, "people");
    if (!lua_istable(L, -1)) return bail("no global `people` table");
    const int pt = lua_gettop(L);
    citysim::PeopleCatalog c;

    // a section's table and its order list
    auto section = [&](const char* name, std::vector<std::string>& order) {
        lua_getfield(L, pt, name);
        if (!lua_istable(L, -1)) return false;
        order = stringsField(L, lua_gettop(L), "order");
        return !order.empty();
    };
    std::vector<std::string> stageNames, bandNames, typeNames;
    if (!section("stages", stageNames)) return bail("`people.stages` needs an order");
    for (const std::string& n : stageNames) {
        lua_getfield(L, -1, n.c_str());
        if (!lua_istable(L, -1)) return bail("stages." + n + ": not a table");
        const int t = lua_gettop(L);
        citysim::LifeStage s;
        s.name = n;
        s.job = boolField(L, t, "job", false);
        s.walks = boolField(L, t, "walks", false);
        s.beds = boolField(L, t, "beds", false);
        s.role = strField(L, t, "role");
        c.stages.push_back(s);
        lua_pop(L, 1);
    }
    lua_pop(L, 1);   // stages

    if (!section("bands", bandNames)) return bail("`people.bands` needs an order");
    for (const std::string& n : bandNames) {
        lua_getfield(L, -1, n.c_str());
        if (!lua_istable(L, -1)) return bail("bands." + n + ": not a table");
        const int t = lua_gettop(L);
        citysim::AgeBand b;
        b.name = n;
        if (!range(L, t, "ages", b.lo, b.hi)) return bail("bands." + n + ": ages = { lo, hi }");
        lua_getfield(L, t, "height");   // one number, or { at its youngest, at its oldest }
        if (lua_isnumber(L, -1)) {
            b.heightLo = b.heightHi = lua_tonumber(L, -1);
        } else if (lua_istable(L, -1)) {
            lua_rawgeti(L, -1, 1);
            lua_rawgeti(L, -2, 2);
            if (!lua_isnumber(L, -2) || !lua_isnumber(L, -1)) return bail("bands." + n + ": height = n or { lo, hi }");
            b.heightLo = lua_tonumber(L, -2);
            b.heightHi = lua_tonumber(L, -1);
            lua_pop(L, 2);
        }
        lua_pop(L, 1);
        lua_getfield(L, t, "pace");   // (ADR-0727) one number, or { at its youngest, at its oldest }
        if (lua_isnumber(L, -1)) {
            b.paceLo = b.paceHi = lua_tonumber(L, -1);
        } else if (lua_istable(L, -1)) {
            lua_rawgeti(L, -1, 1);
            lua_rawgeti(L, -2, 2);
            if (!lua_isnumber(L, -2) || !lua_isnumber(L, -1)) return bail("bands." + n + ": pace = n or { lo, hi }");
            b.paceLo = lua_tonumber(L, -2);
            b.paceHi = lua_tonumber(L, -1);
            lua_pop(L, 2);
        }
        lua_pop(L, 1);
        std::string unknown;
        if (!shares(L, t, "stages", stageNames, b.stages, unknown)) return bail("bands." + n + ": no stage `" + unknown + "`");
        c.bands.push_back(std::move(b));
        lua_pop(L, 1);
    }
    lua_pop(L, 1);   // bands

    // THE TIES (before the households, which name them)
    std::vector<std::string> tieNames;
    if (section("ties", tieNames)) {
        std::vector<std::string> others;
        for (const std::string& n : tieNames) {
            lua_getfield(L, -1, n.c_str());
            if (!lua_istable(L, -1)) return bail("ties." + n + ": not a table");
            const int t = lua_gettop(L);
            citysim::Tie tie;
            tie.name = n;
            tie.older = static_cast<int>(numField(L, t, "older", 0));
            others.push_back(strField(L, t, "other"));
            c.ties.push_back(tie);
            lua_pop(L, 1);
        }
        for (std::size_t i = 0; i < c.ties.size(); ++i) {
            c.ties[i].other = c.tie(others[i]);
            if (c.ties[i].other < 0) return bail("ties." + tieNames[i] + ": no tie `" + others[i] + "` for its other side");
        }
    }
    lua_pop(L, 1);   // ties

    if (!section("households", typeNames)) return bail("`people.households` needs an order");
    for (const std::string& n : typeNames) {
        lua_getfield(L, -1, n.c_str());
        if (!lua_istable(L, -1)) return bail("households." + n + ": not a table");
        const int t = lua_gettop(L);
        citysim::HouseholdType h;
        h.name = n;
        h.share = numField(L, t, "share", 0);
        if (!range(L, t, "beds", h.bedsLo, h.bedsHi)) return bail("households." + n + ": beds = { lo, hi }");
        lua_getfield(L, t, "members");
        if (lua_istable(L, -1)) {
            const lua_Integer m = luaL_len(L, -1);
            for (lua_Integer i = 1; i <= m; ++i) {
                lua_rawgeti(L, -1, i);
                if (!lua_istable(L, -1)) return bail("households." + n + ": a member group is not a table");
                const int g = lua_gettop(L);
                citysim::MemberGroup grp;
                if (!range(L, g, "count", grp.lo, grp.hi)) return bail("households." + n + ": count = n or { lo, hi }");
                grp.perBed = boolField(L, g, "per_bed", false);
                std::string unknown;
                if (!shares(L, g, "bands", bandNames, grp.bands, unknown)) return bail("households." + n + ": no band `" + unknown + "`");
                h.groups.push_back(std::move(grp));
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);   // members
        // its ties: { from, "<tie>", to } -- group `from` is the <tie> of group `to` (groups count from 1)
        lua_getfield(L, t, "ties");
        if (lua_istable(L, -1)) {
            const lua_Integer m = luaL_len(L, -1);
            for (lua_Integer i = 1; i <= m; ++i) {
                lua_rawgeti(L, -1, i);
                if (!lua_istable(L, -1)) return bail("households." + n + ": a tie is not { from, \"<tie>\", to }");
                lua_rawgeti(L, -1, 1);
                lua_rawgeti(L, -2, 2);
                lua_rawgeti(L, -3, 3);
                if (!lua_isnumber(L, -3) || !lua_isstring(L, -2) || !lua_isnumber(L, -1))
                    return bail("households." + n + ": a tie is not { from, \"<tie>\", to }");
                citysim::HouseholdTie ht;
                ht.from = static_cast<int>(lua_tointeger(L, -3)) - 1;
                ht.to = static_cast<int>(lua_tointeger(L, -1)) - 1;
                const std::string tn = lua_tostring(L, -2);
                ht.tie = c.tie(tn);
                if (ht.tie < 0) return bail("households." + n + ": no tie `" + tn + "`");
                h.ties.push_back(ht);
                lua_pop(L, 4);
            }
        }
        lua_pop(L, 1);   // ties
        c.households.push_back(std::move(h));
        lua_pop(L, 1);
    }
    lua_pop(L, 1);   // households

    lua_getfield(L, pt, "halls");
    if (lua_istable(L, -1)) {
        const int t = lua_gettop(L);
        c.hallBand = c.band(strField(L, t, "band"));
        c.hallStage = c.stage(strField(L, t, "stage"));
        c.hallShare = numField(L, t, "share_of_walkers", c.hallShare);
    }
    lua_pop(L, 1);   // halls
    {
        std::string unknown;
        if (!shares(L, pt, "lodgers", bandNames, c.lodgers, unknown)) return bail("lodgers: no band `" + unknown + "`");
    }
    // people.dodge (optional): getting out of a car's way (ADR-0355)
    lua_getfield(L, pt, "dodge");
    if (lua_istable(L, -1)) {
        const int d = lua_gettop(L);
        engine::DodgeTuning& k = c.dodge;
        k.lookahead = numField(L, d, "lookahead", k.lookahead);
        k.clearance = numField(L, d, "clearance", k.clearance);
        k.minSpeed = numField(L, d, "min_speed", k.minSpeed);
        k.reactionLo = numField(L, d, "reaction_lo", k.reactionLo);
        k.reactionHi = numField(L, d, "reaction_hi", k.reactionHi);
        k.freezeShare = numField(L, d, "freeze", k.freezeShare);
        k.sprintLo = numField(L, d, "sprint_lo", k.sprintLo);
        k.sprintHi = numField(L, d, "sprint_hi", k.sprintHi);
        k.sprintFor = numField(L, d, "sprint_for", k.sprintFor);
        k.diveBelow = numField(L, d, "dive_below", k.diveBelow);
        k.diveBoost = numField(L, d, "dive_boost", k.diveBoost);
        k.diveFor = numField(L, d, "dive_for", k.diveFor);
        k.knockSpeed = numField(L, d, "knock_speed", k.knockSpeed);
        k.throwCap = numField(L, d, "throw_cap", k.throwCap);
    }
    lua_pop(L, 1);
    // people.crossing (optional): crossing the road at a crosswalk (ADR-0452)
    lua_getfield(L, pt, "crossing");
    if (lua_istable(L, -1)) {
        const int d = lua_gettop(L);
        citysim::CrossingTuning& k = c.crossing;
        k.walkSpeed = numField(L, d, "walk_speed", k.walkSpeed);
        k.startUpLo = numField(L, d, "start_up_lo", k.startUpLo);
        k.startUpHi = numField(L, d, "start_up_hi", k.startUpHi);
        k.bolderPerSecond = numField(L, d, "bolder_per_second", k.bolderPerSecond);
        k.bolderFloor = numField(L, d, "bolder_floor", k.bolderFloor);
        k.jaywalkGap = numField(L, d, "jaywalk_gap", k.jaywalkGap);
        k.jaywalkShare = numField(L, d, "jaywalk_share", k.jaywalkShare);
    }
    lua_pop(L, 1);
    // people.brain (optional): what the agent brain's people own and do (ADR-0490)
    lua_getfield(L, pt, "brain");
    if (lua_istable(L, -1)) {
        const int b = lua_gettop(L);
        citysim::BrainPeopleRules& k = c.brain;
        k.given = true;
        k.intent = strField(L, b, "intent");
        // brain.cars: by kind of home, each its shares (ADR-0573)
        lua_getfield(L, b, "cars");
        if (lua_istable(L, -1)) {
            const int ct = lua_gettop(L);
            for (lua_Integer i = 1;; ++i) {
                lua_rawgeti(L, ct, i);
                if (!lua_istable(L, -1)) { lua_pop(L, 1); break; }
                const int kind = lua_gettop(L);
                citysim::BrainPeopleRules::HomeCars hc;
                hc.home = strField(L, kind, "home");
                hc.mostDwellings = static_cast<int>(numField(L, kind, "most_dwellings", -1));
                lua_getfield(L, kind, "shares");
                if (lua_istable(L, -1)) {
                    const int st = lua_gettop(L);
                    for (lua_Integer j = 1;; ++j) {
                        lua_rawgeti(L, st, j);
                        if (!lua_istable(L, -1)) { lua_pop(L, 1); break; }
                        const int row = lua_gettop(L);
                        hc.cars.push_back({static_cast<int>(numField(L, row, "cars", 0)), numField(L, row, "share", 0)});
                        lua_pop(L, 1);
                    }
                }
                lua_pop(L, 1);
                k.cars.push_back(hc);
                lua_pop(L, 1);
            }
        }
        lua_pop(L, 1);
        lua_getfield(L, b, "roaming");   // brain.roaming (optional): cars with nobody in them, per home (ADR-0739)
        if (lua_istable(L, -1)) k.roamingPerHome = numField(L, lua_gettop(L), "per_home", k.roamingPerHome);
        lua_pop(L, 1);
        lua_getfield(L, b, "parking");
        if (lua_istable(L, -1)) {
            const int pk = lua_gettop(L);
            k.parkingReach = numField(L, pk, "reach", k.parkingReach);
            k.parkingLookedAt = static_cast<int>(numField(L, pk, "looked_at", k.parkingLookedAt));
            k.parkingResidentsShare = numField(L, pk, "residents_share", k.parkingResidentsShare);
            k.stallWalkDetour = numField(L, pk, "stall_walk_detour", k.stallWalkDetour);
            lua_getfield(L, pk, "manoeuvre");   // (ADR-0752)
            if (lua_istable(L, -1)) {
                const int mv = lua_gettop(L);
                citysim::BrainPeopleRules::Manoeuvre& m = k.manoeuvre;
                m.turnInSpeed = numField(L, mv, "turn_in_speed", m.turnInSpeed);
                m.backOutSpeed = numField(L, mv, "back_out_speed", m.backOutSpeed);
                m.deckAboveGround = numField(L, mv, "deck_above_ground", m.deckAboveGround);
                m.clear = numField(L, mv, "walker_clear", m.clear);
                m.carGap = numField(L, mv, "car_gap", m.carGap);
                m.doorwayNose = numField(L, mv, "doorway_nose", m.doorwayNose);
                m.doorReach = numField(L, mv, "door_reach", m.doorReach);
                m.giveWayAt = numField(L, mv, "give_way_at", m.giveWayAt);
                m.pullOutRoomBehind = numField(L, mv, "room_behind", m.pullOutRoomBehind);
                m.pullOutRoomAhead = numField(L, mv, "room_ahead", m.pullOutRoomAhead);
            }
            lua_pop(L, 1);
            lua_getfield(L, pk, "further");
            if (lua_istable(L, -1)) {
                k.parkingFurther.clear();
                const int n = static_cast<int>(lua_rawlen(L, -1));
                for (int i = 1; i <= n; ++i) {
                    lua_rawgeti(L, -1, i);
                    if (lua_isnumber(L, -1)) k.parkingFurther.push_back(lua_tonumber(L, -1));
                    lua_pop(L, 1);
                }
            }
            lua_pop(L, 1);
        }
        lua_pop(L, 1);
        lua_getfield(L, b, "outing");
        if (lua_istable(L, -1)) {
            k.outingHop = numField(L, lua_gettop(L), "hop_on_foot_m", k.outingHop);
            k.outingAtHome = numField(L, lua_gettop(L), "at_home_m", k.outingAtHome);
        }
        lua_pop(L, 1);
        if (k.outingHop <= 0 || k.outingAtHome <= 0) return bail("brain.outing: hop_on_foot_m and at_home_m must be above 0");
        lua_getfield(L, b, "traits");
        if (lua_istable(L, -1)) {
            const int tt = lua_gettop(L);
            lua_pushnil(L);
            while (lua_next(L, tt)) {
                if (lua_type(L, -2) == LUA_TSTRING && lua_isnumber(L, -1))
                    k.traits.push_back({lua_tostring(L, -2), lua_tonumber(L, -1)});
                lua_pop(L, 1);
            }
            // (lua_next's order is not one: by name)
            std::sort(k.traits.begin(), k.traits.end());
        }
        lua_pop(L, 1);
        for (const citysim::BrainPeopleRules::HomeCars& hc : k.cars) {
            if (hc.home.empty()) return bail("brain.cars: a kind of home with no `home` name");
            for (const std::pair<int, double>& row : hc.cars)
                if (row.first < 0 || row.second < 0) return bail("brain.cars." + hc.home + ": a row with fewer than 0 cars or a share under 0");
        }
        if (!k.cars.empty() && k.cars.back().mostDwellings >= 0) return bail("brain.cars: the last kind of home must take any (no most_dwellings)");
        if (k.parkingReach <= 0 || k.parkingLookedAt <= 0) return bail("brain.parking: reach and looked_at must be above 0");
        if (k.parkingResidentsShare < 0 || k.parkingResidentsShare > 1) return bail("brain.parking: residents_share must be 0..1");
        if (k.roamingPerHome < 0 || k.roamingPerHome > 1) return bail("brain.roaming: per_home must be 0..1");
        for (std::size_t i = 0; i < k.parkingFurther.size(); ++i)
            if (k.parkingFurther[i] <= (i == 0 ? k.parkingReach : k.parkingFurther[i - 1]))
                return bail("brain.parking.further: each ring must reach further than `reach` and the ring before it");
        if (k.intent.empty()) return bail("brain: no `intent`");
    }
    lua_pop(L, 1);
    lua_settop(L, base);
    if (const std::string wrong = c.check(); !wrong.empty()) return fail(err, "people.lua: " + wrong);
    out = std::move(c);
    return true;
}

}  // namespace engine
