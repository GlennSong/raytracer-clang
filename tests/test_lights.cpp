// THE ONE LIGHT SYSTEM (ADR-0362): lights.lua reads into kinds and pools (and a broken file is refused), and the one
// picker chooses as every producer used to on its own -- per pool the player's own first, then the nearest in reach
// up to the count, a car's lamps together, the set fading toward its moving edge, the dusk ramp on the kinds that
// ride it, a kind with no pool always lit.

#include "test_framework.h"
#include "../src/engine/lights/light_picker.h"
#include "../src/engine/lights/probe_sites.h"
#include "model_scene.h"   // the probes stand along a road model's streets
#include "../src/engine/procgen/city/road_network.h"
#include "../src/engine/components.h"   // drawClassName
#include "../src/engine/scripting/lights_lua.h"
#include "../src/engine/glsl_shared.h"   // lamp_shadows.glsl, the text the GPU runs (ADR-0667)
#include <cmath>
#include <fstream>
#include <sstream>

using namespace engine;

namespace {
std::string readLightsFile() {
    std::ifstream f(std::string(RT_SOURCE_DIR) + "/assets/scripts/lights.lua");
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}
// a small book: lamp (point, pool street: 3 within 100, fading), head (spot, pool cars: 2 groups), torch (no pool)
LightBook testBook() {
    LightBook b;
    b.pools.push_back({"street", 3, 100.0f, true, false});
    b.pools.push_back({"cars", 2, 0.0f, false, true});
    LightKind lamp;
    lamp.name = "lamp"; lamp.intensity = 10.0f; lamp.range = 30.0f; lamp.dusk = true; lamp.pool = 0;
    lamp.offset = Vec3(0, -0.5, 0);
    LightKind head;
    head.name = "head"; head.spot = true; head.intensity = 20.0f; head.inner = 0.3f; head.outer = 0.5f; head.pool = 1;
    LightKind torch;
    torch.name = "torch"; torch.spot = true; torch.intensity = 100.0f;
    b.kinds = {lamp, head, torch};
    return b;
}
LightCandidate at(int kind, Real x, uint32_t group = 0, bool mine = false) {
    LightCandidate c;
    c.kind = kind;
    c.position = Vec3(x, 0, 0);
    c.group = group;
    c.mine = mine;
    return c;
}
}  // namespace

TEST_CASE(lights_lua_reads_every_kind_the_producers_name) {
    LightBook book;
    std::string err;
    CHECK(loadLightsSource(readLightsFile(), book, &err));
    if (!err.empty()) std::printf("    %s\n", err.c_str());
    for (const char* name : {"street_lamp", "station_lamp", "headlight", "flashlight", "room_panel", "room_round",
                             "room_pendant", "cab", "beacon"})
        CHECK(book.kind(name) >= 0);
    // the street pool's defaults are the ones the render system kept (20 within 160 m), the headlights' 3 cars
    const int street = book.pool("street"), heads = book.pool("headlights"), beacons = book.pool("beacons");
    CHECK(street >= 0 && heads >= 0 && beacons >= 0);
    if (street >= 0) CHECK(book.pools[static_cast<std::size_t>(street)].count == 20 && book.pools[static_cast<std::size_t>(street)].within == 160.0f);
    if (heads >= 0) CHECK(book.pools[static_cast<std::size_t>(heads)].count == 3 && book.pools[static_cast<std::size_t>(heads)].groups);
    const LightKind& hl = book.kinds[static_cast<std::size_t>(book.kind("headlight"))];
    CHECK(hl.spot && hl.intensity == 22.0f && hl.range == 45.0f);
}

TEST_CASE(lights_lua_refuses_a_broken_file) {
    LightBook book;
    std::string err;
    CHECK(!loadLightsSource("return { kinds = { x = { type = 'beam' } } }", book, &err));
    CHECK(!err.empty());
    CHECK(!loadLightsSource("return { kinds = { x = { type = 'point', pool = 'nowhere' } } }", book, &err));
    CHECK(!loadLightsSource("return { kinds = { x = { type = 'spot', cone = { 0.5, 0.3 } } } }", book, &err));
    CHECK(book.kinds.empty());   // untouched
}

TEST_CASE(light_picker_keeps_the_nearest_in_reach_up_to_the_count) {
    const LightBook b = testBook();
    std::vector<LightCandidate> c = {at(0, 90), at(0, 10), at(0, 150), at(0, 30), at(0, 60), at(0, 20)};
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, c, Vec3(0, 0, 0), 1.0f, pts, sps);
    // 150 is out of reach; of the five in reach the nearest three (10, 20, 30); the 30 is the moving edge, so dark
    CHECK(pts.size() == 2);
    for (const PointLight& p : pts) CHECK(p.position.x == 10.0 || p.position.x == 20.0);
    for (const PointLight& p : pts) CHECK(std::fabs(p.position.y - (-0.5)) < 1e-9);   // the kind's offset
    CHECK(sps.empty());
}

TEST_CASE(light_picker_fades_the_set_toward_its_edge) {
    CHECK(lightEdgeFade(10.0f, 100.0f) == 1.0f);
    CHECK(lightEdgeFade(75.0f, 100.0f) == 1.0f);
    CHECK(lightEdgeFade(100.0f, 100.0f) == 0.0f);
    const float mid = lightEdgeFade(87.5f, 100.0f);
    CHECK(mid > 0.45f && mid < 0.55f);
    CHECK(lightEdgeFade(5000.0f, 0.0f) == 1.0f);   // no edge: no fade
    // under the count, the reach is the edge: a lamp at 90 of 100 is part faded
    const LightBook b = testBook();
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, {at(0, 90)}, Vec3(0, 0, 0), 1.0f, pts, sps);
    CHECK(pts.size() == 1);
    if (!pts.empty()) CHECK(pts[0].intensity > 0.0f && pts[0].intensity < 10.0f);
}

// A ROOM LIGHT KEEPS ITS WHOLE BOX (ADR-0365, ADR-0657): the picker hands its box, floor AND ceiling, to the PointLight,
// and the GPU's type word carries the box's height in its fraction (roomLightType) -- still type 3 -- so the shader can
// stop the light at the ceiling: a ground-floor panel no longer lights the walls of the room above
TEST_CASE(a_room_light_keeps_its_box_floor_and_ceiling_to_the_gpu) {
    const LightBook b = testBook();
    LightCandidate c = at(0, 10);
    c.roomBox = true;
    c.boxHalfU = 3.0f; c.boxHalfV = 2.5f; c.boxFloorY = 5.54f; c.boxCeilY = 9.30f;
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, {c}, Vec3(0, 0, 0), 1.0f, pts, sps);
    CHECK(pts.size() == 1);
    if (pts.empty()) return;
    CHECK(pts[0].roomBox);
    CHECK_APPROX(pts[0].boxCeilY, 9.30f, 1e-6);
    const float t = roomLightType(pts[0].boxFloorY, pts[0].boxCeilY);
    CHECK(static_cast<int>(t) == 3);
    CHECK_APPROX((t - std::floor(t)) * 64.0f, 9.30f - 5.54f, 1e-4);
    CHECK(roomLightType(5.0f, 5.0f) == 3.0f);   // no top: plain 3, the shader clips no height
    CHECK(static_cast<int>(roomLightType(0.0f, 200.0f)) == 3);   // (a hall's height is capped below 64 m)
}

TEST_CASE(light_picker_takes_a_cars_lamps_together_and_the_players_first) {
    const LightBook b = testBook();
    // three cars (two lamps each) at 5, 40 and 80 m; the player's own is the farthest
    std::vector<LightCandidate> c = {at(1, 5, 7), at(1, 6, 7), at(1, 40, 8), at(1, 41, 8), at(1, 80, 9, true), at(1, 81, 9, true)};
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, c, Vec3(0, 0, 0), 0.0f, pts, sps);
    // two cars: the player's (first, whatever its distance) and the nearest; both lamps of each; not dusk-gated
    CHECK(sps.size() == 4);
    int mine = 0, near = 0;
    for (const SpotLight& s : sps) {
        if (s.position.x >= 80.0) ++mine;
        if (s.position.x <= 6.0) ++near;
        CHECK(s.intensity == 20.0f);   // the pool does not fade
    }
    CHECK(mine == 2 && near == 2);
    CHECK(pts.empty());
}

TEST_CASE(light_picker_lights_a_pool_less_kind_always_and_rides_the_dusk) {
    const LightBook b = testBook();
    std::vector<LightCandidate> c = {at(2, 5000, 0, true), at(0, 10)};
    c[0].range = 12.0f;
    c[1].scale = 0.5f;
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, c, Vec3(0, 0, 0), 0.5f, pts, sps);
    CHECK(sps.size() == 1);
    if (!sps.empty()) CHECK(sps[0].range == 12.0f && sps[0].intensity == 100.0f);   // its own range; no dusk
    CHECK(pts.size() == 1);
    if (!pts.empty()) CHECK(std::fabs(pts[0].intensity - 10.0f * 0.5f * 0.5f) < 1e-5f);   // scale x dusk
    // by day the dusk kinds come out dark and are left out
    pts.clear();
    sps.clear();
    pickLights(b, b.pools, c, Vec3(0, 0, 0), 0.0f, pts, sps);
    CHECK(pts.empty() && sps.size() == 1);
}

TEST_CASE(light_picker_trims_to_the_renderers_capacity_by_importance) {
    const LightBook b = testBook();
    std::vector<LightPool> pools = b.pools;
    pools[0].count = 100;   // the street pool would light all of them
    std::vector<LightCandidate> c;
    for (int i = 0; i < 10; ++i) c.push_back(at(0, 5 + 8 * i));   // lamps at 5, 13, .. 77 m
    c.push_back(at(2, 300, 0, true));                               // the player's torch, far off: still kept
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, pools, c, Vec3(0, 0, 0), 1.0f, pts, sps, 4);
    CHECK(pts.size() + sps.size() == 4);
    CHECK(sps.size() == 1);   // the player's own first
    for (const PointLight& p : pts) CHECK(p.position.x <= 21.0);   // then the brightest where the camera is: the nearest
    CHECK(lightImportance(10.0f, 30.0f, 31.0f) == 0.0f);          // past its reach it lights nothing here
    CHECK(lightImportance(10.0f, 30.0f, 0.2f) == 10.0f);          // nearer than a metre counts as one
}

TEST_CASE(lights_lua_gives_every_pool_a_many_light_budget) {
    LightBook book;
    std::string err;
    CHECK(loadLightsSource(readLightsFile(), book, &err));
    for (const LightPool& p : book.pools) {
        CHECK(p.hasMany);
        CHECK(p.manyCount >= p.count);   // a clustered renderer never lights fewer than a forward one
    }
    for (const char* name : {"tail_light", "brake_light"}) CHECK(book.kind(name) >= 0);
    // the reflection probes' rules (ADR-0374) are read, and sane
    CHECK(book.probes.spacing >= 5.0 && book.probes.height > 0.0 && book.probes.above > 0.0);
    LightBook bad;
    CHECK(!loadLightsSource("return { probes = { spacing = 1 } }", bad, &err));
    // the ray-traced reflections' rules (ADR-0376): read, every hit a draw class's name, the memory share bounded
    CHECK(book.raytrace.near > 0.0 && book.raytrace.fade <= book.raytrace.near);
    CHECK(book.raytrace.memoryShare > 0.0 && book.raytrace.memoryShare <= 0.5);
    CHECK(!book.raytrace.hits.empty());
    for (const std::string& h : book.raytrace.hits) {
        bool known = false;
        for (int c = 0; c < static_cast<int>(DrawClass::Count); ++c)
            known = known || (drawClassName(static_cast<DrawClass>(c)) && h == drawClassName(static_cast<DrawClass>(c)));
        CHECK(known);
    }
    CHECK(!loadLightsSource("return { raytrace = { memory_share = 0.9 } }", bad, &err));
}

// THE REFLECTION PROBES' SITES (ADR-0374): along a street every `spacing` metres at `height` over the carriageway (a
// deck's own height when it is one), one site where two streets meet, and each box holding its stretch of street and
// the frontages either side.
TEST_CASE(probe_sites_line_the_streets) {
    // a 4-way cross of 200 m arms, built as a level's roads are (model_scene.h; #306: the street map it was laid along
    // went), its sites along each street's centre line at the height the model draws the street's road
    // (RoadModel::streetHeightAt: on a deck, the deck), not the caller's `ground` (2 m here, the drawn road elsewhere)
    const citytest::ModelScene& s = citytest::crossScene(200);
    const ProbeGroundFn ground = [](double, double) { return 2.0; };
    const double drawn = s.model->laneLevel.heightAt(engine::PathId(0), 0);
    std::printf("    the road drawn at %.3f m, the ground the caller gives 2 m\n", drawn);
    CHECK(std::fabs(drawn - 2.0) > 1.0);   // (so the test tells the two apart)
    ProbeRules rules;
    std::vector<ProbeSite> sites;
    placeProbeSites(*s.model, ground, rules, sites);
    CHECK(sites.size() >= 4u * static_cast<std::size_t>(std::max(1.0, std::floor(150.0 / std::max(rules.spacing, 5.0)))));
    for (const ProbeSite& p : sites) {
        CHECK(p.boxMin.x < p.position.x && p.position.x < p.boxMax.x);
        CHECK(p.boxMin.z < p.position.z && p.position.z < p.boxMax.z);
        CHECK(std::fabs(p.position.y - (drawn + rules.height)) < 1e-6);   // on the drawn road
    }
    // merged at the junction: no two sites closer than `merge`
    const double merge = std::max(rules.merge, 1.0);
    int tooClose = 0;
    for (std::size_t i = 0; i < sites.size(); ++i)
        for (std::size_t k = i + 1; k < sites.size(); ++k) {
            const Vec3 d = sites[i].position - sites[k].position;
            tooClose += d.x * d.x + d.z * d.z < merge * merge ? 1 : 0;
        }
    CHECK(tooClose == 0);
}

// THE NEAREST 64, STABLY (ADR-0374): a slot keeps its probe while it stays near (within the hysteresis past the
// nearest set's edge), so walking down a street re-captures only the probes it passes.
TEST_CASE(probe_residency_is_the_nearest_and_keeps_its_slots) {
    std::vector<ProbeSite> sites;
    for (int i = 0; i < 100; ++i) {
        ProbeSite s;
        s.position = Vec3(i * 40.0, 5.0, 0.0);
        sites.push_back(s);
    }
    std::vector<int> resident(8, -1);
    CHECK(pickResidentProbes(sites, Vec3(0, 0, 0), 15.0, resident));
    for (int r : resident) CHECK(r >= 0 && r < 8);   // the nearest 8
    CHECK(!pickResidentProbes(sites, Vec3(0, 0, 0), 15.0, resident));   // nothing moved: nothing changes
    const std::vector<int> before = resident;
    // a little way on: the edge moves 10 m, inside the hysteresis -- still nothing changes
    CHECK(!pickResidentProbes(sites, Vec3(10, 0, 0), 15.0, resident));
    // 300 m on: the four farthest behind leave, the four new ones ahead take their slots; the rest keep theirs
    CHECK(pickResidentProbes(sites, Vec3(300, 0, 0), 15.0, resident));
    int kept = 0;
    for (std::size_t i = 0; i < resident.size(); ++i) {
        CHECK(resident[i] >= 0);
        if (resident[i] == before[i]) ++kept;
        const double d = std::fabs(sites[static_cast<std::size_t>(resident[i])].position.x - 300.0);
        CHECK(d <= 140.0 + 1e-9);   // all eight now the nearest (20, 60, 100, 140 m either side)
    }
    CHECK(kept == 4);
    // the level's sites gone: every slot empties
    std::vector<ProbeSite> none;
    CHECK(pickResidentProbes(none, Vec3(0, 0, 0), 15.0, resident));
    for (int r : resident) CHECK(r == -1);
}

// A STOREY'S PROBES (ADR-0380): a grid over the footprint (an oriented box), one probe a cell at its height over the
// floor, each box the cell's from floor to ceiling, every one marked indoor -- and a footprint smaller than a cell
// still gets one.
TEST_CASE(storey_probes_grid_the_floor) {
    const Vec2 axis[2] = {Vec2(1, 0), Vec2(0, 1)};
    const Real half[2] = {20, 12};
    std::vector<ProbeSite> s;
    placeStoreyProbeSites(Vec2(100, 50), axis, half, 30.0, 34.0, 8.0, 1.6, s);
    CHECK(s.size() == 5u * 3u);   // 40 m / 8 = 5 across, 24 m / 8 = 3 deep
    for (const ProbeSite& p : s) {
        CHECK(p.indoor);
        CHECK(std::fabs(p.position.y - 31.6) < 1e-9);
        CHECK(p.boxMin.y < 30.0 && p.boxMax.y > 34.0);
        CHECK(p.position.x > 80.0 && p.position.x < 120.0 && p.position.z > 38.0 && p.position.z < 62.0);
        CHECK(p.boxMin.x < p.position.x && p.position.x < p.boxMax.x);
    }
    // turned 45 degrees: the boxes are the turned cells' bounds, still holding their probes
    const Real r = std::sqrt(0.5);
    const Vec2 turned[2] = {Vec2(r, r), Vec2(-r, r)};
    std::vector<ProbeSite> t;
    placeStoreyProbeSites(Vec2(0, 0), turned, half, 0.0, 3.5, 8.0, 1.6, t);
    CHECK(t.size() == 15u);
    for (const ProbeSite& p : t) CHECK(p.boxMin.z < p.position.z && p.position.z < p.boxMax.z);
    // smaller than a cell: one, in the middle; a low ceiling keeps it under the ceiling
    const Real tiny[2] = {2, 1.5};
    std::vector<ProbeSite> u;
    placeStoreyProbeSites(Vec2(5, 5), axis, tiny, 10.0, 11.5, 8.0, 1.6, u);
    CHECK(u.size() == 1u);
    CHECK(u[0].position.y <= 11.5 - 0.3 + 1e-9);
}

// THE SUN THROUGH GLASS (ADR-0658): which surfaces leave the depth cascades for the glass map -- a pane, a lens, a bulb's
// glass; never an opaque surface, water (its bed keeps the sea's rule), rain, a sprite or a fully clear surface
TEST_CASE(a_pane_casts_into_the_glass_map_and_water_and_sprites_do_not) {
    using M = RenderMaterial;
    CHECK(M::castsGlassShadow(0.18f, 0));                                    // an interior's clear pane
    CHECK(M::castsGlassShadow(0.75f, M::surfaceBits(M::Surface::None)));    // a storefront's
    CHECK(!M::castsGlassShadow(1.0f, 0));                                    // a wall
    CHECK(!M::castsGlassShadow(0.0f, 0));                                    // nothing to cast
    CHECK(!M::castsGlassShadow(0.84f, M::surfaceBits(M::Surface::River)));
    CHECK(!M::castsGlassShadow(0.6f, M::surfaceBits(M::Surface::Water)));
    CHECK(!M::castsGlassShadow(0.98f, M::surfaceBits(M::Surface::RainSheet)));
    CHECK(!M::castsGlassShadow(0.98f, M::surfaceBits(M::Surface::RainDrop)));
    CHECK(!M::castsGlassShadow(0.55f, M::FLAG_ALPHA_FROM_MAP));             // a glow sprite
}

// LAMP SHADOWS AS DATA (ADR-0667): lights.lua says which kinds cast them and how big their glowing part is; the street's
// and the rooms' lamps do, the small glows do not; the picker hands the size to the renderer's light, 0 for a kind
// that casts none; a size, a lamp count or a lamp share out of range is refused
TEST_CASE(lamp_shadows_are_a_kinds_data_and_reach_the_light) {
    LightBook book;
    std::string err;
    CHECK(loadLightsSource(readLightsFile(), book, &err));
    for (const char* name : {"street_lamp", "room_panel", "room_round", "room_pendant", "headlight"}) {
        const int k = book.kind(name);
        CHECK(k >= 0);
        if (k >= 0) CHECK(book.kinds[static_cast<std::size_t>(k)].shadow && book.kinds[static_cast<std::size_t>(k)].size > 0.0f);
    }
    for (const char* name : {"tail_light", "brake_light", "beacon", "lightning"}) {
        const int k = book.kind(name);
        CHECK(k >= 0);
        if (k >= 0) CHECK(!book.kinds[static_cast<std::size_t>(k)].shadow);
    }
    CHECK(book.raytrace.lamps >= 1 && book.raytrace.lamps <= 4);
    CHECK(book.raytrace.lampShare > 0.0 && book.raytrace.lampShare < 1.0);
    CHECK(!loadLightsSource("return { kinds = { x = { type = 'point', shadow = true, size = 0 } } }", book, &err));
    CHECK(!loadLightsSource("return { raytrace = { lamps = 5 }, kinds = { x = { type = 'point' } } }", book, &err));
    CHECK(!loadLightsSource("return { raytrace = { lamp_share = 1.5 }, kinds = { x = { type = 'point' } } }", book, &err));

    LightBook b = testBook();
    b.kinds[0].shadow = true;
    b.kinds[0].size = 0.25f;   // the lamp casts; the head (a spot) does not
    std::vector<PointLight> pts;
    std::vector<SpotLight> sps;
    pickLights(b, b.pools, {at(0, 10), at(1, 5, 7)}, Vec3(0, 0, 0), 1.0f, pts, sps);
    CHECK(pts.size() == 1 && sps.size() == 1);
    if (!pts.empty()) CHECK(pts[0].shadowSize == 0.25f);
    if (!sps.empty()) CHECK(sps[0].shadowSize == 0.0f);
}

// THE PICK'S RANKING (lamp_shadows.glsl lampWeight, the very text lamp_shadow.comp runs): a pixel traces its strongest
// lamps, so the ranking must put a near lamp over a far one of the same kind, a bright one over a dim one at the same
// distance, nothing behind the surface, outside its cone or room (the gate), or past its range; and it falls off as the
// lighting does (lampFalloff is lighting_common's distanceAttenuation)
TEST_CASE(lamp_shadow_pick_ranks_the_lamps_by_their_light_here) {
    using namespace engine::glsl;
    CHECK(lampWeight(48.0f, 34.0f, 3.0f, 1.0f, 1.0f) > lampWeight(48.0f, 34.0f, 9.0f, 1.0f, 1.0f));
    CHECK(lampWeight(48.0f, 34.0f, 6.0f, 1.0f, 1.0f) > lampWeight(5.0f, 34.0f, 6.0f, 1.0f, 1.0f));
    CHECK(lampWeight(48.0f, 34.0f, 6.0f, 0.9f, 1.0f) > lampWeight(48.0f, 34.0f, 6.0f, 0.2f, 1.0f));
    CHECK(lampWeight(48.0f, 34.0f, 6.0f, -0.5f, 1.0f) == 0.0f);   // behind the surface
    CHECK(lampWeight(48.0f, 34.0f, 6.0f, 1.0f, 0.0f) == 0.0f);    // outside its cone / its room
    CHECK(lampWeight(48.0f, 34.0f, 34.0f, 1.0f, 1.0f) == 0.0f);   // at its range: the window has closed
    CHECK_APPROX(lampFalloff(2.0f, 1000.0f, 0.0f), 0.25f, 1e-4);   // inverse square well inside the range
    CHECK_APPROX(lampFalloff(0.1f, 1000.0f, 0.3f), 1.0f / 0.09f, 1e-2);   // ...from no nearer than the min distance
    // at the edge of its picked lamps, a dim near lamp can lose to a bright far one -- the ranking is light, not distance
    CHECK(lampWeight(4.5f, 6.0f, 1.0f, 1.0f, 1.0f) < lampWeight(160.0f, 90.0f, 5.0f, 1.0f, 1.0f));
}

// THE MASK'S SLOTS (lamp_shadows.glsl): a lamp's index and visibility survive the packing; a lamp the pixel did not
// trace, and an empty slot, read fully lit; each of the four slots is found; and the per-frame dither makes the
// fifteenths come out exact on average, so a fade toward the near scene's edge has no steps
TEST_CASE(lamp_shadow_mask_slots_pack_and_find_each_lamp) {
    using namespace engine::glsl;
    const uint a = lampSlotPack(7u, 0.0f, 0.5f), b = lampSlotPack(4000u, 1.0f, 0.5f), c = lampSlotPack(12u, 0.4f, 0.0f),
               d = lampSlotPack(300u, 1.0f, 0.99f);
    CHECK(lampSlotIndex(a) == 7u && lampSlotVisibility(a) == 0.0f);
    CHECK(lampSlotIndex(b) == 4000u && lampSlotVisibility(b) == 1.0f);
    CHECK(lampSlotIndex(d) == 300u && lampSlotVisibility(d) == 1.0f);   // (never past 15 fifteenths)
    const uint lo = a | (b << 16u), hi = c | (d << 16u);
    CHECK(lampShadowLookup(lo, hi, 7u) == 0.0f);
    CHECK(lampShadowLookup(lo, hi, 4000u) == 1.0f);
    CHECK_APPROX(lampShadowLookup(lo, hi, 12u), 6.0f / 15.0f, 1e-6);
    CHECK(lampShadowLookup(lo, hi, 300u) == 1.0f);
    CHECK(lampShadowLookup(lo, hi, 8u) == 1.0f);   // a lamp it did not trace: unshadowed
    const uint empty = LAMP_SLOT_EMPTY | (LAMP_SLOT_EMPTY << 16u);
    CHECK(lampShadowLookup(empty, empty, 0u) == 1.0f && lampShadowLookup(empty, empty, 4095u) == 1.0f);
    for (const float v : {0.0f, 0.13f, 0.5f, 0.77f, 1.0f}) {
        double sum = 0.0;
        const int steps = 1000;
        for (int k = 0; k < steps; ++k) sum += lampSlotVisibility(lampSlotPack(1u, v, (static_cast<float>(k) + 0.5f) / steps));
        CHECK_APPROX(sum / steps, v, 2e-3);
    }
}
