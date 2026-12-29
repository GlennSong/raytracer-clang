#include "procgen/tree_recipe.h"
#include "../hash.h"   // hashCell, unit24
#include "level_params.h"
#include "procgen/terrain_weather.h"   // the weathered ground (ADR-0126)
#include "procgen/terrain_maps.h"      // its maps (ADR-0128)
#include "procgen/regrade.h"            // a town's patch of mountain levelled (ADR-0323)
#include "procgen/forest.h"            // its forest (ADR-0129)
#include "procgen/trails.h"            // its trails (ADR-0134)
#include "procgen/terrain_lod.h"   // kBakedCell0 (ADR-0095)

#include "procgen/erosion.h"
#include "procgen/ground_cover.h"
#include "procgen/hydrology.h"
#include "../log.h"
#include <chrono>
#include <map>
#include <mutex>
#include "procgen/noise.h"
#include "procgen/city/circulation.h"   // stairPlaceOf / liftBanksOf

using json = nlohmann::json;

namespace engine {

std::vector<std::vector<Vec2>> levelWaterKeepOut(const json& rootIn, double margin) {
    if (!rootIn.contains("terrain") || !rootIn["terrain"].is_object() || !rootIn["terrain"].contains("rivers")) return {};
    json root = rootIn;
    propagateWaterSeaLevel(root);   // the hydrology ends its rivers at the sea
    const TerrainParams p = readTerrainParams(root["terrain"]);
    return p.hydro ? p.hydro->corridorRings(margin) : std::vector<std::vector<Vec2>>{};
}

void propagateWaterSeaLevel(json& root) {
    if (!root.contains("water")) return;
    const json& w = root["water"];
    double sea = w.value("seaLevel", 0.0);
    // The terrain colours its coast by this same sea level (beach/rock/sea floor).
    if (root.contains("terrain") && root["terrain"].is_object() &&
        !root["terrain"].contains("seaLevel"))
        root["terrain"]["seaLevel"] = sea;
}

std::shared_ptr<const std::function<double(double, double)>> erodedForTerrain(const json& tj);

TerrainParams readTerrainParams(const json& t) {
    TerrainParams p;
    p.size        = t.value("size", p.size);
    p.resolution  = t.value("resolution", p.resolution);
    p.heightScale = t.value("heightScale", p.heightScale);
    p.noiseScale  = t.value("noiseScale", p.noiseScale);
    p.octaves     = t.value("octaves", p.octaves);
    p.warp        = t.value("warp", p.warp);
    p.mountainHeight = t.value("mountainHeight", p.mountainHeight);
    p.mountainScale  = t.value("mountainScale", p.mountainScale);
    p.mountainMaskScale = t.value("mountainMaskScale", p.mountainMaskScale);
    p.mountainMaskLo = t.value("mountainMaskLo", p.mountainMaskLo);
    p.mountainMaskHi = t.value("mountainMaskHi", p.mountainMaskHi);
    p.mountainAlongRange = t.value("mountainAlongRange", p.mountainAlongRange);
    p.tiltX = t.value("tiltX", p.tiltX);
    p.tiltZ = t.value("tiltZ", p.tiltZ);
    // AUTHORED flatten records (walkway-lab round): the height stack's record
    // types, written directly in the level instead of arriving only via the
    // road/lot passes — so an isolated scene can stage pads, ramps, and
    // priority overlaps one at a time and prove each against the mesh.
    //   {"type":"pad","poly":[[x,z],...],"y":H,"falloff":F,"priority":P}
    //   {"type":"ramp","a":[x,z],"b":[x,z],"ya":H,"yb":H,
    //    "halfWidth":W,"falloff":F,"priority":P}
    if (t.contains("flatten") && t["flatten"].is_array()) {
        for (const auto& f : t["flatten"]) {
            const std::string kind = f.value("type", std::string("pad"));
            TerrainFlatten r;
            if (kind == "ramp") {
                const auto& a = f["a"];
                const auto& b = f["b"];
                r = makeFlattenRamp(
                    Vec3(a[0].get<double>(), 0, a[1].get<double>()),
                    Vec3(b[0].get<double>(), 0, b[1].get<double>()),
                    f.value("ya", 0.0), f.value("yb", 0.0),
                    f.value("halfWidth", 4.0), f.value("falloff", 6.0));
            } else {
                std::vector<Vec3> poly;
                for (const auto& v : f.value("poly", json::array()))
                    if (v.is_array() && v.size() >= 2)
                        poly.push_back(Vec3(v[0].get<double>(), 0, v[1].get<double>()));
                if (poly.size() < 3) continue;
                r = makeFlattenPad(std::move(poly), f.value("y", 0.0),
                                   f.value("falloff", 6.0));
            }
            r.priority = f.value("priority", 0);
            p.flatten.push_back(std::move(r));
        }
    }
    p.seaLevel = t.value("seaLevel", p.seaLevel);   // loaders may override from the water block
    // The earthwork field's knobs (procgen/earthwork.h):
    //   "earthwork": { "enabled": true, "reach": 100, "cell": 4, "margin": 0 }
    if (t.contains("earthwork") && t["earthwork"].is_object()) {
        const auto& e = t["earthwork"];
        p.earthworkParams.enabled = e.value("enabled", p.earthworkParams.enabled);
        p.earthworkParams.reach = e.value("reach", p.earthworkParams.reach);
        p.earthworkParams.cell = e.value("cell", p.earthworkParams.cell);
        p.earthworkParams.margin = e.value("margin", p.earthworkParams.margin);
    }
    // RT_EARTHWORK=0|1 overrides the level for an A/B on the same file: the
    // bank census with and without the field, nothing else changed.
    if (const char* ov = std::getenv("RT_EARTHWORK"))
        p.earthworkParams.enabled = std::atoi(ov) != 0;
    p.snowLine = t.value("snowLine", p.snowLine);   // colour-band scaling
    p.rockLine = t.value("rockLine", p.rockLine);
    if (t.contains("rangeSpine") && t["rangeSpine"].is_array()) {
        std::vector<Vec3> ctl;
        for (const auto& pt : t["rangeSpine"])
            if (pt.is_array() && pt.size() >= 2)
                ctl.push_back(Vec3(pt[0].get<double>(), 0.0, pt[1].get<double>()));
        p.rangeSpine = sampleRangeSpine(ctl);
    }
    p.rangeWidth = t.value("rangeWidth", p.rangeWidth);
    p.rangeHeight = t.value("rangeHeight", p.rangeHeight);
    p.rangeVariation = t.value("rangeVariation", p.rangeVariation);
    if (t.contains("island") && t["island"].is_object()) {   // ADR-0105
        const json& il = t["island"];
        TerrainParams::Island& I = p.island;
        I.on = il.value("on", true);
        if (il.contains("center") && il["center"].is_array()) { I.cx = il["center"][0].get<double>(); I.cz = il["center"][1].get<double>(); }
        I.radius = il.value("radius", I.radius); I.aspect = il.value("aspect", I.aspect); I.angleDeg = il.value("angle", I.angleDeg);
        I.coastNoise = il.value("coastNoise", I.coastNoise); I.coastScale = il.value("coastScale", I.coastScale);
        if (il.contains("peninsula") && il["peninsula"].is_object()) {
            const json& pn = il["peninsula"];
            I.penDeg = pn.value("bearing", 0.0); I.penLength = pn.value("length", I.penLength); I.penWidth = pn.value("width", I.penWidth);
        }
        if (il.contains("cliffs") && il["cliffs"].is_object()) {
            const json& c = il["cliffs"];
            I.cliffFromDeg = c.value("from", 0.0); I.cliffToDeg = c.value("to", 0.0); I.cliffHeight = c.value("height", 0.0);
        }
        I.plainHeight = il.value("plainHeight", I.plainHeight); I.shelfDepth = il.value("shelfDepth", I.shelfDepth);
        if (il.contains("seabed") && il["seabed"].is_object()) {   // ADR-0631
            const json& sb = il["seabed"];
            TerrainParams::Island::Seabed& S = I.seabed;
            S.on = sb.value("on", true);
            S.shelfWidth = sb.value("shelfWidth", S.shelfWidth); S.slopeWidth = sb.value("slopeWidth", S.slopeWidth);
            S.oceanDepth = sb.value("oceanDepth", S.oceanDepth); S.faceSoft = sb.value("faceSoft", S.faceSoft);
            S.bars = sb.value("bars", S.bars); S.barFirst = sb.value("barFirst", S.barFirst); S.barGrowth = sb.value("barGrowth", S.barGrowth);
            S.barHeight = sb.value("barHeight", S.barHeight); S.barWidth = sb.value("barWidth", S.barWidth); S.barBreak = sb.value("barBreak", S.barBreak);
            S.reefCover = sb.value("reefCover", S.reefCover); S.reefScale = sb.value("reefScale", S.reefScale);
            S.reefTop = sb.value("reefTop", S.reefTop); S.reefFrom = sb.value("reefFrom", S.reefFrom); S.reefTo = sb.value("reefTo", S.reefTo);
        }
    }
    if (t.contains("range") && t["range"].is_object()) {
        const auto& r = t["range"];
        p.rangeRidges = buildRangeRidges(
            r.value("length", 60.0f), r.value("branchAngle", 38.0f),
            r.value("falloff", 0.55f), r.value("leaderFalloff", 0.92f),
            r.value("iterations", 5), r.value("height", 130.0f),
            r.value("depthFalloff", 0.62f), r.value("angleJitter", 12.0f),
            r.value("seed", 0u));
        p.rangeWidth = r.value("width", p.rangeWidth);
    }
    // THE GROUND-COVER MAP (procgen/ground_cover.h): "groundCover": {...} in the terrain block.
    // Its sea level is the terrain's (the water block's, via propagateWaterSeaLevel).
    if (t.contains("groundCover") && t["groundCover"].is_object()) {
        const json& g = t["groundCover"];
        GroundCoverParams gp;
        gp.seaLevel = p.seaLevel;
        gp.beachHeight = g.value("beachHeight", gp.beachHeight);
        gp.uplandHeight = g.value("uplandHeight", gp.uplandHeight);
        gp.mountainHeight = g.value("mountainHeight", gp.mountainHeight);
        gp.snowHeight = g.value("snowHeight", gp.snowHeight);
        gp.rockSlopeDeg = g.value("rockSlopeDeg", gp.rockSlopeDeg);
        gp.dirtPatches = g.value("dirtPatches", gp.dirtPatches);
        gp.seed = g.value("seed", gp.seed);
        auto col = [&](const char* key, Vec3& into) {
            if (g.contains(key) && g[key].is_array() && g[key].size() == 3)
                into = Vec3(g[key][0].get<double>(), g[key][1].get<double>(), g[key][2].get<double>());
        };
        col("grass", gp.grass); col("grassDry", gp.grassDry); col("dirt", gp.dirt);
        col("sand", gp.sand); col("rock", gp.rock); col("snow", gp.snow);
        if (g.contains("heath") && g["heath"].is_object()) {   // ADR-0331 (not in the lots' key: it only paints and plants)
            const json& hj = g["heath"];
            if (hj.contains("color") && hj["color"].is_array() && hj["color"].size() == 3)
                gp.heath = Vec3(hj["color"][0].get<double>(), hj["color"][1].get<double>(), hj["color"][2].get<double>());
            gp.heathPatches = hj.value("patches", 0.4);
            gp.heathFrom = hj.value("from", gp.heathFrom);
            gp.heathScale = hj.value("scale", gp.heathScale);
        }
        if (t.value("erode", false)) gp.maps = weatheredMapsFor(t);   // ADR-0128: nullptr unless weathered
        if (p.island.on && p.island.seabed.on) {   // ADR-0631: the seabed's reefs are rock
            const auto tp = std::make_shared<const TerrainParams>(p);
            const auto tn = std::make_shared<const Noise>(t.value("seed", 0u));   // (the terrain's own noise: its block's seed)
            gp.seabedReef = [tp, tn](double x, double z) { return seabedReefAt(*tp, *tn, x, z); };
        }
        if (t.contains("trails") && t["trails"].is_array())                 // ADR-0134: the hiking trails
            gp.trails = std::make_shared<const TrailNetwork>(TrailNetwork::fromJson(t["trails"]));
        if (t.contains("settled") && t["settled"].is_array()) {             // ADR-0313: a beach town's ground, not sand
            std::vector<std::vector<Vec2>> polys;
            for (const json& P : t["settled"]) {
                std::vector<Vec2> poly;
                for (const json& q : P) poly.push_back(Vec2(q[0].get<double>(), q[1].get<double>()));
                if (poly.size() >= 3) polys.push_back(std::move(poly));
            }
            if (!polys.empty()) gp.settled = std::make_shared<const SettledGround>(std::move(polys));
        }
        if (const std::vector<Regrade> rg = regradesFromJson(t); !rg.empty()) {   // ADR-0323: levelled ground, plain soil
            std::vector<std::vector<Vec2>> polys;
            for (const Regrade& g : rg) polys.push_back(g.outline);
            gp.levelled = std::make_shared<const SettledGround>(std::move(polys));
        }
        if (t.contains("forest") && t["forest"].is_object())                // ADR-0129: litter under the canopy
            gp.forest = std::make_shared<const ForestParams>(forestFromJson(t["forest"]));
        p.cover = std::make_shared<const GroundCover>(gp);
        p.coverWeights = g.value("layered", true);   // textured layers (the loader binds them) or a flat colour
    }
    // HYDROLOGY (procgen/hydrology.h, ADR-0099): "rivers": {...} in the terrain block. The network
    // is computed on the terrain's own base relief, once per process for a given terrain block
    // (readTerrainParams runs many times a load, and every copy shares the network).
    if (t.contains("rivers") && t["rivers"].is_object()) {
        static std::mutex memoMutex;
        static std::map<std::string, std::shared_ptr<const Hydrology>> memo;
        // the rivers run over the ground WITHOUT its regrades (ADR-0323): levelling a town's patch never moves a river
        json unlevelled = t;
        unlevelled.erase("regrade");
        const std::string key = unlevelled.dump();
        std::lock_guard<std::mutex> lock(memoMutex);
        auto it = memo.find(key);
        if (it == memo.end()) {
            const json& r = t["rivers"];
            HydroParams hp;
            hp.half = r.value("region", static_cast<double>(p.size)) * 0.5;
            hp.cell = r.value("cell", hp.cell);
            hp.seaLevel = p.seaLevel;
            hp.riverArea = r.value("riverArea", hp.riverArea);
            hp.widthMin = r.value("widthMin", hp.widthMin);
            hp.widthMax = r.value("widthMax", hp.widthMax);
            hp.widthK = r.value("widthK", hp.widthK);
            hp.widthVariation = r.value("widthVariation", hp.widthVariation);
            hp.depthMin = r.value("depthMin", hp.depthMin);
            hp.depthMax = r.value("depthMax", hp.depthMax);
            hp.depthK = r.value("depthK", hp.depthK);
            hp.bankSlope = r.value("bankSlope", hp.bankSlope);
            hp.incisionMin = r.value("incisionMin", hp.incisionMin);
            hp.incisionMax = r.value("incisionMax", hp.incisionMax);
            hp.incisionK = r.value("incisionK", hp.incisionK);
            hp.bankSteep = r.value("bankSteep", hp.bankSteep);
            hp.lakeMinArea = r.value("lakeMinArea", hp.lakeMinArea);
            hp.autoRivers = r.value("auto", hp.autoRivers);
            if (r.contains("courses") && r["courses"].is_array())
                for (const json& c : r["courses"]) {
                    HydroParams::Course course;
                    for (const json& q : c.value("points", json::array())) course.points.emplace_back(q[0].get<double>(), q[1].get<double>());
                    if (c.contains("width") && c["width"].is_array() && c["width"].size() == 2) {
                        course.width0 = c["width"][0].get<double>();
                        course.width1 = c["width"][1].get<double>();
                    }
                    course.meander = c.value("meander", course.meander);
                    course.rises = c.value("rises", course.rises);
                    hp.courses.push_back(std::move(course));
                }
            hp.lakeMinDepth = r.value("lakeMinDepth", hp.lakeMinDepth);
            TerrainParams base = p;   // the relief the water runs over: no flatten, no earthwork
            base.flatten.clear();
            base.earthwork.reset();
            base.hydro.reset();
            const Noise n(t.value("seed", 0u));
            const auto t0 = std::chrono::steady_clock::now();
            // the ground the water runs over: the ERODED relief when the terrain erodes (its valleys
            // are where the rivers belong), else the raw relief
            std::function<double(double, double)> over = [base, n](double x, double z) { return terrainBaseHeight(base, n, x, z); };
            if (t.value("erode", false))
                if (auto eb = erodedForTerrain(unlevelled)) over = [eb](double x, double z) { return (*eb)(x, z); };
            auto hy = Hydrology::build(over, hp);
            LOG_INFO << "[hydrology] " << hy->rivers().size() << " rivers, " << hy->lakes().size() << " lakes on a "
                     << hy->gridSize() << "^2 grid (" << hp.cell << " m) in "
                     << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
            it = memo.emplace(key, std::move(hy)).first;
        }
        p.hydro = it->second;
    }
    return p;
}

TreeParams readTreeParams(const json& ent, uint32_t& seedOut) {
    TreeParams tp;
    seedOut = 0;
    if (!ent.contains("tree")) return tp;
    const auto& j = ent["tree"];
    tp.iterations      = j.value("iterations", tp.iterations);
    tp.trunkLength     = j.value("trunkLength", tp.trunkLength);
    tp.lengthFalloff   = j.value("lengthFalloff", tp.lengthFalloff);
    tp.leaderFalloff   = j.value("leaderFalloff", tp.leaderFalloff);
    tp.branchAngle     = j.value("branchAngle", tp.branchAngle);
    tp.angleJitter     = j.value("angleJitter", tp.angleJitter);
    tp.branchesPerNode = j.value("branchesPerNode", tp.branchesPerNode);
    tp.phyllotaxis     = j.value("phyllotaxis", tp.phyllotaxis);
    tp.terminalFraction = j.value("terminalFraction", tp.terminalFraction);
    tp.terminalForks   = j.value("terminalForks", tp.terminalForks);
    tp.droop           = j.value("droop", tp.droop);
    tp.wander          = j.value("wander", tp.wander);
    tp.rootCount       = j.value("rootCount", tp.rootCount);
    tp.rootSpread      = j.value("rootSpread", tp.rootSpread);
    tp.leafClump       = j.value("leafClump", tp.leafClump);
    tp.maxLeafCards    = j.value("maxLeafCards", tp.maxLeafCards);
    tp.tipRadius       = j.value("tipRadius", tp.tipRadius);
    tp.pipeExponent    = j.value("pipeExponent", tp.pipeExponent);
    tp.radiusScale     = j.value("radiusScale", tp.radiusScale);
    tp.ringSegments    = j.value("ringSegments", tp.ringSegments);
    tp.leaves          = j.value("leaves", tp.leaves);
    tp.leafSize        = j.value("leafSize", tp.leafSize);
    tp.leavesPerTip    = j.value("leavesPerTip", tp.leavesPerTip);
    tp.leafThickness   = j.value("leafThickness", tp.leafThickness);
    for (const std::string& name : treeParamNames())   // every knob by its name, the gnarl's too (tree_recipe.h)
        if (j.contains(name) && (j[name].is_number() || j[name].is_boolean()))
            setTreeParam(tp, name, j[name].is_boolean() ? (j[name].get<bool>() ? 1.0 : 0.0) : j[name].get<double>());
    tp.barkColor       = parseVec3(j.value("barkColor", json()), tp.barkColor);
    tp.leafColor       = parseVec3(j.value("leafColor", json()), tp.leafColor);
    seedOut            = j.value("seed", 0u);
    return tp;
}

double levelDrawnGroundCell(const json& root) {
    if (!root.contains("terrain") || !root["terrain"].contains("cdlod")) return 0.0;
    const json& cj = root["terrain"]["cdlod"];
    const double worldHalf = cj.is_object() ? cj.value("worldHalf", 1024.0) : 1024.0;
    const int numLods = cj.is_object() ? cj.value("numLods", 6) : 6;
    const int gridRes = cj.is_object() ? cj.value("gridRes", 32) : 32;
    const char* bakedEnv = std::getenv("RT_BAKED_TERRAIN");
    if (cj.is_object() && cj.value("baked", false) && !(bakedEnv && bakedEnv[0] == '0')) return kBakedCell0;
    return (worldHalf * 2.0 / double(1 << (numLods - 1))) / std::max(1, gridRes);
}

std::shared_ptr<const std::function<double(double, double)>>
readErodedBase(const json& root) {
    if (!root.contains("terrain") || !root["terrain"].value("erode", false))
        return nullptr;
    return erodedForTerrain(root["terrain"]);
}

namespace {
// THE REGRADE (procgen/regrade.h, ADR-0323): a town's patch of mountain levelled, laid on the weathered ground as it
// is read; the weathered grid itself is the same (groundShapingBlock leaves "regrade" out of its key)
std::shared_ptr<const std::function<double(double, double)>> regraded(const json& tj,
                                                                      std::shared_ptr<const std::function<double(double, double)>> f) {
    const std::vector<Regrade> rg = regradesFromJson(tj);
    if (rg.empty() || !f) return f;
    return std::make_shared<const std::function<double(double, double)>>(
        regradeField([f](double x, double z) { return (*f)(x, z); }, rg));
}
}  // namespace

std::shared_ptr<const std::function<double(double, double)>> erodedForTerrain(const json& tjIn) {
    // once per terrain block (a load reads it several times; the island planner and the level agree).
    // Its "rivers" are left out: they are computed ON this, and reading them here would recurse.
    json tj = tjIn;
    tj.erase("rivers");
    static std::mutex memoMutex;
    static std::map<std::string, std::shared_ptr<const std::function<double(double, double)>>> memo;
    const std::string key = tj.dump();
    // A REGRADED block is its ground without the regrades (one weathered grid, however many places are levelled on it),
    // levelled as it is read
    if (tj.contains("regrade")) {
        {
            std::lock_guard<std::mutex> lock(memoMutex);
            if (auto it = memo.find(key); it != memo.end()) return it->second;
        }
        json bare = tj;
        bare.erase("regrade");
        std::shared_ptr<const std::function<double(double, double)>> f = regraded(tj, erodedForTerrain(bare));
        std::lock_guard<std::mutex> lock(memoMutex);
        return memo.emplace(key, f).first->second;
    }
    std::lock_guard<std::mutex> lock(memoMutex);
    if (auto it = memo.find(key); it != memo.end()) return it->second;
    // THE WEATHERED GROUND (ADR-0126): grown from uplift and weathered by water offline, cached on disk
    if (tj.contains("weather") && tj["weather"].is_object()) {
        auto grid = std::make_shared<const Heightmap>(weatheredTerrainCached(tj));
        // ROCK RELIEF (ADR-0213, "rockRelief": { "amplitude" (m), "scale" (m, the largest of three octaves), "slopeLo",
        // "slopeHi" (deg), "fromHeight" (m above the sea, fading in over the next 60 m) }): the detail finer than the
        // weathered grid's 2.4 m cells on steep rock -- ridged noise, its valleys the cracks -- laid on the ground as it
        // is read, so the drawn tiles (1 m), their colliders, the normal map and everything placed on the ground carry
        // it alike. Displacement, baked: the near mountain faces break up where the grid could only round them.
        if (tj.contains("rockRelief") && tj["rockRelief"].is_object()) {
            const json& rr = tj["rockRelief"];
            const double amp = rr.value("amplitude", 0.6), sc = rr.value("scale", 6.0);
            const double tLo = std::tan(rr.value("slopeLo", 35.0) * 3.14159265358979 / 180.0);
            const double tHi = std::tan(rr.value("slopeHi", 50.0) * 3.14159265358979 / 180.0);
            const double sea = tj.value("seaLevel", 0.0), from = sea + rr.value("fromHeight", 40.0);
            auto nz = std::make_shared<const Noise>(tj.value("seed", 0u) + 7711u);
            const double cell = grid->worldSize / (grid->n - 1);
            // ("blockCell" (m) > 0: BLOCKS instead of the ridged noise -- "tilt" (deg), "crackDepth", "crackWidth" (m))
            const double blockCell = rr.value("blockCell", 0.0);
            const double tanTilt = std::tan(rr.value("tilt", 10.0) * 3.14159265358979 / 180.0);
            const double crackDepth = rr.value("crackDepth", 0.5), crackWidth = rr.value("crackWidth", 0.6);
            auto f = std::make_shared<const std::function<double(double, double)>>([grid, nz, amp, sc, tLo, tHi, from, cell, blockCell, tanTilt,
                                                                                   crackDepth, crackWidth](double x, double z) {
                auto G = [&](double a, double b) { return static_cast<double>(grid->sampleWorld(static_cast<float>(a), static_cast<float>(b))); };
                const double h = G(x, z);
                if (h < from) return h;
                const double gx = (G(x + cell, z) - G(x - cell, z)) / (2 * cell), gz = (G(x, z + cell) - G(x, z - cell)) / (2 * cell);
                const double s = std::clamp((std::sqrt(gx * gx + gz * gz) - tLo) / (tHi - tLo), 0.0, 1.0);
                const double up = std::clamp((h - from) / 60.0, 0.0, 1.0);
                const double m = s * s * (3.0 - 2.0 * s) * up;
                if (m <= 0.0) return h;
                if (blockCell > 0.0) {
                    // BLOCKS (after Paris et al. 2020, "Modeling Rocky Scenery using Implicit Blocks"; ADR-0213): the
                    // face cut into Voronoi cells ~blockCell across -- each a flat block, the ground's own slope over
                    // it tilted its own way and stepped out or in by up to `amp`, a crack sunk along its edges. The
                    // face becomes a mosaic of blocks (an object laid on a smooth face read as rocks stuck on it)
                    auto hsh = [](int64_t a, int64_t b, uint32_t s) {   // (hash.h)
                        return unit24(hashCell(static_cast<uint32_t>(a), static_cast<uint32_t>(b), s));
                    };
                    const double C = blockCell;
                    const int64_t cx = static_cast<int64_t>(std::floor(x / C)), cz = static_cast<int64_t>(std::floor(z / C));
                    double d1 = 1e30, d2 = 1e30, sx = 0, sz = 0;
                    int64_t bx = 0, bz = 0;
                    for (int64_t dz = -1; dz <= 1; ++dz)
                        for (int64_t dx = -1; dx <= 1; ++dx) {
                            const double px = (cx + dx + 0.15 + 0.7 * hsh(cx + dx, cz + dz, 1)) * C, pz = (cz + dz + 0.15 + 0.7 * hsh(cx + dx, cz + dz, 2)) * C;
                            const double d = std::hypot(px - x, pz - z);
                            if (d < d1) { d2 = d1; d1 = d; sx = px; sz = pz; bx = cx + dx; bz = cz + dz; }
                            else if (d < d2) d2 = d;
                        }
                    const double e = 0.5 * C;
                    const double pgx = (G(sx + e, sz) - G(sx - e, sz)) / (2 * e) + tanTilt * (2.0 * hsh(bx, bz, 3) - 1.0);
                    const double pgz = (G(sx, sz + e) - G(sx, sz - e)) / (2 * e) + tanTilt * (2.0 * hsh(bx, bz, 4) - 1.0);
                    const double plane = G(sx, sz) + pgx * (x - sx) + pgz * (z - sz) + amp * (2.0 * hsh(bx, bz, 5) - 1.0);
                    const double edge = 0.5 * (d2 - d1);                      // metres to the cell's border
                    const double crack = crackDepth * (1.0 - std::clamp(edge / crackWidth, 0.0, 1.0));
                    return h + m * (plane - crack - h);
                }
                double r = 0.0, a = 1.0, f = 1.0 / sc, tot = 0.0;
                for (int o = 0; o < 3; ++o) {   // ridged: 1 - |n|, the creases at its zeros
                    const double v = 1.0 - std::abs(nz->noise2(x * f + 11.3 * o, z * f - 7.1 * o));
                    r += a * v * v;
                    tot += a;
                    a *= 0.5;
                    f *= 2.0;
                }
                return h + m * amp * (r / tot - 0.5) * 2.0;
            });
            memo[key] = f;
            return f;
        }
        auto f = std::make_shared<const std::function<double(double, double)>>(
            [grid](double x, double z) { return static_cast<double>(grid->sampleWorld(static_cast<float>(x), static_cast<float>(z))); });
        memo[key] = f;
        return f;
    }
    // ADR-0257: the droplet sim that once eroded a block without "weather" is gone
    LOG_WARN << "[terrain] \"erode\" without a \"weather\" block: the ground stays as drawn (droplet erosion was "
                "retired, ADR-0257; give the terrain a weather block)";
    memo[key] = nullptr;
    return nullptr;
}

void readLotGrowParams(const LotCitysim& cityJson, LotParams& lots) {
    lots.seed = cityJson.value("seed", 1u) ^ 0x10c5u;
    lots.buildChance = cityJson.value("buildChance", 0.9);
    // ROAD MARGIN — sidewalk only, no road-half term (measured 2026-08-16).
    //
    // This used to be `4.0 + sidewalk`, where the 4.0 stood in for a road's half
    // width. That was a guess at ONE road's half width (an 8 m street), applied
    // uniformly — too little for a 17 m arterial, too much for everything narrow —
    // and it is now redundant: `pushPolyClearOfRoads` (added in b167c1d) pushes
    // every block vertex clear of every carriageway using that edge's OWN width,
    // per edge, against the sampled centreline. The scalar cannot do better than a
    // guess and the per-edge pass cannot do worse than exact, so the guess only
    // costs buildable area.
    //
    // It costs a lot of it: block interiors totalled 24 252 m² inside a ~90 000 m²
    // city on living_city, and buildings already covered 60.5% of that interior.
    // The city reads empty because ~73% of it is road and margin, not because the
    // blocks are under-built.
    //
    // (A built city's blocks are the pavement's holes and take no margin at all:
    // engine::growCity sets it to 0. Gate: test_lanes.cpp
    // lanes_the_city_block_pass_yields_well_formed_blocks_on_the_clean_scenes.)
    lots.roadMargin = cityJson.value("sidewalk", 4.0);
    lots.innerRadius = cityJson.value("downtownRadius", 55.0);
    lots.midRadius = cityJson.value("midtownRadius", 135.0);
    lots.plinth = cityJson.value("plinth", lots.plinth);   // base height above the pad
    lots.hubRadius = cityJson.value("hubRadius", lots.hubRadius);
    // A lab's lot (LotParams::wholeBlocks / recipe / recipeCoreness): one site per block, a named recipe.
    lots.wholeBlocks = cityJson.value("wholeBlocks", lots.wholeBlocks);
    lots.recipe = cityJson.value("recipe", lots.recipe);
    lots.recipeCoreness = cityJson.value("coreness", lots.recipeCoreness);
    // (block by block: "recipeAt": [ { "at": [x, z], "recipe": "hospital", "whole": true }, ... ])
    if (cityJson.contains("recipeAt") && cityJson.at("recipeAt").is_array())
        for (const json& r : cityJson.at("recipeAt")) {
            if (!r.is_object() || !r.contains("at") || !r.at("at").is_array() || r.at("at").size() < 2) continue;
            LotParams::RecipeAt named;
            named.at = Vec2(r.at("at")[0].get<double>(), r.at("at")[1].get<double>());
            named.recipe = r.value("recipe", std::string());
            named.whole = r.value("whole", true);
            named.floors = std::max(0, r.value("floors", 0));
            if (r.contains("curtain") && r.at("curtain").is_boolean()) named.curtain = r.at("curtain").get<bool>() ? 1 : 0;
            if (!named.recipe.empty()) lots.recipeAt.push_back(named);
        }
    lots.recipeStairs = stairPlaceOf(cityJson.value("stairs", std::string()));
    lots.recipeLifts = liftBanksOf(cityJson.value("lifts", std::string()));
    // Level-authored parcel grain ("parcel", 8km-city P3): piedmont-scale metros
    // lay 150 m+ blocks, so the level can ask for bigger lots. Six knobs only;
    // absent = the compiled-in district tuning, untouched (city_lots rescales
    // its per-district grain from these).
    //
    // These live HERE, in the shared reader, on purpose: they were duplicated
    // into both loaders, and the copy in level_scene silently fell behind —
    // the editor grew a different city than the game (no parcel grain, no
    // polycentric zoning, no tower core). That is the whole reason this
    // function exists, so a field added to one loader cannot go missing in the
    // other.
    //
    // DISTRICTS THE LEVEL AUTHORS ("districts", 2026-09-20). `hubs` used to come
    // only from the road nets — a metro RECIPE plans them and leaves them on the
    // entity — which left a city built from a baked lane graph with no districts
    // at all: one radial core, and half the towers of the recipe-planned city
    // beside it. A level can now say where its quarters are:
    //
    //   "districts": { "hubRadius": 220,
    //                  "hubs": [ {"at": [x, z], "kind": "financial"}, ... ] }
    //
    // kind is financial | commercial | residential | oldtown | industrial (the
    // DistrictTag order). Lots zone by the NEAREST hub; a kind-0 (financial) hub
    // reads as a downtown CORE — the radial rings are measured from it, so
    // downtownRadius/midtownRadius size its financial and commercial discs, and
    // several of them make several downtowns. When a level authors hubs they are
    // the city's districts; the nets' own are not merged in, or a recipe would
    // silently outvote the author. `road_products_probe <level>` prints what a
    // recipe planned in exactly this form, to copy across.
    if (cityJson.at("districts").is_object()) {
        const json& dj = cityJson.at("districts");
        lots.hubRadius = dj.value("hubRadius", lots.hubRadius);
        if (dj.contains("hubs") && dj["hubs"].is_array()) {
            auto kindOf = [](const std::string& n) {
                if (n == "financial") return 0;
                if (n == "commercial") return 1;
                if (n == "residential") return 2;
                if (n == "oldtown") return 3;
                if (n == "industrial") return 4;
                return 2;                                  // an unknown quarter is housing
            };
            bool haveCore = false;
            std::vector<std::string> landmarkPlaces(1);   // each landmark cluster's place (0: none)
            for (const auto& hj : dj["hubs"]) {
                if (!hj.is_object() || !hj.contains("at") || !hj["at"].is_array() || hj["at"].size() < 2)
                    continue;
                const Vec2 at(hj["at"][0].get<double>(), hj["at"][1].get<double>());
                const int kind = hj["kind"].is_number()
                                     ? hj.value("kind", 2)
                                     : kindOf(hj.value("kind", std::string("residential")));
                lots.hubs.push_back({at, kind});
                // ITS LANDMARKS (its settlement kind's, written by city_plan): the hubs of one place are one cluster
                {
                    int cl = 0;
                    const bool own = hj.value("civic", false) || (hj.contains("landmarks") && hj["landmarks"].is_array());
                    if (own) {
                        const std::string place = hj.value("_place", std::string());
                        if (lots.landmarkClusters.empty()) lots.landmarkClusters.resize(1);   // (0: the hubs with none, the city)
                        for (std::size_t c = 1; c < lots.landmarkClusters.size() && cl == 0; ++c)
                            if (!place.empty() && landmarkPlaces[c] == place) cl = static_cast<int>(c);
                        if (cl == 0) {
                            LandmarkCluster lc;
                            lc.civic = hj.value("civic", false);
                            lc.center = at;
                            for (const auto& rj : hj.contains("limits") && hj["limits"].is_array() ? hj["limits"] : nlohmann::json::array()) {
                                Poly2 ring;
                                for (const auto& q : rj) if (q.is_array() && q.size() >= 2) ring.push_back(Vec2(q[0].get<double>(), q[1].get<double>()));
                                if (ring.size() >= 3) lc.limits.push_back(std::move(ring));
                            }
                            for (const auto& lj : hj.contains("landmarks") && hj["landmarks"].is_array() ? hj["landmarks"] : nlohmann::json::array()) {
                                LandmarkWant lw;
                                if (!lj.is_object() || !landmarkKindNamed(lj.value("name", std::string()), lw.kind)) {
                                    LOG_ERROR << "[districts] hub " << place << ": landmark " << lj.dump() << " REJECTED (no such landmark)";
                                    continue;
                                }
                                lw.count = lj.value("count", 1);
                                lw.minLots = lj.value("minLots", 0);
                                lw.minOldTown = lj.value("minOldTown", 0);
                                lw.anyDistrict = lj.value("any", false);
                                lc.wants.push_back(lw);
                            }
                            lots.landmarkClusters.push_back(lc);
                            landmarkPlaces.resize(lots.landmarkClusters.size());
                            landmarkPlaces.back() = place;
                            cl = static_cast<int>(lots.landmarkClusters.size()) - 1;
                        }
                    }
                    lots.hubClusters.push_back(cl);
                }
                // A LINE hub (a beach town's seafront), its own reach and its own MIXES -- {district: [[recipe, weight]]},
                // the archetype book's tables for the lots it is nearest (~/.claude/plans/beach-town.md)
                {
                    const std::size_t hi = lots.hubs.size() - 1;
                    std::vector<Vec2> line;
                    if (hj.contains("line") && hj["line"].is_array())
                        for (const auto& q : hj["line"])
                            if (q.is_array() && q.size() >= 2) line.push_back(Vec2(q[0].get<double>(), q[1].get<double>()));
                    const Real reach = hj.value("radius", 0.0);
                    ArchetypeBook hb;
                    if (hj.contains("mixes") && hj["mixes"].is_object())
                        for (const auto& [dname, entries] : hj["mixes"].items()) {
                            const int tag = kindOf(dname);
                            std::vector<std::pair<int, double>> es;
                            bool ok = entries.is_array() && (dname == "residential" || tag != 2);
                            for (const auto& e : entries.is_array() ? entries : nlohmann::json::array()) {
                                const int ri = e.is_array() && e.size() >= 2 ? architectRecipeIndex(e[0].get<std::string>()) : -1;
                                const double wgt = e.is_array() && e.size() >= 2 && e[1].is_number() ? e[1].get<double>() : 0.0;
                                if (ri < 0 || !(wgt > 0)) { ok = false; break; }
                                es.push_back({ri, wgt});
                            }
                            if (!ok || es.empty()) {   // never half a mix, never silently
                                LOG_ERROR << "[districts] hub " << hj.value("_place", std::string("?")) << ": mix '" << dname
                                          << "' REJECTED (an unknown district or recipe, or a weight <= 0)";
                                continue;
                            }
                            archetypeThresholds(es, hb.tables[static_cast<std::size_t>(tag)]);
                        }
                    if (hj.contains("parking") && hj["parking"].is_array())   // its car-park blocks (a beach town's)
                        for (const auto& q : hj["parking"])
                            if (q.is_array() && q.size() >= 2) lots.parkingAt.push_back(Vec2(q[0].get<double>(), q[1].get<double>()));
                    if (!line.empty() || reach > 0 || !hb.empty()) {
                        lots.hubLines.resize(hi + 1);
                        lots.hubRadii.resize(hi + 1, 0.0);
                        lots.hubBooks.resize(hi + 1);
                        lots.hubLines[hi] = line;
                        lots.hubRadii[hi] = reach;
                        lots.hubBooks[hi] = hb;
                    }
                }
                // Coreness (height grading, landmark quotas) measures from `center`:
                // the first financial hub is downtown, else the first hub at all.
                if (!haveCore && (kind == 0 || lots.hubs.size() == 1)) {
                    lots.center = at;
                    haveCore = kind == 0;
                }
            }
        }
    }
    if (cityJson.at("parcel").is_object()) {
        const json& pj = cityJson.at("parcel");
        lots.parcelTargetArea = pj.value("targetArea", lots.parcelTargetArea);
        lots.parcelMinArea = pj.value("minArea", lots.parcelMinArea);
        lots.parcelMinEdge = pj.value("minEdge", lots.parcelMinEdge);
        lots.parcelFrontWidth = pj.value("frontWidth", lots.parcelFrontWidth);
        lots.parcelLotDepth = pj.value("lotDepth", lots.parcelLotDepth);
        lots.parcelCourtMinArea = pj.value("courtMinArea", lots.parcelCourtMinArea);
    }
    // Stage-10 alleys (courts-with-alleys round): service lanes cut into blocks
    // whose parcelled lots would otherwise fail the frontage gate. On by
    // default; a level can opt out ("alleys": false) or retune the pavement.
    lots.alleys = cityJson.value("alleys", lots.alleys);
    lots.alleyWidth = cityJson.value("alleyWidth", lots.alleyWidth);
}

WaterMeshParams readWaterParams(const json& w) {
    WaterMeshParams wp;
    wp.seaLevel = w.value("seaLevel", 0.0);
    if (double region = w.value("region", 0.0); region > 0.0) {
        wp.lo = {-region, -region};
        wp.hi = {region, region};
    }
    if (w.contains("lo") && w["lo"].is_array())
        wp.lo = {w["lo"][0].get<double>(), w["lo"][1].get<double>()};
    if (w.contains("hi") && w["hi"].is_array())
        wp.hi = {w["hi"][0].get<double>(), w["hi"][1].get<double>()};
    wp.cell = w.value("cell", wp.cell);
    wp.foamBand = w.value("foamBand", wp.foamBand);
    wp.surfBand = w.value("surfBand", wp.surfBand);
    return wp;
}

SeaRingParams readSeaRingParams(const json& w) {
    SeaRingParams r;
    if (!w.contains("rings") || !w["rings"].is_object()) return r;
    const json& j = w["rings"];
    r.cell = j.value("cell", r.cell);
    r.cells = j.value("cells", r.cells);
    r.reach = j.value("reach", r.reach);
    return r;
}

SeaStateParams readSeaStateParams(const json& w) {
    SeaStateParams p;
    if (!w.contains("state") || !w["state"].is_object()) return p;
    const json& j = w["state"];
    p.size = j.value("size", p.size);
    p.maxFetch = j.value("maxFetch", p.maxFetch);
    p.fetchStep = j.value("fetchStep", p.fetchStep);
    p.refWind = j.value("refWind", p.refWind);
    p.surfPeriod = j.value("surfPeriod", p.surfPeriod);
    p.surfPeriodMin = j.value("surfPeriodMin", p.surfPeriodMin);
    p.surfPeriodMax = j.value("surfPeriodMax", p.surfPeriodMax);
    p.surfSpacingPerSecond = j.value("surfSpacingPerSecond", p.surfSpacingPerSecond);
    // the waves' height by the wind (ADR-0632): two arrays the same length, and a multiplier
    if (j.contains("waveWind") && j.contains("waveHeight") && j["waveWind"].is_array() && j["waveHeight"].is_array() &&
        j["waveWind"].size() == j["waveHeight"].size() && !j["waveWind"].empty()) {
        p.waveWind = j["waveWind"].get<std::vector<double>>();
        p.waveHeight = j["waveHeight"].get<std::vector<double>>();
    }
    p.heightScale = j.value("heightScale", p.heightScale);
    return p;
}

void readSeaWeatherColors(const json& w, SeaSurface& s) {
    if (!w.contains("weatherColors") || !w["weatherColors"].is_object()) return;
    const json& j = w["weatherColors"];
    auto read = [&j](const char* key, float* out, std::size_t n) {
        if (!j.contains(key) || !j[key].is_array() || j[key].size() != n) return;
        for (std::size_t k = 0; k < n; ++k) out[k] = j[key][k].get<float>();
    };
    read("overcast", s.overcastColor, 3);
    read("storm", s.stormColor, 3);
    read("overcastCover", s.overcastCover, 2);
    read("stormRain", s.stormRain, 2);
}

}  // namespace engine
