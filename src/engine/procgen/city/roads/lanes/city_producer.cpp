#include "engine/procgen/city/roads/lanes/city_producer.h"

#include "engine/mesh_builder.h"
#include "engine/procgen/city/roads/lanes/block_audit.h"
#include "engine/procgen/city/roads/lanes/deck_mesh.h"
#include "engine/procgen/city/roads/lanes/lots_producer.h"
#include "engine/procgen/city/roads/lanes/road_layout.h"   // stripLayoutText: the road model's layout keys nothing
#include "engine/procgen/city/roads/lanes/road_model_cache.h"   // saveLevelRoadModelFrom: the road model from this build (ADR-0506)
#include "engine/procgen/city/roads/road_builder.h"   // roadBuilderName: lanes is the default
#include "engine/procgen/terrain_field.h"
#include "log.h"
#include "../../../../../job_system.h"   // bothAtOnce: the blocks and deck field beside the meshes (ADR-0288)

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <set>

namespace engine {
namespace roads::lanes {

const char* const kRailBuildTag = "2026-10-13.2";   // station steel and track boxes from the mesh library; history: git log -G kRailBuildTag
const char* const kLanesBuildTag = "2026-12-29.7";   // 2026-12-29.7 the road merged into its larger triangles, the paint cut along those (ADR-0805); 2026-12-24.2 shoulders, sidewalks, medians and barriers by storey (ADR-0794), freeway asphalt its own part (ADR-0795); 2026-12-20.1 two lanes leading into one path always have a join record, drawn tapering or not (#437, ADR-0760; Glenn OK 2026-12-20); 2026-12-16.1 an S-shaped turn that cut its own road's kerb corner holds its lane longer before it swings across (ADR-0722: ci_town 30 -> 22 turns fitting no vehicle, its junction 59's three-lane arm gets its straight on; traffic_lab 66 -> 40, grid_city 2 -> 0); 2026-11-29.1 kerb returns take one level from the stated junction (ADR-0568: corner kerbs round at hill junctions the file says meet on one level; river_town's car corner faults 145 -> 129, the island's 146 -> 145; five river_town corner walks lost, #358); 2026-11-20.5 the sidewalk closed again after the opening (ADR-0479: two real pieces the opening parted at a neck under 2 cm are one again, so corners keep their walks); .4 the sidewalk, shoulder and median layers opened by 1 cm (ADR-0479: slivers and spikes under a millimetre wide, the booleans' rounding, were slabbed with kerb faces standing in carriageways; convex layer corners bevel by under a centimetre on every lanes level); .3 the bands mitred at a kink (ADR-0472: where the file states two road ends meet -- a carry-on, a junction's point or node -- at one level, each road's asphalt, shoulder and sidewalk run on to the bisector on the outside of the bend instead of stopping square; the pavement and the corner walks there move on every lanes level, and lot blocks beside those kinks shift); .2 the box edge at the angle the arms meet (ADR-0471: at sharp-angled junctions each arm's box edge, crosswalk and stop line stand back until its kerbs clear the crossing road, within the room to the next junction; the paint, the junction areas and every corner walk there move on every lanes level); .1 the design stage asks the one at-grade test for an open end (ADR-0470: a street ending under the freeway's band comes down to its ground; traffic_lab's 16 spokes move up to 0.9 cm, river_town's and agent_lab's 24 up to 86 cm on 10 of them); (not bumped for #304, ADR-0457: turn arrows on a lane's driven line move only a banded lane's, and no shipped road file paints arrows in one: locals, the one class with a band, have one lane each way and no pockets); .4 a ramp is laid over its whole stated length, not to the last whole metre (ADR-0434: river_town's and agent_lab's four loop ramps grow 0.08 to 0.21 m; their streets written again); which arms are marked is the class's stated datum and the arrows' layout a data row (no shipped road moves); .3 a sidewalk starts outside the shoulder (ADR-0433: moves the pavement only where a class has both a shoulder and a sidewalk; no shipped road file has one); .2 one road half width: half the travel width, exact, where it was read back off the float lane bands (ADR-0432; pavement and stop lines move by rounding only); .1 the paint's lane lines, stop bars and arrows are read off the road model (ADR-0431), and what it reads keys the city; history: git log -G kLanesBuildTag
//   // .2: the lot pass keeps its clearance-width graph (roads/lotnav)
//   // .1: the nav twin carries travel-lane widths (cars in the lane centre)
//   // .3: hidden slab sides dropped, straight runs merged, layer boundaries oriented   // 2026-09-24.1: deck meshes welded, undersides only where a deck stands clear of the ground (ADR-0095)   // .2: slab sides only where they rise above the ground outside   // .1: the terrain is clamped under every deck VERTEX, not by centreline reach   // .2/.3: ramp ends (elevated or at-grade runs) welded to the road they merge into (nav twin)   // .4: one-way carriageways and ramps; the nav gets a deck's travel width   // .5: blocks are the holes of the pavement WITH its sidewalks

namespace {
using bundle::BinReader;
using bundle::BinWriter;

std::string graphDir(const std::string& path) { const size_t s = path.find_last_of('/'); return s == std::string::npos ? "." : path.substr(0, s); }

// The terrain grid file a graph references, resolved the way RoadLabGraph::fromJson does (relative to the graph's directory).
std::string terrainFileOf(const nlohmann::json& spec, const std::string& baseDir) {
    if (!spec.contains("terrain") || !spec["terrain"].is_object() || !spec["terrain"].contains("file")) return std::string();
    std::string f = spec["terrain"]["file"].get<std::string>(); if (f.empty() || f[0] == '/') return f; return baseDir + "/" + f;
}

// Does a graph spec use a track class: one the road class table marks "track", or one its own class table does?
bool graphHasTrack(const nlohmann::json& spec) {
    if (!spec.is_object() || !spec.contains("edges")) return false;
    std::set<std::string> track;
    for (const std::pair<const std::string, RoadClassSpec>& row : roadClasses())
        if (row.second.track) track.insert(row.first);   // the table's track rows (assets/data/road_classes.json)
    if (spec.contains("classes") && spec["classes"].is_object())
        for (auto it = spec["classes"].begin(); it != spec["classes"].end(); ++it)
            if (it.value().is_object() && it.value().value("track", false)) track.insert(it.key());
    for (const auto& e : spec["edges"])
        if (e.is_object() && track.count(e.value("class", std::string()))) return true;
    return false;
}

double secondsSince(const std::chrono::steady_clock::time_point& t) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); }

// A file's bytes and its modification time (seconds, as fnv1aFile records it); false when it cannot be read.
bool readWholeFile(const std::string& path, std::string& bytes, int64_t* mtime) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    bytes.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    std::error_code ec;
    const std::filesystem::file_time_type t = std::filesystem::last_write_time(path, ec);
    *mtime = ec ? 0 : static_cast<int64_t>(std::chrono::duration_cast<std::chrono::seconds>(t.time_since_epoch()).count());
    return true;
}

class CityProducer final : public bundle::BundleProducer {
public:
    std::string name() const override { return kCityProducerName; }
    bool applies(const bundle::LevelInputs& in) const override { return !cityEntities(in.level).empty(); }
    double weight() const override { return 36.0; }   // metro seconds today; lots will weigh in beside it

    bundle::ProducerIdentity identity(const bundle::LevelInputs& in) const override {
        bundle::ProducerIdentity id; id.tag = kLanesBuildTag;
        uint64_t k = bundle::fnv1aStr(std::string(kCityProducerName) + "|" + std::to_string(kCityFormatVersion) + "|" + kLanesBuildTag + "|real" + std::to_string(sizeof(Real)));
        const double cell = cityRenderCell(in.level); k = bundle::fnv1a(&cell, sizeof(cell), k);
        // THE ROAD CLASS TABLE's bytes (assets/data/road_classes.json, ADR-0438): every road is built from its rows, so
        // editing one re-bakes the city. (While the table was C++ only the lanes tag could say it had changed.)
        { const uint64_t classes = roadClassTableHash(); k = bundle::fnv1a(&classes, sizeof(classes), k); }
        for (const CityEntity& e : cityEntities(in.level)) {
            k = bundle::fnv1aStr("entity" + std::to_string(e.ordinal), k);
            // (what the paint reads of the layout and of the data tables keys the city too: deck_mesh.h paintFactsKey, ADR-0431)
            if (e.inlineGraph) {
                k = bundle::fnv1aStr(keyedRoadFileText(e.block.dump()), k);
                const uint64_t painted = paintFactsKey(e.block);
                k = bundle::fnv1a(&painted, sizeof(painted), k);
                continue;
            }
            // The level's sidewalk override is built into the city (loadCityGraph), so it keys it: without it,
            // a level sharing the graph handed its city forward (bake.cpp's donor search matches this key) --
            // metro_lanes' 5-6 m sidewalks got the lab metro's narrower ones, one hole more, and 2 buildings.
            // Hashed only when present, so a level without one keeps its key.
            if (e.block.contains("sidewalks")) k = bundle::fnv1aStr("sidewalks" + e.block["sidewalks"].dump(), k);
            // The graph file's bytes WITHOUT THE ROAD MODEL'S JUNCTIONS AND STREETS (road_layout.h keyedRoadFileText:
            // the junctions list, the streets list, the divided pairs), then WHAT THE PAINT READS OF THEM (deck_mesh.h
            // paintFactsKey, ADR-0431: the controls, the arms' signs, streets and order, the lane rules, and the turn
            // and marking tables) -- so writing a control or a sign re-bakes the city, and a street's name or a
            // junction's points still does not.
            bundle::InputFile f; f.path = e.graphPath; uint64_t fk = bundle::kFnvOffset;
            std::string bytes;
            if (readWholeFile(e.graphPath, bytes, &f.mtime)) {
                const std::string keyed = keyedRoadFileText(bytes);
                fk = bundle::fnv1a(keyed.data(), keyed.size(), fk);
                f.bytes = keyed.size(); f.fnv = fk; k = bundle::fnv1a(&fk, sizeof(fk), k);
            }
            else k = bundle::fnv1aStr("missing:" + e.graphPath, k);
            id.inputs.push_back(f);
            std::ifstream gf(e.graphPath); nlohmann::json spec; try { gf >> spec; } catch (const std::exception&) { spec = nlohmann::json(); }
            {
                const uint64_t painted = paintFactsKey(spec);
                k = bundle::fnv1a(&painted, sizeof(painted), k);
            }
            // A graph with TRACK classes keys the rail tag too, so the track kit can change without re-baking every
            // road-only level (their key stays what it was)
            if (graphHasTrack(spec)) k = bundle::fnv1aStr(std::string("rail|") + kRailBuildTag, k);
            const std::string tf = terrainFileOf(spec, graphDir(e.graphPath));
            if (!tf.empty()) {
                bundle::InputFile t; t.path = tf; uint64_t tk = bundle::kFnvOffset;
                if (bundle::fnv1aFile(tf, tk, &t.bytes, &t.mtime)) { t.fnv = tk; k = bundle::fnv1a(&tk, sizeof(tk), k); } else k = bundle::fnv1aStr("missing:" + tf, k);
                id.inputs.push_back(t);
            }
        }
        id.key = k; return id;
    }

    bundle::ProducerReport produce(const bundle::LevelInputs& in, bundle::BundleWriter& out, const bundle::ProgressFn* progress) const override {
        bundle::ProducerReport rep; const auto t0 = std::chrono::steady_clock::now();
        const std::vector<CityEntity> ents = cityEntities(in.level); const double cell = cityRenderCell(in.level);
        nlohmann::json entities = nlohmann::json::array();
        auto report = [&](int ordinal, double local, const std::string& stage, const std::string& msg) {
            if (!progress) return true; bundle::Progress p; p.stage = stage; p.message = msg; p.fraction = (ordinal + local) / std::max<size_t>(1, ents.size()); return (*progress)(p);
        };
        for (const CityEntity& e : ents) {
            if (!report(e.ordinal, 0.02, "graph", e.inlineGraph ? "inline graph" : e.graphPath)) { rep.ok = false; rep.error = "cancelled"; return rep; }
            std::unique_ptr<Result> result;
            BuildProgressFn onBuild = [&](const BuildProgress& bp) { return report(e.ordinal, 0.02 + 0.78 * bp.fraction, bp.stage, ""); };
            BuildOptions opts; opts.progress = progress ? &onBuild : nullptr; opts.threads = in.threads;
            try { result = build(loadCityGraph(e), opts); }
            catch (const BuildCancelled&) { rep.ok = false; rep.error = "cancelled"; return rep; }
            catch (const std::exception& ex) { rep.ok = false; rep.error = (e.inlineGraph ? std::string("inline graph") : e.graphPath) + ": " + ex.what(); return rep; }
            if (!report(e.ordinal, 0.80, "meshes", summary(*result).substr(0, summary(*result).find('\n')))) { rep.ok = false; rep.error = "cancelled"; return rep; }
            const auto tp = std::chrono::steady_clock::now();
            static const bool check = std::getenv("RT_CITY_CHECK") != nullptr;   // rt_bake --check: run the invariant sweep into the report
            // THE LEVEL'S ROAD MODEL FROM THIS VERY BUILD (ADR-0506), beside the meshes (both only read the build), saved
            // where obtainLevelRoadModel reads it: the lots bake after this asked for it and, finding none after a road
            // edit, built the whole road again (about three minutes on the island) to log the paths that do not land;
            // the first load does the same
            CityProducts p;
            LevelBuiltRoads m;
            double modelSeconds = 0;
            const bool first = e.ordinal == ents.front().ordinal;
            bothAtOnce([&] {
                if (!first) return;
                const auto tm = std::chrono::steady_clock::now();
                m = saveLevelRoadModelFrom(in, *result, levelRoadModelCacheDir());
                modelSeconds = secondsSince(tm);
            }, [&] { p = cityProductsFromResult(*result, cell, check); });
            const double packSeconds = secondsSince(tp);
            if (first) {
                rep.timings["e" + std::to_string(e.ordinal) + ".roadModel"] = modelSeconds;
                for (const std::string& n : m.notes) LOG_WARN << "[city] the road model: " << n;
                if (!m.error.empty()) LOG_WARN << "[city] the road model is not saved: " << m.error;
                else if (m.saved) LOG_INFO << "[city] the road model saved (" << m.path << ") in " << modelSeconds << " s";
            }
            if (!report(e.ordinal, 0.95, "write", std::to_string(p.cells.size()) + " cell meshes")) { rep.ok = false; rep.error = "cancelled"; return rep; }
            writeCityProducts(out, e.ordinal, p);
            const nlohmann::json stageTimes = p.report.value("timings", nlohmann::json::object());   // a named object: items() on a temporary iterates nothing
            for (const auto& kv : stageTimes.items()) rep.timings["e" + std::to_string(e.ordinal) + "." + kv.key()] += kv.value().get<double>();
            rep.timings["e" + std::to_string(e.ordinal) + ".products"] += packSeconds;
            p.report["ordinal"] = e.ordinal; p.report["graph"] = e.inlineGraph ? "(inline)" : e.graphPath; entities.push_back(p.report);
            LOG_INFO << "[city] e" << e.ordinal << ": " << result->lanes.lanes.size() << " lanes, " << p.cells.size() << " cell meshes, " << p.holes.size() << " pavement holes, built in " << result->seconds << " s";
        }
        rep.report = {{"entities", entities}, {"cell", cell}}; rep.seconds = secondsSince(t0); return rep;
    }
};
}  // namespace

void registerCityProducer() { bundle::registerProducer(std::make_unique<CityProducer>()); }

std::vector<CityEntity> cityEntities(const nlohmann::json& level) {
    std::vector<CityEntity> out;
    if (!level.contains("entities") || !level["entities"].is_array()) return out;
    int i = 0;
    for (const nlohmann::json& ent : level["entities"]) {
        const int idx = i++;
        const std::string shape = ent.value("shape", std::string());
        // The lab's own entity, and the roads module's road entity that names this
        // builder: the same city, two spellings (docs/road-module-plan.md phase 3).
        nlohmann::json block;
        if (shape == "lanelab") block = ent.contains("lanelab") ? ent["lanelab"] : nlohmann::json::object();
        else if (shape == "road" && ent.contains("road") && ent["road"].is_object() &&
                 roadBuilderName(ent["road"]) == "lanes") block = ent["road"];   // (lanes is the default: no key, a city)
        else continue;
        CityEntity e; e.ordinal = static_cast<int>(out.size()); e.entityIndex = idx; e.block = std::move(block);
        e.inlineGraph = e.block.contains("edges"); e.graphPath = e.inlineGraph ? std::string() : e.block.value("graph", std::string());
        out.push_back(std::move(e));
    }
    return out;
}

int cityOrdinalForEntity(const nlohmann::json& level, int entityIndex) {
    for (const CityEntity& e : cityEntities(level)) if (e.entityIndex == entityIndex) return e.ordinal;
    return -1;
}

namespace {
std::mutex g_cityBundleMu;
std::map<std::string, std::pair<std::shared_ptr<bundle::Bundle>, std::string>> g_cityBundles;
}  // namespace

std::shared_ptr<bundle::Bundle> levelCityBundle(const bundle::LevelInputs& in, std::string* status) {
    // Keyed by the level AND by what its inputs hash to, so an edited level in the same
    // process is a different city rather than a stale one.
    const std::string key = in.levelPath + "|" + bundle::bundleDirForLevel(in);
    std::lock_guard<std::mutex> lock(g_cityBundleMu);
    auto it = g_cityBundles.find(key);
    if (it == g_cityBundles.end()) {
        registerCityProducer();
        registerLotsProducer();   // both before the first obtain: the bundle is named by every producer that applies
        bundle::Obtained o = bundle::obtainForLevel(in, kCityProducerName);
        it = g_cityBundles.emplace(key, std::make_pair(std::shared_ptr<bundle::Bundle>(std::move(o.bundle)), o.status)).first;
    }
    if (status) *status = it->second.second;
    return it->second.first;
}

void forgetLevelCityBundles() {
    std::lock_guard<std::mutex> lock(g_cityBundleMu);
    g_cityBundles.clear();
}

double cityRenderCell(const nlohmann::json& level) {
    if (level.contains("citysim") && level["citysim"].is_object()) return level["citysim"].value("renderCell", 250.0);
    return 250.0;
}

std::string citySectionPrefix(int ordinal) { return "city/e" + std::to_string(ordinal) + "/"; }

RoadLabGraph loadCityGraph(const CityEntity& e) {
    RoadLabGraph g = e.inlineGraph ? RoadLabGraph::fromJson(e.block, ".") : RoadLabGraph::load(e.graphPath);
    // THE LEVEL SETS ITS SIDEWALKS (Glenn, 2026-09-21: "I think the sidewalks should be wider.
    // They're too skinny"). The importer copies the source level's one sidewalk number (3.5 m)
    // into every street class of the graph asset; a level can override it without regenerating
    // the asset: `"sidewalks": 5` (every class that has a sidewalk) or `"sidewalks": {"arterial": 6,
    // "local": 5}` (by class). Plural, because a road block's `sidewalk` is already the lattice's
    // one number and other readers take it as such. The level JSON keys the bundle, so an edit
    // rebuilds the city.
    if (e.block.contains("sidewalks")) {
        const nlohmann::json& sw = e.block["sidewalks"];
        for (auto& [name, cls] : g.classes) {
            if (sw.is_number()) { if (cls.sidewalk > 0) cls.sidewalk = sw.get<double>(); }
            else if (sw.is_object() && sw.contains(name) && sw[name].is_number()) cls.sidewalk = sw[name].get<double>();
        }
    }
    return g;
}

// THE DRIVING SURFACE THE LANES BUILT, as the field everything stands on. One spine per graph
// edge: the edge's own resampled centreline and the profile the pavement was laid to (EdgeSpec::z
// is the deck, not the terrain). The half-width is the CARRIAGEWAY's — lanes plus shoulder, not
// the sidewalk — because this answers "am I on the road", and a car on the pavement edge is not.
// No junction pads: a lane city has no separate pad surface, its ribbons simply overlap, and each
// edge's profile is defined right through the node.
RoadDeckField deckFromResult(const Result& r) {
    RoadDeckField d;
    d.spines.reserve(r.graph.edges.size());
    for (std::size_t ei = 0; ei < r.graph.edges.size(); ++ei) {
        const EdgeSpec& e = r.graph.edges[ei];
        if (e.xy.size() < 2 || e.z.size() != e.xy.size()) continue;
        UnionSpine s;
        s.points = e.xy;
        // THE HEIGHT THE PAVEMENT WAS DRAWN AT, not the height this edge alone wanted.
        // EdgeSpec::z is the edge's OWN solved profile; within blendLen of a higher-ranked
        // road the drawn deck is DeckHeight::deckRoad — the partner's blend — and the two
        // differ by the junction's mismatch. Measured on metro_lanes with the own profile:
        // 171 of 1639 traffic samples past 25 cm, worst 1.07 m, every one of them beside a
        // merge. A deck field that does not answer what was drawn is worse than none.
        s.yAbs.reserve(e.xy.size());
        for (std::size_t k = 0; k < e.xy.size(); ++k)
            s.yAbs.push_back(r.heights ? r.heights->deckRoad(static_cast<int>(ei), e.xy[k]) : e.z[k]);
        s.halfWidth = r.graph.carriagewayHalfWidth(e);
        // AND ACROSS IT (ADR-0223): each lane is drawn at its own blend toward the roads it meets, so the pavement
        // tilts and the centreline alone missed its edges by up to 0.8 m (cars sunk or floating, the ground finish
        // standing over the low edge: metro's grass blobs). The same blend, at each carriageway edge.
        if (r.heights) {
            s.yLeft.resize(e.xy.size());
            s.yRight.resize(e.xy.size());
            for (std::size_t k = 0; k < e.xy.size(); ++k) {
                const Vec2 t = e.xy[std::min(k + 1, e.xy.size() - 1)] - e.xy[k > 0 ? k - 1 : 0];
                const double tl = std::sqrt(t.x * t.x + t.y * t.y);
                const Vec2 left = tl > 1e-9 ? Vec2(-t.y / tl, t.x / tl) : Vec2(0, 0);
                s.yLeft[k] = r.heights->deckRoad(static_cast<int>(ei), e.xy[k] + left * s.halfWidth);
                s.yRight[k] = r.heights->deckRoad(static_cast<int>(ei), e.xy[k] - left * s.halfWidth);
            }
        }
        s.klass = classOf(r.graph, e);
        const RoadClassSpec& cls = r.graph.cls(e);   // (every edge's class is in the table: fromJson refuses one that is not)
        s.use = cls.track ? UnionSpine::Use::Track : cls.footway ? UnionSpine::Use::Footway : UnionSpine::Use::Road;
        s.authoredDeck = e.isRamp() || s.klass == RoadClass::Freeway;
        // A road that bridges is a LAYER above the one it crosses, which is how a 2-D height
        // query tells them apart (RoadDeckField::heightAt). The build already measured it.
        const auto bl = r.bridgeLen.find(e.id);
        s.layer = bl != r.bridgeLen.end() && bl->second > 0.0 ? 1 : 0;
        d.spines.push_back(std::move(s));
    }
    d.buildIndex();
    return d;
}

// THE KERB LINE: the boundary of the driving surface itself, which is what the city map draws a
// sidewalk against and what street furniture stands clear of. The lanes pavement already holds it
// as a polygon set — outers and holes alike are kerb loops, an island's kerb is still a kerb.
static CurbBandAudit bandsFromResult(const Result& r) {
    CurbBandAudit b;
    for (const Polygon2& poly : r.pavement.surface) {
        if (poly.outer.size() >= 3) b.loops.push_back(poly.outer);
        for (const Ring& h : poly.holes)
            if (h.size() >= 3) b.loops.push_back(h);
    }
    // The widest sidewalk any class asks for: the band the loader falls back to, and what the
    // citysim reads as "how far from the kerb does the pavement reach".
    for (const auto& [name, spec] : r.graph.classes) {
        (void)name;
        b.sidewalkWidth = std::max(b.sidewalkWidth, spec.sidewalk);
    }
    b.curbHeight = lanesSidewalkRise();
    // Junctions, for the audits that ask how sharp a city's corners are: a node where three or
    // more edge ENDS meet, counted from the resolved spines rather than the authored graph.
    std::map<std::pair<long, long>, int> deg;
    auto key = [](const Vec2& p) { return std::make_pair(std::lround(p.x * 10), std::lround(p.y * 10)); };
    for (const EdgeSpec& e : r.graph.edges) {
        if (e.xy.size() < 2) continue;
        ++deg[key(e.xy.front())];
        ++deg[key(e.xy.back())];
    }
    for (const auto& [k, n] : deg) {
        if (n < 3) continue;
        b.junctions.push_back(Vec2(k.first / 10.0, k.second / 10.0));
        b.junctionDegree.push_back(n);
        b.junctionMinAngle.push_back(-1.0);       // not measured here; the mesher's own audit does
    }
    return b;
}

CityProducts cityProductsFromResult(const Result& r, double renderCell, bool withInvariants) {
    CityProducts p; p.cell = renderCell;
    if (r.hasTerrain) { p.hasTerrain = true; p.ground.x0 = r.terrain.x0; p.ground.y0 = r.terrain.y0; p.ground.res = r.terrain.res; p.ground.nx = r.terrain.nx; p.ground.ny = r.terrain.ny; p.ground.z = r.terrain.z; }
    // THE BLOCKS, THE DECK FIELD, THE RAILS AND THE KERB LINE BESIDE THE MESHES (#317 step 2): one task on the shared pool
    // while this thread builds the meshes. Both only read the build, and each writes its own fields of `p`; the holes are
    // one island-wide polygon union (a minute on the island) that cannot be split without changing it.
    double tHolesAndDeck = 0, tMeshes = 0;
    size_t triangles = 0, bytes = 0; nlohmann::json materials = nlohmann::json::array();
    std::vector<NamedMesh> named;
    bothAtOnce([&r, &p, &tHolesAndDeck] {
        const auto tb = std::chrono::steady_clock::now();
        p.holes = pavementHoles(r, 2000.0);
        p.deck = deckFromResult(r);
        p.rails = railTracks(r);
        p.bands = bandsFromResult(r);
        tHolesAndDeck = secondsSince(tb);
    }, [&r, &named, &tMeshes] {
        const auto t1 = std::chrono::steady_clock::now();
        named = buildMeshes(r);
        tMeshes = secondsSince(t1);
    });
    const auto t2 = std::chrono::steady_clock::now();
    for (const NamedMesh& nm : named) {
        if (nm.mesh.vertices.empty()) continue;
        const bool paint = nm.name.rfind("paint", 0) == 0; const bool terrain = nm.name == "terrain";
        // sleepers and rails are drawn, never stood on: the ballast under them is the floor (a capsule snagging on
        // every sleeper edge, and tens of thousands of boxes in the physics mesh, for nothing)
        // (nor the canopy's ribbed sheet and its lamps, out of reach overhead)
        const bool trackKitMesh = nm.name == "sleeper" || nm.name == "rail" || nm.name == "canopy" || nm.name == "station_lamp";
        const uint32_t flags = paint ? bundle::PackedMesh::kPaint : trackKitMesh ? 0u : bundle::PackedMesh::kCollidable;
        std::vector<MeshBuilder::CellChunk> chunks = MeshBuilder::chunkByCell(nm.mesh, renderCell);
        std::sort(chunks.begin(), chunks.end(), [](const MeshBuilder::CellChunk& a, const MeshBuilder::CellChunk& b) { return a.cx != b.cx ? a.cx < b.cx : a.cz < b.cz; });
        size_t matTris = 0;
        for (MeshBuilder::CellChunk& c : chunks) {
            CityCellMesh cm; cm.cx = c.cx; cm.cz = c.cz;
            const bool steel = nm.name == "guardrail" || nm.name == "rail" || nm.name == "canopy" || nm.name == "station_steel";   // galvanised: smoother than concrete, still matte
            cm.mesh = bundle::packMesh(c.mesh, nm.name, nm.color, flags, paint ? 0.7f : steel ? 0.42f : 0.93f, terrain ? 0.7 : 0.85);
            matTris += cm.mesh.triangleCount(); bytes += cm.mesh.bytes(); p.cells.push_back(std::move(cm));
        }
        triangles += matTris; materials.push_back({{"name", nm.name}, {"triangles", matTris}, {"cells", chunks.size()}, {"collidable", !paint}});
    }
    const double tPack = secondsSince(t2); const auto t3 = std::chrono::steady_clock::now();
    nlohmann::json inv = nlohmann::json::array();
    if (withInvariants) for (const Check& c : invariants(r)) inv.push_back({{"name", c.name}, {"ok", c.ok}, {"detail", c.detail}});
    std::map<std::string, double> timings = r.timings; timings["holes_and_deck"] = tHolesAndDeck; timings["meshes"] = tMeshes; timings["pack"] = tPack; if (withInvariants) timings["invariants"] = secondsSince(t3);
    p.report = {{"summary", summary(r)}, {"invariants", inv}, {"checked", withInvariants}, {"timings", timings}, {"seconds", r.seconds}, {"lanes", r.lanes.lanes.size()}, {"triangles", triangles},
                {"meshBytes", bytes}, {"materials", materials}, {"cells", p.cells.size()}, {"holes", p.holes.size()}, {"deckSpines", p.deck.spines.size()}, {"kerbLoops", p.bands.loops.size()},
                {"railTracks", p.rails.size()}, {"hasTerrain", p.hasTerrain}};
    return p;
}

void writeCityProducts(bundle::BundleWriter& w, int ordinal, const CityProducts& p) {
    const std::string pre = citySectionPrefix(ordinal);
    w.addJson(pre + "meta", nlohmann::json{{"format", kCityFormatVersion}, {"tag", kLanesBuildTag}, {"hasTerrain", p.hasTerrain}, {"cell", p.cell}});
    if (p.hasTerrain) { BinWriter b; bundle::putHeightGrid(b, p.ground); w.add(pre + "ground", b.bytes); }
    { BinWriter b; bundle::putRings(b, p.holes); w.add(pre + "blocks/holes", b.bytes); }
    { BinWriter b; bundle::putDeckField(b, p.deck); w.add(pre + "roads/deck", b.bytes); }
    { BinWriter b; bundle::putCurbBands(b, p.bands); w.add(pre + "roads/bands", b.bytes); }
    std::map<std::pair<int, int>, nlohmann::json> cells;
    for (const CityCellMesh& c : p.cells) {
        BinWriter b; bundle::putPackedMesh(b, c.mesh, /*compact=*/true);   // ADR-0224: ~1/5 of the float planes
        w.add(pre + "cell/" + std::to_string(c.cx) + "_" + std::to_string(c.cz) + "/mesh/" + c.mesh.name, b.bytes);
        nlohmann::json& cj = cells[{c.cx, c.cz}];
        if (cj.is_null()) cj = {{"cx", c.cx}, {"cz", c.cz}, {"materials", nlohmann::json::array()}, {"triangles", 0}};
        cj["materials"].push_back(c.mesh.name); cj["triangles"] = cj["triangles"].get<size_t>() + c.mesh.triangleCount();
    }
    nlohmann::json list = nlohmann::json::array(); for (const auto& kv : cells) list.push_back(kv.second);
    w.addJson(pre + "cells", nlohmann::json{{"cell", p.cell}, {"cells", list}});
    if (!p.rails.empty()) w.addJson(pre + "rail/tracks", railTracksToJson(p.rails));
    w.addJson(pre + "report", p.report);
}

SidewalkTop lanesSidewalkTop(const std::vector<CityCellMesh>& cells) {
    constexpr Real kReach = 1.0, kCell = 8.0;
    struct Tri { Vec3 a, b, c; };
    struct Tops {
        std::vector<Tri> tris;
        std::unordered_map<long long, std::vector<uint32_t>> grid;
        static long long key(long i, long j) { return (static_cast<long long>(i) << 32) ^ static_cast<long long>(static_cast<uint32_t>(j)); }
    };
    std::shared_ptr<Tops> tops = std::make_shared<Tops>();
    for (const CityCellMesh& cell : cells) {
        const bundle::PackedMesh& m = cell.mesh;
        if (m.name != "sidewalk") continue;
        auto at = [&m](uint32_t v) { return Vec3(m.pos[3 * v], m.pos[3 * v + 1], m.pos[3 * v + 2]); };
        for (std::size_t t = 0; t + 2 < m.idx.size(); t += 3) {
            const Tri tri{at(m.idx[t]), at(m.idx[t + 1]), at(m.idx[t + 2])};
            const Vec3 n = cross(tri.b - tri.a, tri.c - tri.a);
            if (std::fabs(n.y) < 0.5 * n.length() || n.length() < 1e-9) continue;   // a side
            const uint32_t id = static_cast<uint32_t>(tops->tris.size());
            tops->tris.push_back(tri);
            const long i0 = std::lround(std::floor((std::min({tri.a.x, tri.b.x, tri.c.x}) - kReach) / kCell)), i1 = std::lround(std::floor((std::max({tri.a.x, tri.b.x, tri.c.x}) + kReach) / kCell));
            const long j0 = std::lround(std::floor((std::min({tri.a.z, tri.b.z, tri.c.z}) - kReach) / kCell)), j1 = std::lround(std::floor((std::max({tri.a.z, tri.b.z, tri.c.z}) + kReach) / kCell));
            for (long i = i0; i <= i1; ++i) for (long j = j0; j <= j1; ++j) tops->grid[Tops::key(i, j)].push_back(id);
        }
    }
    if (tops->tris.empty()) return {};
    return [tops](Real x, Real z, Real* y) {
        const std::unordered_map<long long, std::vector<uint32_t>>::const_iterator it = tops->grid.find(Tops::key(std::lround(std::floor(x / kCell)), std::lround(std::floor(z / kCell))));
        if (it == tops->grid.end()) return false;
        const Vec2 q(x, z);
        Real best = kReach;
        bool found = false;
        for (uint32_t id : it->second) {
            const Tri& t = tops->tris[id];
            const Vec2 a(t.a.x, t.a.z), b(t.b.x, t.b.z), c(t.c.x, t.c.z);
            const Real det = cross(b - a, c - a);
            if (std::fabs(det) < 1e-9) continue;
            const Real u = cross(q - a, c - a) / det, v = cross(b - a, q - a) / det;
            if (u >= 0 && v >= 0 && u + v <= 1) {
                *y = t.a.y + u * (t.b.y - t.a.y) + v * (t.c.y - t.a.y);
                return true;
            }
            const Vec3* p[3] = {&t.a, &t.b, &t.c};
            for (int k = 0; k < 3; ++k) {   // outside it: the nearest point of its edges
                const Vec3 &e0 = *p[k], &e1 = *p[(k + 1) % 3];
                const Vec2 d(e1.x - e0.x, e1.z - e0.z);
                const Real l2 = dot(d, d);
                const Real s = l2 > 1e-12 ? std::clamp(dot(q - Vec2(e0.x, e0.z), d) / l2, Real(0), Real(1)) : Real(0);
                const Real dist = (q - (Vec2(e0.x, e0.z) + d * s)).length();
                if (dist < best) { best = dist; *y = e0.y + (e1.y - e0.y) * s; found = true; }
            }
        }
        return found;
    };
}

bool readCityProducts(const bundle::Bundle& b, int ordinal, CityProducts& p, std::string* err) {
    const std::string pre = citySectionPrefix(ordinal);
    auto fail = [&](const std::string& why) { if (err) *err = pre + why; return false; };
    const nlohmann::json meta = b.json(pre + "meta"); if (meta.is_null()) return fail("meta: missing");
    if (meta.value("format", 0) != kCityFormatVersion) return fail("meta: city format " + std::to_string(meta.value("format", 0)));
    p.hasTerrain = meta.value("hasTerrain", false); p.cell = meta.value("cell", 250.0);
    auto section = [&](const std::string& name, bundle::Bundle::View& v) { v = b.section(pre + name); return !v.empty(); };
    bundle::Bundle::View v;
    if (p.hasTerrain) { if (!section("ground", v)) return fail("ground: missing"); BinReader r(v.data, v.size); if (!bundle::getHeightGrid(r, p.ground)) return fail("ground: unreadable"); }
    // (roads/nav, roads/twin and roads/lotnav -- the old copies of the road graph for routing and for the lot pass -- are
    // in bundles baked before ADR-0425 and ADR-0430 and are not read: the street map and the lot pass's roads are made
    // from the road model at load and at bake. A bundle baked since does not hold them.)
    if (!section("blocks/holes", v)) return fail("blocks/holes: missing"); { BinReader r(v.data, v.size); if (!bundle::getRings(r, p.holes)) return fail("blocks/holes: unreadable"); }
    // The deck and the kerb line (2026-09-20): a bundle baked before they existed has neither,
    // and the tag bump that introduced them means one cannot be loaded — so a missing section
    // here is a hard error, not a silent city the sim would sink into.
    if (!section("roads/deck", v)) return fail("roads/deck: missing"); { BinReader r(v.data, v.size); if (!bundle::getDeckField(r, p.deck)) return fail("roads/deck: unreadable"); }
    if (!section("roads/bands", v)) return fail("roads/bands: missing"); { BinReader r(v.data, v.size); if (!bundle::getCurbBands(r, p.bands)) return fail("roads/bands: unreadable"); }
    const nlohmann::json cells = b.json(pre + "cells"); if (cells.is_null()) return fail("cells: missing");
    p.cells.clear();
    for (const nlohmann::json& c : cells.value("cells", nlohmann::json::array())) {
        const int cx = c.value("cx", 0), cz = c.value("cz", 0);
        for (const nlohmann::json& m : c.value("materials", nlohmann::json::array())) {
            const std::string name = m.get<std::string>(); const std::string sec = "cell/" + std::to_string(cx) + "_" + std::to_string(cz) + "/mesh/" + name;
            if (!section(sec, v)) return fail(sec + ": missing");
            CityCellMesh cm; cm.cx = cx; cm.cz = cz; BinReader r(v.data, v.size); if (!bundle::getPackedMesh(r, cm.mesh)) return fail(sec + ": unreadable"); p.cells.push_back(std::move(cm));
        }
    }
    p.rails = railTracksFromJson(b.json(pre + "rail/tracks"));   // optional: a city with no track has none
    p.report = b.json(pre + "report");
    return true;
}

}  // namespace roads::lanes
}  // namespace engine
