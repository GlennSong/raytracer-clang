// lanelab_tool — the headless host for the lanelab road generator (ADR-0083).
//   lanelab_tool build <graph.json> [--out <dir>]     build, print the summary and invariants, write <name>.glb/.svg/stats.json
#include "engine/procgen/lanelab/lanelab.h"
#include "engine/procgen/lanelab/road_twin.h"
#include "engine/procgen/city/road_network.h"   // extractBlocks: the lot pass's face walk
#include "engine/procgen/city/polygon.h"
#include <algorithm>
#include <cmath>
#include "engine/procgen/lanelab/lanelab_export.h"
#include "engine/procgen/lanelab/level_import.h"
#include <fstream>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>

using namespace engine;
using namespace engine::lanelab;

int main(int argc, char** argv) {
    if (argc < 3 || (std::strcmp(argv[1], "build") != 0 && std::strcmp(argv[1], "from-level") != 0 && std::strcmp(argv[1], "twin") != 0)) {
        std::fprintf(stderr, "usage: lanelab_tool build <graph.json> [--out <dir>]\n"
                             "       lanelab_tool from-level <level.json> --out <dir> [--diamonds N] [--no-freeway]   (writes <dir>/<name>_lanelab.json + terrain grid)\n");
        return 2;
    }
    std::string out; for (int i = 3; i + 1 < argc; ++i) if (std::strcmp(argv[i], "--out") == 0) out = argv[i + 1];
    if (std::strcmp(argv[1], "twin") == 0) {
        // twin <graph.json>: the RoadEntity twin's degree census and the block faces the lot pass would walk
        using namespace engine::lanelab;
        std::unique_ptr<Result> r = build(RoadLabGraph::load(argv[2]));
        engine::RoadEntity twin = roadTwin(*r);
        std::vector<int> deg(twin.graph.nodes.size(), 0);
        for (const engine::RoadEdge& e : twin.graph.edges) { ++deg[static_cast<size_t>(e.a)]; ++deg[static_cast<size_t>(e.b)]; }
        int d1 = 0, d3 = 0, d4 = 0; for (int d : deg) { d1 += d == 1; d3 += d == 3; d4 += d >= 4; }
        std::printf("twin: %zu nodes, %zu edges; degree-1 %d, T %d, X %d\n", twin.graph.nodes.size(), twin.graph.edges.size(), d1, d3, d4);
        engine::RoadGraph rg;   // the street subgraph exactly as growLotBuildingsOnNets builds it
        for (const engine::RoadNode& n : twin.graph.nodes) rg.nodes.push_back({n.pos});
        for (const engine::RoadEdge& e : twin.graph.edges) {
            if (e.baked || e.klass == engine::RoadClass::Freeway || e.klass == engine::RoadClass::Ramp) continue;
            rg.edges.push_back(engine::RoadEdge{e.a, e.b, e.width, engine::RoadClass::Local, 0});
        }
        std::vector<engine::Poly2> faces = engine::extractBlocks(rg);
        std::printf("street subgraph: %zu edges -> %zu faces\n", rg.edges.size(), faces.size());
        std::vector<double> areas; for (const auto& f : faces) { double a = 0; for (size_t i = 0; i < f.size(); ++i) { const auto& p = f[i]; const auto& q = f[(i + 1) % f.size()]; a += p.x * q.y - q.x * p.y; } areas.push_back(a / 2); }
        std::sort(areas.begin(), areas.end());
        std::printf("face areas (m2):"); for (size_t i = 0; i < areas.size() && i < 40; ++i) std::printf(" %.0f", areas[i]); std::printf("\n");
        // the lot pass's first step on each face: inset by the road margin (sidewalk). Collinear vertices are the suspect.
        size_t ok = 0, dead = 0; double worst = 1e300; size_t maxVerts = 0;
        for (const auto& f : faces) {
            maxVerts = std::max(maxVerts, f.size());
            engine::Poly2 foot = engine::inset(f, 3.5); double a = 0;
            for (size_t i = 0; i < foot.size(); ++i) { const auto& p = foot[i]; const auto& q = foot[(i + 1) % foot.size()]; a += p.x * q.y - q.x * p.y; }
            a = std::fabs(a / 2); if (foot.size() >= 3 && a > 135 && std::isfinite(a)) ++ok; else ++dead; worst = std::min(worst, a);
        }
        std::printf("inset(face, 3.5): %zu ok, %zu dead (smallest area %.1f, most vertices on a face %zu)\n", ok, dead, worst, maxVerts);
        return 0;
    }
    if (std::strcmp(argv[1], "from-level") == 0) {
        if (out.empty()) { std::fprintf(stderr, "from-level needs --out <dir>\n"); return 2; }
        ImportOptions o; for (int i = 3; i < argc; ++i) { if (std::strcmp(argv[i], "--no-freeway") == 0) o.freewayLoop = false; if (std::strcmp(argv[i], "--diamonds") == 0 && i + 1 < argc) o.diamonds = std::atoi(argv[++i]); }
        mkdir(out.c_str(), 0755); ImportReport rep;
        try {
            nlohmann::json graph = graphFromLevel(argv[2], out, o, rep); std::string path = out + "/" + graph["name"].get<std::string>() + ".json";
            std::ofstream f(path); f << graph.dump(1); std::printf("%s\nwrote %s (%zu edges)\n", rep.notes.c_str(), path.c_str(), graph["edges"].size());
        } catch (const std::exception& e) { std::fprintf(stderr, "lanelab from-level: %s\n", e.what()); return 1; }
        return 0;
    }
    std::unique_ptr<Result> rp;
    try { rp = build(RoadLabGraph::load(argv[2])); } catch (const std::exception& e) { std::fprintf(stderr, "lanelab: %s\n", e.what()); return 1; }
    Result& r = *rp;
    std::printf("%s", summary(r).c_str());
    bool ok = true;
    for (const Check& c : invariants(r)) { std::printf("%s  %s: %s\n", c.ok ? "PASS" : "FAIL", c.name.c_str(), c.detail.c_str()); ok = ok && c.ok; }
    if (!out.empty()) {
        mkdir(out.c_str(), 0755); std::string base = out + "/" + r.graph.name; std::string err;
        std::vector<NamedMesh> meshes = buildMeshes(r); size_t tris = 0; for (const NamedMesh& m : meshes) tris += m.mesh.indices.size() / 3;
        if (!writeGlb(meshes, base + ".glb", &err)) std::fprintf(stderr, "lanelab: %s\n", err.c_str());
        writePlanSvg(r, base + ".svg"); writeStatsJson(r, out + "/stats.json");
        std::printf("wrote %s.glb (%zu meshes, %zu triangles), %s.svg, %s/stats.json\n", base.c_str(), meshes.size(), tris, base.c_str(), out.c_str());
    }
    return ok ? 0 : 1;
}
