#include "facade_kit.h"

#include "../../../log.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../../script_assets.h"
#include "../../scripting/model_recipes.h"
#endif
#include "../proc_model.h"

#include <atomic>
#include <nlohmann/json.hpp>

#include <cmath>
#include <map>
#include <mutex>
#include <regex>
#include <set>
#include <vector>

namespace engine {

namespace {

struct KitBook {
    std::vector<FacadeKit> kits;              // the id is the index + 1
    std::map<std::string, uint8_t> byRecipe;
};

Vec3 colourOr(const nlohmann::json& j, const char* key, const Vec3& other) {
    if (!j.contains(key) || !j[key].is_array() || j[key].size() != 3) return other;
    return Vec3(j[key][0].get<double>(), j[key][1].get<double>(), j[key][2].get<double>());
}

std::vector<Vec3> coloursOf(const nlohmann::json& j, const char* key) {
    std::vector<Vec3> out;
    if (j.contains(key))
        for (const nlohmann::json& c : j[key])
            if (c.is_array() && c.size() == 3) out.push_back(Vec3(c[0].get<double>(), c[1].get<double>(), c[2].get<double>()));
    return out;
}

KitBook readBook() {
    KitBook book;
#ifdef RT_ENABLE_SCRIPTING
    nlohmann::json list;
    std::string error;
    if (!readScriptList("facade_kits.lua", std::string(), list, &error)) {
        LOG_WARN << "[facade kits] facade_kits.lua: " << error;
        return book;
    }
    for (const auto& [name, j] : list.items()) {
        if (book.kits.size() >= 255) break;
        FacadeKit k;
        k.name = name;
        k.bay = j.value("bay", std::string());
        k.crown = j.value("crown", std::string());
        k.eaves = j.value("eaves", std::string());
        k.gable = j.value("gable", std::string());
        k.porch = j.value("porch", std::string());
        if (j.contains("looks"))
            for (const nlohmann::json& l : j["looks"]) {
                static const std::map<std::string, int> kHeads = {{"flat", 0}, {"segmental", 1}, {"round", 2}};
                KitLook look;
                look.style = l.value("style", std::string());
                const auto head = kHeads.find(l.value("head", std::string()));
                look.head = head == kHeads.end() ? -1 : head->second;
                look.course = l.value("course", true);
                static const std::map<std::string, PartId> kWalls = {{"stucco", PartId::Stucco}, {"siding", PartId::Siding}, {"wall", PartId::Wall},
                                                                     {"concrete", PartId::Concrete}, {"brick", PartId::Brick}};
                const auto wall = kWalls.find(l.value("wall", std::string()));
                look.wall = wall == kWalls.end() ? -1 : static_cast<int>(wall->second);
                look.walls = coloursOf(l, "walls");
                look.trims = coloursOf(l, "trims");
                look.roofs = coloursOf(l, "roofs");
                k.looks.push_back(look);
            }
        k.post = j.value("post", std::string());
        k.beam = j.value("beam", std::string());
        k.pier = j.value("pier", k.pier);
        k.sill = j.value("sill", k.sill);
        k.balcony = j.value("balcony", k.balcony);
        k.headDrop = j.value("head_drop", k.headDrop);
        k.windowMax = j.value("window_max", k.windowMax);
        k.roundMax = j.value("round_max", k.roundMax);
        k.byStorey = j.value("by_storey", k.byStorey);
        k.shopPier = j.value("shop_pier", k.shopPier);
        k.joist = j.value("joist", k.joist);
        k.joistW = j.value("joist_w", k.joistW);
        k.joistH = j.value("joist_h", k.joistH);
        k.girderW = j.value("girder_w", k.girderW);
        k.girderH = j.value("girder_h", k.girderH);
        k.postW = j.value("post_w", k.postW);
        k.rowMax = j.value("row_max", k.rowMax);
        k.brickInside = j.value("brick_inside", false);
        k.plankCeiling = j.value("plank_ceiling", false);
        k.plant = j.value("plant", std::string());
        k.painted = j.contains("paint");
        k.paint = colourOr(j, "paint", k.paint);
        if (j.contains("floor")) {
            static const char* const kFinishes[] = {"walnut", "oak", "tile", "marble", "carpet"};   // (floorFinishFor's order)
            for (int f = 0; f < 5; ++f)
                if (j["floor"] == kFinishes[f]) k.floorFinish = f;
        }
        k.insideColor = colourOr(j, "inside_color", k.insideColor);
        k.plankColor = colourOr(j, "plank_color", k.plankColor);
        k.timberColor = colourOr(j, "timber_color", k.timberColor);
        book.kits.push_back(k);
        if (j.contains("recipes"))
            for (const auto& r : j["recipes"]) book.byRecipe[r.get<std::string>()] = static_cast<uint8_t>(book.kits.size());
    }
#endif
    return book;
}

const KitBook& book() {
    static const KitBook b = readBook();   // read once: ids stay what they were while the program runs
    return b;
}

// The building part a kit's material becomes.
PartId kitPartNamed(const std::string& material, bool indoors) {
    // (model_kit's finishes carry the furniture's names: the shared roof pieces are built with them)
    static const std::map<std::string, std::string> finishes = {
        {"furniture_wood", "wood"}, {"furniture_metal", "metal"}, {"lit_band", "lit"}, {"stone", "concrete"}, {"masonry", "brick"},
        {"rubber", "detail"}, {"paint", "detail"}, {"screen", "pane"}};
    const auto fin = finishes.find(material);
    const std::string& name = fin == finishes.end() ? material : fin->second;
    static const std::map<std::string, PartId> parts = {
        {"brick", PartId::Brick}, {"wall", PartId::Wall}, {"stucco", PartId::Stucco}, {"siding", PartId::Siding}, {"sheet", PartId::Metal}, {"trim", PartId::Trim}, {"detail", PartId::Detail},
        {"concrete", PartId::Concrete}, {"roof", PartId::Roof}, {"shingle", PartId::Shingle}, {"door", PartId::Door}, {"wood", PartId::FurnitureWood},
        {"metal", PartId::FurnitureMetal}, {"lit", PartId::LitBand}, {"glass", PartId::GlassClear}, {"pane", PartId::Glass}};
    if (!indoors && name == "wood") return PartId::Wood;
    if (!indoors && name == "metal") return PartId::Detail;
    const auto it = parts.find(name);
    return it == parts.end() ? PartId::Trim : it->second;
}

}  // namespace

uint8_t facadeKitFor(const std::string& recipe) {
    const auto it = book().byRecipe.find(recipe);
    return it == book().byRecipe.end() ? uint8_t(0) : it->second;
}

const FacadeKit* facadeKit(uint8_t id) {
    return id == 0 || id > book().kits.size() ? nullptr : &book().kits[id - 1u];
}

const KitLook* kitLookFor(const BuildingParams& p) {
    const FacadeKit* kit = facadeKit(p.facadeKit);
    if (kit == nullptr || kit->looks.empty()) return nullptr;
    return &kit->looks[((p.seed * 2654435761u) >> 12) % kit->looks.size()];
}

Vec3 kitColour(const std::vector<Vec3>& list, uint32_t seed, uint32_t which) {
    return list[((seed ^ (which * 0x9e3779b9u)) * 2246822519u >> 13) % list.size()];
}

void dressInKit(BuildingParams& p) {
    const KitLook* look = kitLookFor(p);
    if (look == nullptr) return;
    if (look->head >= 0) p.window.head = static_cast<OpeningStyle::Head>(look->head);
    if (!look->course) p.stringCourse = false;
    const bool ownBrick = p.wallPart == PartId::Brick;   // (the recipe's brick, or this look's, laid the first time it was dressed)
    if (look->wall >= 0 && !ownBrick) p.wallPart = static_cast<PartId>(look->wall);
    if (!ownBrick && !look->walls.empty()) p.wallColor = kitColour(look->walls, p.seed, 1);
    if (!look->trims.empty()) p.trimColor = kitColour(look->trims, p.seed, 2);
}

std::vector<std::string> facadeKitScripts() {
    std::vector<std::string> files;
#ifdef RT_ENABLE_SCRIPTING
    std::vector<std::string> todo = {"facade_kits", kRoofPlantRecipe};
    for (const FacadeKit& k : book().kits)
        for (const std::string* recipe : {&k.bay, &k.crown, &k.eaves, &k.gable, &k.porch, &k.post, &k.beam, &k.plant})
            if (!recipe->empty()) todo.push_back(*recipe);
    // `require "name"` or `require("name")`: a module's name is the script's (script_modules.h)
    static const std::regex kRequire("require\\s*\\(?\\s*[\"']([A-Za-z0-9_]+)[\"']");
    std::set<std::string> seen;
    while (!todo.empty()) {
        const std::string name = todo.back();
        todo.pop_back();
        if (!seen.insert(name).second) continue;
        const std::string code = loadScriptCode(name + ".lua", "");
        for (std::sregex_iterator it(code.begin(), code.end(), kRequire), end; it != end; ++it) todo.push_back((*it)[1].str());
    }
    for (const std::string& name : seen) files.push_back(name + ".lua");
#endif
    return files;
}

KitFrame kitFrameOf(const Face& fr, Real xFromLeft) {
    return KitFrame{fr.at(fr.width - xFromLeft, 0), fr.h * -1.0, fr.v, fr.n};
}

constexpr std::size_t kKitPiecesKept = 3000;   // (several buildings' worth for every thread)
static std::atomic<long> g_failed{0};
long kitPiecesFailed() { return g_failed; }

bool appendKitPiece(BuildingMesh& out, const std::string& recipe, const nlohmann::json& args, const KitFrame& at, bool indoors) {
#ifdef RT_ENABLE_SCRIPTING
    // THE PIECES HAVE A STORE OF THEIR OWN, emptied when it is full: each is cut to its building's millimetres, so a big
    // city has hundreds of thousands of them and few are asked for again once their building is done (kept with the
    // models, they held 8 GB of metro_planned's bake). A piece in someone's hands outlives the emptying.
    static ModelStore pieces;
    if (pieces.size() >= kKitPiecesKept) pieces.clear();
    std::string error;
    const std::shared_ptr<const ProcModel> model = obtainRecipeModel(recipe, args.dump(), std::string(), &error, &pieces);
    if (!model) {
        ++g_failed;
        static std::mutex m;
        static std::set<std::string> told;
        const std::lock_guard<std::mutex> lock(m);
        if (told.insert(recipe).second) LOG_WARN << "[facade kits] " << recipe << " " << args.dump() << ": " << error;
        return false;
    }
    auto turn = [&](const Vec3& v) { return at.x * v.x + at.y * v.y + at.z * v.z; };
    for (const ProcPart& part : model->parts) {
        if (part.level != 0 || part.mesh.vertices.empty()) continue;
        RenderMesh placed = part.mesh;
        const ProcFrame node = model->nodeFrame(part.node);   // (a fan on its hub, a lid on its hinge: where it rests)
        for (Vertex& v : placed.vertices) {
            v.position = at.o + turn(node.point(v.position));
            v.normal = turn(node.rotation.rotate(v.normal));
            v.tangent = turn(node.rotation.rotate(v.tangent));
        }
        const std::size_t mi = static_cast<std::size_t>(part.material);
        const PartId id = kitPartNamed(mi < model->materials.size() ? model->materials[mi].name : std::string(), indoors);
        RenderMesh* into = nullptr;
        for (RenderMesh& p : out.parts)
            if (p.materialIndex == static_cast<int>(id)) into = &p;
        if (into == nullptr) {
            out.parts.emplace_back();
            into = &out.parts.back();
            into->materialIndex = static_cast<int>(id);
        }
        MeshBuilder::append(*into, placed);
    }
    return true;
#else
    (void)out; (void)recipe; (void)args; (void)at;
    return false;
#endif
}

void kitMitres(const Poly2& plan, std::size_t e, Real& left, Real& right) {
    const std::size_t n = plan.size();
    auto dir = [&](std::size_t i) { return normalize(plan[(i + 1) % n] - plan[i % n]); };
    auto tanHalf = [](const Vec2& a, const Vec2& b) {
        const Real c = dot(a, b), s = cross(a, b);
        return 1.0 + c < 1e-3 ? Real(0) : s / (1.0 + c);   // tan(half the turn)
    };
    right = tanHalf(dir(e + n - 1), dir(e));   // the edge's start is the right end seen from outside
    left = tanHalf(dir(e), dir(e + 1));
}

}  // namespace engine
