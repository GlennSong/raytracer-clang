// The LANES builder behind the roads module's interface (ADR-0089).
//
// The lattice meshes a road entity on the spot. Lanes cannot: a lane-built city is
// produced once per LEVEL, through the bundle (ADR-0084), because it is expensive
// and because the loader, rt_bake and the editor's bake button must all get the
// same city to the byte. So this builder does not build — it OBTAINS, and hands
// the three products out of what the city producer made: the conformed ground, the
// cell meshes, and the lot pass's twin of the streets (agents route on the street map the loader builds from the
// road model, ADR-0425).
//
// That is also why it needs the level rather than just the road entity.
#include "road_builder.h"
#include "kerb_coords.h"

#include "lanes/city_producer.h"
#include "lanes/deck_mesh.h"
#include "lanes/lots_producer.h"

#include <memory>
#include "../../../bundle/bake.h"
#include "../../../bundle/codecs.h"
#include "../../../../job_system.h"
#include "../../../../log.h"

#include <chrono>
#include <map>
#include <mutex>
#include <optional>

namespace engine::roads {

namespace {

class LaneRoadBuilder final : public RoadBuilder {
public:
    const char* name() const override { return "lanes"; }

    GroundPlan ground(const RoadBuildInput& in) const override {
        GroundPlan g;
        const lanes::CityProducts* p = products(in);
        if (!p || !p->hasTerrain) return g;      // nothing to hand over: the level keeps its own
        auto grid = std::make_shared<GroundGrid>();
        grid->x0 = p->ground.x0; grid->y0 = p->ground.y0; grid->res = p->ground.res;
        grid->nx = p->ground.nx; grid->ny = p->ground.ny; grid->z = p->ground.z;
        g.replace = grid;
        return g;
    }

    RoadProducts build(const RoadBuildInput& in) const override {
        RoadProducts out;
        const lanes::CityProducts* p = products(in);
        if (!p) return out;
        out.deck = p->deck;                            // the surface everything stands ON
        out.bands = p->bands;                          // and the kerb line it stands clear of
        out.rails = p->rails;                          // the tracks, for the trains
        for (const lanes::Ring& h : p->holes) out.holes.push_back(h);   // un-inset: the caller insets by its own sidewalk
        for (const lanes::CityCellMesh& c : p->cells) {
            const bundle::PackedMesh& pm = c.mesh;
            if (pm.vertexCount() == 0 || pm.idx.empty()) continue;
            // The level's own terrain wins over the lab's flat copy of it: drawing
            // both z-fights and costs 400k triangles.
            if (pm.name == "terrain" && in.level.contains("terrain")) continue;
            RoadMesh m;
            m.mesh = bundle::unpackMesh(pm);
            m.name = pm.name;
            // The mesher paints each part's colour on its vertices, and every renderer multiplies that by the material's:
            // giving the material the same colour squared it, and asphalt's 0.085 was drawn as 0.007 (#450). So the
            // colour is the vertices' alone, and the few the mesher left unpainted (white) take their part's here.
            const Vec3 part(pm.albedo[0], pm.albedo[1], pm.albedo[2]);
            for (Vertex& v : m.mesh.vertices)
                if (v.color.x == 1.0f && v.color.y == 1.0f && v.color.z == 1.0f) v.color = part;
            // PAINT LIES ON THE ROAD (ADR-0793): the mesher lifts it 2 cm so the asphalt cannot show through, and at that
            // height it was a strip hovering over the road, with a contact shadow under its edges. Vulkan's and Metal's
            // reversed float depth tells 3 mm apart from any height a camera flies at; the browser's (WebGPU, not
            // reversed) would flicker down the street, so it keeps the 2 cm.
#ifndef __EMSCRIPTEN__
            if (pm.paint())
                for (Vertex& v : m.mesh.vertices) v.position.y -= static_cast<Real>(lanes::kPaintLift - 0.003);
#endif
            // (and old concrete is not the near-white it was poured: kerb faces and parapets, beside the sidewalks)
            if (pm.name == "concrete")
                for (Vertex& v : m.mesh.vertices) v.color = v.color * Real(0.62);
            m.albedo = Vec3(1, 1, 1);
            m.roughness = pm.roughness;
            if (pm.name == "guardrail") m.metallic = 0.18f;   // weathered galvanising, not a mirror
            if (pm.name == "canopy") m.metallic = 0.3f;       // a station's ribbed steel roof, galvanised
            m.collidable = !pm.paint() && pm.collidable();
            m.friction = pm.friction;
            m.cx = c.cx; m.cz = c.cz;
            out.meshes.push_back(std::move(m));
        }
        // THE SIDEWALKS AND THE ROADS LEARN THEIR KERB (kerb_coords.h): a sidewalk in its UVs, a street by its map
        std::vector<RoadMesh*> laid;
        for (RoadMesh& m : out.meshes) if (m.name == "sidewalk" || m.name == "asphalt") laid.push_back(&m);
        const auto t0 = std::chrono::steady_clock::now();
        std::size_t before = 0, after = 0;
        for (const RoadMesh* m : laid) before += m->mesh.indices.size() / 3;
        parallelRows(static_cast<int>(laid.size()), [&](int i) {
            RoadMesh& m = *laid[static_cast<std::size_t>(i)];
            if (m.name == "asphalt") {
                m.kerbs = streetKerbMap(m.mesh, out.bands.loops);
                // (what cannot read the map -- a reflection ray's hit -- takes a street neither at its kerb nor its middle)
                for (Vertex& v : m.mesh.vertices) { v.u = static_cast<float>(0.5 * kMidStreet); v.v = kNoRepair; }
            }
            else layKerbCoords(m.mesh, out.bands.loops, std::max(4.0, out.bands.sidewalkWidth) + 2.0);
        }, 1);
        for (const RoadMesh* m : laid) after += m->mesh.indices.size() / 3;
        LOG_INFO << "[roads/lanes] kerb coordinates on " << laid.size() << " meshes, " << before << " -> " << after << " triangles, "
                 << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
        return out;
    }

    bool pavesCity() const override { return true; }

private:
    // One obtain per level, not one per question: ground() and build()
    // are two views of the same city.
    const lanes::CityProducts* products(const RoadBuildInput& in) const {
        // A caller working from the level's JSON ALONE has no level to obtain against.
        // It gets nothing, by design and without a complaint: a lane-built city's ground
        // reaches the terrain through the level's bundle, not through this call.
        if (in.levelPath.empty()) return nullptr;
        // WHICH city: the ordinal names a section of the bundle and counts CITY entities,
        // which is not the same as counting road entities. An entity the level does not
        // call a city has none, and says so once.
        const int ordinal = in.entityIndex >= 0
                                ? lanes::cityOrdinalForEntity(in.level, in.entityIndex)
                                : in.ordinal;
        std::lock_guard<std::mutex> lock(mu_);
        // ONE level's products at a time. A city is hundreds of megabytes of packed cell
        // meshes; holding the last three levels the viewer visited would be a leak that
        // looks like a cache. Every entity of a level loads together, so this never
        // thrashes.
        if (in.levelPath != level_) { cache_.clear(); level_ = in.levelPath; }
        const std::string key = std::to_string(ordinal);
        auto it = cache_.find(key);
        if (it != cache_.end()) return it->second ? &*it->second : nullptr;
        auto& slot = cache_[key];
        if (ordinal < 0) {
            LOG_ERROR << "[roads/lanes] " << in.levelPath << " entity " << in.entityIndex
                      << " asks for the lanes builder but is not one of the level's city entities";
            return nullptr;
        }
        bundle::LevelInputs li;
        li.levelPath = in.levelPath;
        li.level = in.level;
        const std::size_t slash = in.levelPath.find_last_of('/');
        li.levelDir = slash == std::string::npos ? "." : in.levelPath.substr(0, slash);
        std::string status;
        // One obtain per level per process — the terrain pre-pass asks for the same
        // city, and under RT_NOCACHE a second obtain would BUILD it a second time.
        std::shared_ptr<bundle::Bundle> b = lanes::levelCityBundle(li, &status);
        if (!b) {
            LOG_ERROR << "[roads/lanes] no city products for " << in.levelPath << ": " << status;
            return nullptr;
        }
        lanes::CityProducts p;
        std::string err;
        if (!lanes::readCityProducts(*b, ordinal, p, &err)) {
            LOG_ERROR << "[roads/lanes] " << err;
            return nullptr;
        }
        LOG_INFO << "[roads/lanes] " << in.levelPath << " e" << ordinal << ": " << p.cells.size()
                 << " cell meshes, " << p.holes.size()
                 << " pavement holes, bundle " << status;
        slot = std::move(p);
        return &*slot;
    }

    mutable std::mutex mu_;
    mutable std::string level_;      // which level cache_ holds
    mutable std::map<std::string, std::optional<lanes::CityProducts>> cache_;
};

}  // namespace

void registerLanesRoadBuilder() {
    registerRoadBuilder(std::make_unique<LaneRoadBuilder>());
}

}  // namespace engine::roads
