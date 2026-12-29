#include "far_pictures.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

#include "../../../job_system.h"
#include "../surface_maps.h"
#include "shape_grammar.h"

namespace engine {
namespace {

// The near parts' wall colour (level_loader's part materials): a part's own colour is in its vertices.
const Vec3 kNearWall(0.80, 0.78, 0.75);
constexpr int kSamples = 4;            // a side, in a texel: a window's edge is a share of it, not a step
constexpr int kPad = 2;                // texels round each picture repeat its edge, so its smaller copies do not mix with a neighbour's
constexpr double kOut = 2.0, kIn = 3.0;   // metres before and behind a wall of the outline where the building's own surface is looked for
constexpr double kMostBend = 0.985;    // the least cosine between the triangles of one wall (a ruled one is not quite flat)
constexpr double kPlaneGap = 0.6;      // and metres off its plane
constexpr double kLeastArea = 6.0, kLeastSide = 1.0;   // m^2 and m: a smaller face (a spire's) is one plain colour
constexpr double kOpenDeck = 0.25;     // a garage's open side: how much of its wall's light comes back out of the dark

// How a point of a building answers light. Points are averaged as what they GIVE BACK, not as what they are made of: half
// pale wall and half dark glass is half the wall's light and half the glass's shine, where the mean colour under the mean
// metal would lose a quarter of the light. So a Look adds up its light, and `made` turns the sum back into a material.
//
// Glow is NOT averaged with the dark beside it: a lit window is far over the screen's white, so a texel half covered by one
// would be white all over, and the window wider than it is. A texel is lit when most of it is, by the mean of its lit part.
// Three quarters, not half: the filter that blends texels spreads each lit one over its dark neighbours, still past white, so
// at half the far city was a fifth brighter at night than the flat one it takes over from. Near 1, narrow panes lose their lights.
constexpr double kMostlyLit = 0.75;
struct Look {
    Vec3 matte, shine;                    // colour that scatters, colour that mirrors (the metal's)
    double rough = 0, gloss = 0;          // roughness times how strongly the point mirrors, and that strength
    double occlusion = 0;
    Vec3 glow;
    double lit = 0;                       // the share that glows
    Look& operator+=(const Look& o) {
        matte += o.matte; shine += o.shine; rough += o.rough; gloss += o.gloss; occlusion += o.occlusion; glow += o.glow; lit += o.lit;
        return *this;
    }
    Look times(double k) const { return {matte * k, shine * k, rough * k, gloss * k, occlusion * k, glow * k, lit * k}; }
    struct Made { Vec3 colour, glow; double rough, metal; };
    Made made() const {
        const Vec3 c = matte + shine;
        const double all = c.x + c.y + c.z;
        return {c, lit > kMostlyLit ? glow * (1.0 / lit) : Vec3(0, 0, 0), gloss > 0 ? rough / gloss : 1.0, all > 0 ? (shine.x + shine.y + shine.z) / all : 0.0};
    }
};
Look lookOf(const Vec3& colour, double rough, double metal, double occlusion) {
    constexpr double kPlainMirror = 0.04;   // what anything but a metal mirrors, square on
    const double gloss = kPlainMirror * (1 - metal) + metal * (colour.x + colour.y + colour.z) / 3;
    return {colour * (1 - metal), colour * metal, rough * gloss, gloss, occlusion, Vec3(0, 0, 0)};
}

// WHAT A PART IS MADE OF, its fine pattern averaged (a brick is far under a texel).
struct PartLook {
    Vec3 albedo;
    double rough = 1, metal = 0, occlusion = 1;
};
PartLook partLook(PartId id) {
    static std::map<int, std::array<Vec3, 3>> averages;   // a surface's colour, (-, roughness, metal), occlusion
    const RenderMaterial m = materialFor(id, kNearWall);
    PartLook p{m.albedo, m.roughness, m.metallic, 1.0};
    const RenderMaterial::Surface s = m.surface();
    if (s == RenderMaterial::Surface::None) return p;
    auto it = averages.find(static_cast<int>(s));
    if (it == averages.end()) {
        const SurfaceMaps maps = surfaceMaps(s, 64, 1337u);
        const auto mean = [](const TextureData& t) {
            Vec3 c(0, 0, 0);
            const std::size_t n = static_cast<std::size_t>(t.width) * t.height;
            if (n == 0 || t.channels < 1) return Vec3(1, 1, 1);
            for (std::size_t i = 0; i < n; ++i) {
                const auto at = [&](int k) { return t.pixels[i * t.channels + std::min(k, t.channels - 1)] / 255.0; };
                c += Vec3(at(0), at(1), at(2));
            }
            return c * (1.0 / static_cast<double>(n));
        };
        it = averages.emplace(static_cast<int>(s), std::array<Vec3, 3>{mean(maps.albedo), mean(maps.mr), mean(maps.ao)}).first;
    }
    const auto& a = it->second;
    p.albedo = Vec3(p.albedo.x * a[0].x, p.albedo.y * a[0].y, p.albedo.z * a[0].z);
    p.rough *= a[1].y;
    p.metal *= a[1].z;
    p.occlusion = a[2].x;
    return p;
}

// A LIT PANE'S ROOM, as mesh.frag and lighting_surface.metal light it (FLAG_INTERIOR_MAP): the same rooms by the same
// hashes of where they stand, seen square on.
Vec3 roomGlow(const Vec3& at, float u, float v, const Vec3& tangent, const Vec3& normal, const Vec3& tint, const RoomLights& rooms) {
    const auto fract = [](float x) { return x - std::floor(x); };
    const double len = tangent.length();
    if (len < 1e-6) return tint * 0.4;
    const Vec3 T = tangent * (1.0 / len), B = cross(T, normal);
    const double storey = std::clamp(len, 1.0, 8.0);
    const Vec3 corner = at - T * (fract(u) * 3.0) - B * (v * storey);
    const float cx = std::floor(static_cast<float>(corner.x) * 2.0f + 0.5f), cy = std::floor(static_cast<float>(corner.y) * 2.0f + 0.5f),
                cz = std::floor(static_cast<float>(corner.z) * 2.0f + 0.5f);
    const auto hash = [&](float a, float b, float c, float k) { return fract(std::sin(cx * a + cy * b + cz * c) * k); };
    const float room = hash(12.9898f, 78.233f, 37.719f, 43758.5453f), blind = hash(39.3467f, 11.135f, 83.155f, 24634.6345f),
                lamp = hash(71.113f, 23.917f, 5.331f, 15731.743f);
    const bool office = tint.z >= tint.x;
    Vec3 light = rooms[std::min(7, static_cast<int>(room * 8.0f)) + (office ? 0 : 8)];
    if (blind < 0.3f) light = light * (0.30 + 0.70 * 0.65);   // (its slats: open for this share)
    const double lit = lamp < 0.18f ? 0.15 : lamp < 0.70f ? 0.45 + 0.35 * (lamp - 0.18f) / 0.52f : 1.0;
    const Vec3 tone = lamp < 0.18f ? Vec3(1.0, 0.62, 0.32) : tint;
    return Vec3(light.x * tone.x, light.y * tone.y, light.z * tone.z) * lit;
}

struct Tri {
    const Vertex* v[3];
    Vec3 n;
    PartId part;
};

bool pictured(PartId id) {   // (a beacon and its haze are drawn by themselves at every distance)
    return id != PartId::Beacon && id != PartId::BeaconGlow && id != PartId::BeaconHaze;
}

std::vector<Tri> trianglesOf(const BuildingMesh& b) {
    std::vector<Tri> out;
    for (const RenderMesh& p : b.parts) {
        const PartId id = static_cast<PartId>(p.materialIndex);
        if (!pictured(id)) continue;
        for (std::size_t i = 0; i + 2 < p.indices.size(); i += 3) {
            Tri t{{&p.vertices[p.indices[i]], &p.vertices[p.indices[i + 1]], &p.vertices[p.indices[i + 2]]}, {}, id};
            Vec3 n = cross(t.v[1]->position - t.v[0]->position, t.v[2]->position - t.v[0]->position);
            if (n.lengthSquared() < 1e-12) continue;
            n = normalize(n);
            t.n = dot(n, t.v[0]->normal) < 0 ? n * -1.0 : n;   // (the way it faces is its vertices' word, whatever its winding)
            out.push_back(t);
        }
    }
    return out;
}

// ONE WALL OR ROOF of an outline: its frame, its triangles, and where its picture goes.
struct Chart {
    Vec3 o, t, u, n;                 // corner, along, up, out
    double w = 0, h = 0;             // metres
    std::vector<Tri> tris;
    std::size_t unit = 0;
    int nx = 1, ny = 1, px = 0, py = 0;   // texels, and the picture's place
    bool plain = false;              // one colour: `flat`
    Look flat;
    std::vector<Look> looks;         // nx x ny
};

struct Unit {
    BuildingMesh shape, near;
    std::vector<Tri> nearTris;
    Real foot = 0, bottomY = 0;
    bool openDecks = false;
};

using PartLooks = std::array<PartLook, 256>;

Look lookAt(const Tri& t, double a, double b, double c, const Vec3& at, const PartLooks& parts, const RoomLights& rooms) {
    const PartLook& p = parts[static_cast<std::size_t>(t.part)];
    const auto mix3 = [&](const Vec3& x, const Vec3& y, const Vec3& z) { return x * a + y * b + z * c; };
    const Vec3 paint = mix3(t.v[0]->color, t.v[1]->color, t.v[2]->color);
    Vec3 colour(p.albedo.x * paint.x, p.albedo.y * paint.y, p.albedo.z * paint.z), glow(0, 0, 0);
    if (t.part == PartId::GlassLit) {
        // the pane's colour packs its glass and its lamp's tint (litPaneColour)
        const auto byte = [](double x) { return static_cast<int>(std::lround(std::clamp(x, 0.0, 1.0) * 255.0)); };
        const Vec3 c0 = t.v[0]->color;
        const int r = byte(c0.x), g = byte(c0.y), bl = byte(c0.z), tint = (r & 1) | ((g & 1) << 1) | ((bl & 1) << 2);
        colour = Vec3(r & ~1, g & ~1, bl & ~1) * (1.0 / 255.0);
        const float u = static_cast<float>(t.v[0]->u * a + t.v[1]->u * b + t.v[2]->u * c);
        const float v = static_cast<float>(t.v[0]->v * a + t.v[1]->v * b + t.v[2]->v * c);
        glow = roomGlow(at, u, v, t.v[0]->tangent, t.n, tint > 0 ? litTintOf(tint) : c0, rooms);
    } else if (t.part == PartId::LitBand) {
        colour = p.albedo;
        constexpr double kBandPanes = 12.0;
        glow = paint * kBandPanes;   // (lights.lua: a lit band is a dozen window panes)
    }
    Look l = lookOf(colour, p.rough, p.metal, p.occlusion);
    l.glow = glow;
    l.lit = glow.lengthSquared() > 0 ? 1.0 : 0.0;
    return l;
}

void chartsOf(const Unit& unit, std::size_t index, const PartLooks& parts, const RoomLights& rooms, double texel, std::vector<Chart>& out) {
    const std::vector<Tri> tris = trianglesOf(unit.shape);
    std::size_t i = 0;
    while (i < tris.size()) {
        Chart c;
        c.unit = index;
        c.n = tris[i].n;
        const Vec3 on = tris[i].v[0]->position;
        std::size_t j = i;
        for (; j < tris.size() && tris[j].part == tris[i].part && dot(tris[j].n, c.n) > kMostBend; ++j) {
            double off = 0;
            for (const Vertex* v : tris[j].v) off = std::max(off, std::fabs(dot(v->position - on, c.n)));
            if (off > kPlaneGap) break;
            c.tris.push_back(tris[j]);
        }
        i = j;
        const Vec3 up(0, 1, 0);
        const Vec3 along = cross(up, c.n);
        c.t = along.length() > 0.05 ? normalize(along) : Vec3(1, 0, 0);
        if (along.length() <= 0.05) {   // a roof: along its first edge, so its picture is no bigger than it
            const Vec3 e = c.tris[0].v[1]->position - c.tris[0].v[0]->position;
            const Vec3 flat = e - c.n * dot(e, c.n);
            if (flat.length() > 0.1) c.t = normalize(flat);
        }
        c.u = cross(c.n, c.t);
        double t0 = 1e30, t1 = -1e30, u0 = 1e30, u1 = -1e30, area = 0;
        for (const Tri& t : c.tris) {
            area += 0.5 * cross(t.v[1]->position - t.v[0]->position, t.v[2]->position - t.v[0]->position).length();
            for (const Vertex* v : t.v) {
                const Vec3 d = v->position - on;
                t0 = std::min(t0, static_cast<double>(dot(d, c.t))); t1 = std::max(t1, static_cast<double>(dot(d, c.t)));
                u0 = std::min(u0, static_cast<double>(dot(d, c.u))); u1 = std::max(u1, static_cast<double>(dot(d, c.u)));
            }
        }
        c.o = on + c.t * t0 + c.u * u0;
        c.w = t1 - t0;
        c.h = u1 - u0;
        const Tri& f = c.tris[0];
        c.flat = lookAt(f, 1.0 / 3, 1.0 / 3, 1.0 / 3, f.v[0]->position, parts, rooms);
        c.flat.glow = Vec3(0, 0, 0);
            c.flat.lit = 0;
        c.plain = area < kLeastArea || std::min(c.w, c.h) < kLeastSide;
        if (!c.plain) {
            c.nx = std::max(1, static_cast<int>(std::ceil(c.w / texel)));
            c.ny = std::max(1, static_cast<int>(std::ceil(c.h / texel)));
        }
        out.push_back(std::move(c));
    }
}

// THE PICTURE: the near building's triangles laid on the wall's plane, the outermost at each sample kept.
void takePicture(Chart& c, const Unit& unit, const PartLooks& parts, const RoomLights& rooms) {
    c.looks.assign(static_cast<std::size_t>(c.nx) * c.ny, c.flat);
    if (c.plain) return;
    const int sx = c.nx * kSamples, sy = c.ny * kSamples;
    const double mx = c.w / sx, my = c.h / sy;   // metres a sample
    std::vector<float> depth(static_cast<std::size_t>(sx) * sy, -1e9f);
    std::vector<int32_t> hit(depth.size(), -1);
    constexpr double kFacing = 0.1;   // (a face more edge-on than this shows nothing square on)
    // ...but it shows from the side: a glass tower's fins are a hand wide and an arm deep. So an upright face that sticks
    // out is laid open beside its edge, by the mean of tan(angle) up to 60 degrees off square, halved: one side is seen at a time.
    constexpr double kSideSeen = 0.33;
    struct Flat { double x[3], y[3], d[3], inv; };
    const auto lay = [&](const Tri& t, Flat& f, double open) {   // `open`: metres along the wall for each metre in from its outer edge
        for (int k = 0; k < 3; ++k) {
            const Vec3 r = t.v[k]->position - c.o;
            f.x[k] = dot(r, c.t) / mx; f.y[k] = dot(r, c.u) / my; f.d[k] = dot(r, c.n);
        }
        if (open != 0.0) {
            const double tip = std::max({f.d[0], f.d[1], f.d[2]});
            for (int k = 0; k < 3; ++k) f.x[k] += open * (tip - f.d[k]) / mx;
        }
        const double det = (f.x[1] - f.x[0]) * (f.y[2] - f.y[0]) - (f.x[2] - f.x[0]) * (f.y[1] - f.y[0]);
        f.inv = std::fabs(det) > 1e-9 ? 1.0 / det : 0.0;
    };
    const auto laid = [&](const Tri& t) {
        Flat f;
        const double side = dot(t.n, c.t);
        lay(t, f, std::fabs(dot(t.n, c.n)) < kFacing ? std::copysign(kSideSeen, side) : 0.0);
        return f;
    };
    const auto weights = [](const Flat& f, double x, double y, double& a, double& b) {
        a = ((x - f.x[0]) * (f.y[2] - f.y[0]) - (f.x[2] - f.x[0]) * (y - f.y[0])) * f.inv;   // of the second corner
        b = ((f.x[1] - f.x[0]) * (y - f.y[0]) - (x - f.x[0]) * (f.y[1] - f.y[0])) * f.inv;   // of the third
        return a >= -1e-6 && b >= -1e-6 && a + b <= 1.0 + 1e-6;
    };
    for (std::size_t i = 0; i < unit.nearTris.size(); ++i) {
        const Tri& t = unit.nearTris[i];
        const double facing = dot(t.n, c.n), side = dot(t.n, c.t);
        if (facing < kFacing && (facing < -kFacing || std::fabs(side) < 0.9)) continue;
        Flat f = laid(t);
        if (f.inv == 0.0 || std::min({f.d[0], f.d[1], f.d[2]}) > kOut || std::max({f.d[0], f.d[1], f.d[2]}) < -kIn) continue;
        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({f.x[0], f.x[1], f.x[2]})))), x1 = std::min(sx - 1, static_cast<int>(std::ceil(std::max({f.x[0], f.x[1], f.x[2]}))));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({f.y[0], f.y[1], f.y[2]})))), y1 = std::min(sy - 1, static_cast<int>(std::ceil(std::max({f.y[0], f.y[1], f.y[2]}))));
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                double a, b;
                if (!weights(f, x + 0.5, y + 0.5, a, b)) continue;
                const double d = f.d[0] * (1 - a - b) + f.d[1] * a + f.d[2] * b;
                const std::size_t at = static_cast<std::size_t>(y) * sx + x;
                if (d > kOut || d < -kIn || d <= depth[at]) continue;
                depth[at] = static_cast<float>(d);
                hit[at] = static_cast<int32_t>(i);
            }
    }
    Look open = c.flat;
    if (unit.openDecks && std::fabs(c.n.y) < 0.5) { open.matte = open.matte * kOpenDeck; open.shine = open.shine * kOpenDeck; }
    for (int ty = 0; ty < c.ny; ++ty)
        for (int tx = 0; tx < c.nx; ++tx) {
            Look sum{};
            int found = 0;
            for (int y = ty * kSamples; y < (ty + 1) * kSamples; ++y)
                for (int x = tx * kSamples; x < (tx + 1) * kSamples; ++x) {
                    const int32_t i = hit[static_cast<std::size_t>(y) * sx + x];
                    if (i < 0) {
                        if (unit.openDecks) { sum += open; ++found; }
                        continue;
                    }
                    const Tri& t = unit.nearTris[static_cast<std::size_t>(i)];
                    const Flat f = laid(t);
                    double a = 0, b = 0;
                    weights(f, x + 0.5, y + 0.5, a, b);
                    const Vec3 at = t.v[0]->position * (1 - a - b) + t.v[1]->position * a + t.v[2]->position * b;
                    sum += lookAt(t, 1 - a - b, a, b, at, parts, rooms);
                    ++found;
                }
            if (found > 0) c.looks[static_cast<std::size_t>(ty) * c.nx + tx] = sum.times(1.0 / found);
        }
}

// WHERE EACH PICTURE GOES: tallest first, each at the lowest place along the top of what is already down (a skyline).
void place(std::vector<Chart>& charts, int& width, int& height) {
    double texels = 0;
    int widest = 1;
    for (const Chart& c : charts) {
        texels += static_cast<double>(c.nx + 2 * kPad) * (c.ny + 2 * kPad);
        widest = std::max(widest, c.nx + 2 * kPad);
    }
    const auto four = [](int n) { return (n + 3) / 4 * 4; };
    width = four(std::max(widest, static_cast<int>(std::ceil(std::sqrt(texels) * 1.03))));
    std::vector<std::size_t> order(charts.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return charts[a].ny > charts[b].ny; });
    struct Step { int x, y, w; };
    std::vector<Step> top{{0, 0, width}};
    height = 0;
    for (const std::size_t i : order) {
        Chart& c = charts[i];
        const int w = c.nx + 2 * kPad, h = c.ny + 2 * kPad;
        std::size_t best = 0;
        int bestY = std::numeric_limits<int>::max();
        for (std::size_t k = 0; k < top.size() && top[k].x + w <= width; ++k) {
            int y = 0;
            for (std::size_t m = k; m < top.size() && top[m].x < top[k].x + w; ++m) y = std::max(y, top[m].y);
            if (y < bestY) { bestY = y; best = k; }
        }
        const int x = top[best].x;
        c.px = x + kPad;
        c.py = bestY + kPad;
        height = std::max(height, bestY + h);
        // the new step takes the place of those under it; the last of them may stick out past it
        std::size_t end = best;
        while (end < top.size() && top[end].x + top[end].w <= x + w) ++end;
        if (end < top.size() && top[end].x < x + w) {
            top[end].w -= x + w - top[end].x;
            top[end].x = x + w;
        }
        top.erase(top.begin() + static_cast<std::ptrdiff_t>(best), top.begin() + static_cast<std::ptrdiff_t>(end));
        top.insert(top.begin() + static_cast<std::ptrdiff_t>(best), {x, bestY + h, w});
    }
    height = four(height);
}

// ONE SQUARE'S PICTURES, and its mesh with its place in them.
void lay(std::vector<Chart>& cs, const std::vector<Unit>& units, FarPictures& f) {
    place(cs, f.width, f.height);
    const std::size_t bytes = static_cast<std::size_t>(f.width) * f.height * 4;
    f.colour.assign(bytes, 0);
    f.finish.assign(bytes, 0);
    f.glow.assign(bytes, 0);
    const auto byte = [](double v) { return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)); };
    const auto put = [&](std::vector<uint8_t>& to, std::size_t at, double r, double g, double b) {
        to[at] = byte(r); to[at + 1] = byte(g); to[at + 2] = byte(b); to[at + 3] = 255;
    };
    double used = 0;
    for (const Chart& c : cs) {
        f.charts += c.plain ? 0 : 1;
        used += static_cast<double>(c.nx) * c.ny;
        for (int y = -kPad; y < c.ny + kPad; ++y)
            for (int x = -kPad; x < c.nx + kPad; ++x) {
                const Look& l = c.looks[static_cast<std::size_t>(std::clamp(y, 0, c.ny - 1)) * c.nx + std::clamp(x, 0, c.nx - 1)];
                const Look::Made m = l.made();
                const std::size_t at = (static_cast<std::size_t>(c.py + y) * f.width + (c.px + x)) * 4;
                put(f.colour, at, m.colour.x, m.colour.y, m.colour.z);
                put(f.finish, at, l.occlusion, m.rough, m.metal);
                put(f.glow, at, m.glow.x / kFarGlowRange, m.glow.y / kFarGlowRange, m.glow.z / kFarGlowRange);
            }
        const Unit& unit = units[c.unit];
        for (const Tri& t : c.tris)
            for (const Vertex* from : t.v) {
                Vertex v = *from;
                const Vec3 r = v.position - c.o;
                const double a = c.plain ? 0.5 : dot(r, c.t) / std::max(c.w, 1e-6), b = c.plain ? 0.5 : dot(r, c.u) / std::max(c.h, 1e-6);
                v.u = static_cast<float>((c.px + a * c.nx) / f.width);
                v.v = static_cast<float>((c.py + b * c.ny) / f.height);
                v.color = Vec3(1, 1, 1);
                v.tangent = c.t;
                if (std::isfinite(unit.bottomY) && v.position.y <= unit.foot + 1e-3) v.position.y = std::min(v.position.y, unit.bottomY);
                f.mesh.indices.push_back(static_cast<uint32_t>(f.mesh.vertices.size()));
                f.mesh.vertices.push_back(v);
            }
    }
    f.used = used / (static_cast<double>(f.width) * f.height);
}

}  // namespace

std::vector<FarPictures> takeFarPictures(const std::vector<std::vector<FarLot>>& squares, double texel, const RoomLights& rooms) {
    std::vector<FarPictures> out(squares.size());
    PartLooks parts;
    for (int id = 0; id < static_cast<int>(PartId::Count); ++id) parts[static_cast<std::size_t>(id)] = partLook(static_cast<PartId>(id));
    std::vector<std::vector<Unit>> units(squares.size());
    std::vector<std::vector<Chart>> charts(squares.size());
    for (std::size_t s = 0; s < squares.size(); ++s) {
        for (const FarLot& fl : squares[s]) {
            for (const BuildingUnit& u : fl.lot->units) {
                Unit unit;
                unit.shape = growPlanBuilding(u.plan, u.params, u.baseY, FacadeDetail::Shape);
                if (unit.shape.parts.empty()) continue;
                unit.near = growPlanBuilding(u.plan, u.params, u.baseY, FacadeDetail::Flat);
                unit.foot = u.baseY;
                unit.bottomY = fl.bottomY;
                unit.openDecks = u.params.parkingDecks;
                units[s].push_back(std::move(unit));
            }
        }
        for (std::size_t i = 0; i < units[s].size(); ++i) {
            units[s][i].nearTris = trianglesOf(units[s][i].near);
            chartsOf(units[s][i], i, parts, rooms, texel, charts[s]);
        }
    }
    std::vector<std::pair<std::size_t, std::size_t>> work;
    for (std::size_t s = 0; s < squares.size(); ++s)
        for (std::size_t i = 0; i < charts[s].size(); ++i) work.emplace_back(s, i);
    sharedJobs().parallelFor(0, work.size(), [&](std::size_t k) {
        Chart& c = charts[work[k].first][work[k].second];
        takePicture(c, units[work[k].first][c.unit], parts, rooms);
    }, 8);
    sharedJobs().parallelFor(0, squares.size(), [&](std::size_t s) {
        if (!charts[s].empty()) lay(charts[s], units[s], out[s]);
    });
    return out;
}

}  // namespace engine
