#include "cloud_map.h"

#include "../../hash.h"            // lowbias32, hashPair, hashCell, unit24
#include "../../rt_math.h"         // smoothstep
#include "../procgen/noise.h"      // Noise: the gradient noise, its curl
#include <algorithm>
#include <cmath>
#include <vector>

namespace engine {

namespace {


// a grid square's k-th roll in [0, 1) (hash.h)
double roll(int64_t i, int64_t j, uint32_t salt, uint32_t k) {
    return unit24(hashCell(static_cast<uint32_t>(i), static_cast<uint32_t>(j), hashPair(salt, k)));
}
// the gradient noise as a 0..1 field (procgen/noise.h)
double field01(const Noise& n, double x, double z) { return 0.5 + 0.5 * n.noise2(x, z); }

// One cloud of a square: where, how big, which way it lies and how tall
struct Cell {
    double x = 0.0, z = 0.0, radius = 0.0;
    double ca = 1.0, sa = 0.0;   // its heading
    double height = 1.0;         // its own top, a share of its type's height
};

// One type's grid: its spacing, and how many cells a square holds on average for the coverage asked of it
struct Grid {
    double spacing = 1.0, perSquare = 0.0;
    // each square's mean cells over the map (and a square's margin round it), the air's field there: worked out once a
    // bake, not per texel
    int64_t i0 = 0, j0 = 0, ni = 0, nj = 0;
    std::vector<double> mean;
    std::vector<Cell> cells;          // every square's, one after another: rolled once a bake too
    std::vector<std::size_t> first;   // ...where each square's begin (and the last's end)
    const CloudTypeSpec* type = nullptr;
    uint32_t salt = 0;
    float slot = 0.0f;
};

// A cell's warped rim never lies further out than this many of its longest radii
constexpr double kRimMost = 1.5;

// The cells of `g` that can reach some point between (x0, z) and (x1, z), from the squares round it
void cellsInReach(const Grid& g, double x0, double x1, double z, std::vector<const Cell*>& found) {
    found.clear();
    if (g.perSquare <= 0.0) return;
    const double aspect = std::max(1.0, static_cast<double>(g.type->aspect));
    const int64_t iA = static_cast<int64_t>(std::floor(x0 / g.spacing)) - 1, iB = static_cast<int64_t>(std::floor(x1 / g.spacing)) + 1;
    const int64_t j = static_cast<int64_t>(std::floor(z / g.spacing));
    for (int64_t cj = std::max(j - 1, g.j0); cj <= std::min(j + 1, g.j0 + g.nj - 1); ++cj)
        for (int64_t ci = std::max(iA, g.i0); ci <= std::min(iB, g.i0 + g.ni - 1); ++ci) {
            const std::size_t square = static_cast<std::size_t>((cj - g.j0) * g.ni + (ci - g.i0));
            for (std::size_t m = g.first[square]; m < g.first[square + 1]; ++m) {
                const Cell& c = g.cells[m];
                const double dx = std::max({x0 - c.x, 0.0, c.x - x1}), dz = z - c.z, reach = c.radius * aspect * kRimMost;
                if (dx * dx + dz * dz <= reach * reach) found.push_back(&c);
            }
        }
    // (the ones that count for most first, each by how deep the run's middle lies in it: they settle the texel, and the
    //  rest are passed over before their noise. The order changes nothing else: every use of them is a largest-of)
    const double mid = 0.5 * (x0 + x1);
    auto depth = [&](const Cell* c) {
        const double dx = mid - c->x, dz = z - c->z;
        return (dx * dx + dz * dz) / (c->radius * c->radius);
    };
    std::sort(found.begin(), found.end(), [&](const Cell* a, const Cell* b) { return depth(a) < depth(b); });
}

// A footprint's area against its radius^2 x aspect x pi: the soft edge (full to a quarter of its radius, gone by its
// rim, warped) counts about this much of the ellipse as "under cloud" at the 0.5 footprint (measured: test_cloud_map)
constexpr double kAreaShare = 0.41;
// at most this many cells a grid square (an overcast's stratus overlap: several footprints' worth per square at 85 %)
constexpr int kMaxPerSquare = 16;
// the least a cell's rim warp scales its distance by: 1 + 0.45 x (two octaves' sum 0..1.5, less 0.75)
constexpr double kWarpLeast = 1.0 - 0.45 * 0.75;
// #385: how far from a cell's centre, in its longest radii, it can still matter -- its footprint (1 - smoothstep(0.25,
// 1, d), d shrunk by the warp at its least) must reach `need` (the larger of the cells so far and the masses).
// Generous by a hair (the bound is only ever loosened), so a skipped cell changes nothing.
inline double farthestThatCounts(double need) {
    if (need <= 0.0) return 1.0 / kWarpLeast + 1e-6;   // (anything inside the rim)
    if (need > 1.0) return 0.0;
    // 1 - smoothstep(0.25, 1, d) >= need  <=>  smoothstep's t <= the cubic's inverse at 1 - need
    const double s = std::clamp(1.0 - need, 0.0, 1.0);
    const double t = 0.5 - std::sin(std::asin(1.0 - 2.0 * s) / 3.0);
    return ((0.25 + 0.75 * std::clamp(t, 0.0, 1.0)) / kWarpLeast) * (1.0 + 1e-6) + 1e-9;
}

// A cell's radius from its roll: SKEWED to the small, as a real cloud field is -- many small cumulus, few big ones
// (the roll raised to `skew`; 1 even)
double cellRadius(const CloudTypeSpec& t, double rn, float skew) {
    return t.radiusMin + (t.radiusMax - t.radiusMin) * std::pow(rn, std::max(1.0, static_cast<double>(skew)));
}

// A CELL'S DOME (ADR-0796): how much of its height stands where its footprint is `f`, its square root -- all of it at the
// heart, none at the rim, so the map's top falls away to every cell's edge as a half ball's does.
// How thick a cell stands there (m), `height` its own top as a share of its type's:
double standing(const CloudTypeSpec& t, double height, double f) {
    return (t.top - t.base) * height * std::sqrt(std::clamp(f, 0.0, 1.0));
}
// ...and the least footprint at which the type's tallest cell stands thicker than `thick` (over 1: none does)
double footprintToStand(const CloudTypeSpec& t, double thick) {
    const double share = std::max(0.0, thick) / std::max(1.0, static_cast<double>(t.top - t.base));
    return share * share;
}

}  // namespace

void cloudCirrusSweep(uint32_t seed, float& x, float& z) {
    const double a = unit24(hashPair(seed, 0xC1A2u)) * PI;
    x = static_cast<float>(std::cos(a));
    z = static_cast<float>(std::sin(a));
}

std::array<float, 4> cloudTypeWeights(float typeLo, float typeHi) {
    std::array<float, 4> w{};
    const float lo = std::clamp(std::min(typeLo, typeHi), 0.0f, 1.0f), hi = std::clamp(std::max(typeLo, typeHi), 0.0f, 1.0f);
    if (hi - lo < 1e-3f) {
        w[static_cast<std::size_t>(std::lround(lo * 3.0f))] = 1.0f;
        return w;
    }
    float sum = 0.0f;
    for (int k = 0; k < 4; ++k) {
        const float a = std::max(lo, k / 3.0f - 1.0f / 6.0f), b = std::min(hi, k / 3.0f + 1.0f / 6.0f);
        w[static_cast<std::size_t>(k)] = std::max(0.0f, b - a);
        sum += w[static_cast<std::size_t>(k)];
    }
    for (float& x : w) x /= sum;
    return w;
}

float cloudBaseFor(const CloudBook& book, float typeLo) {
    const float axis = std::clamp(typeLo, 0.0f, 1.0f) * 3.0f;
    const std::size_t i = std::min<std::size_t>(2, static_cast<std::size_t>(axis));
    return book.types[i].base + (book.types[i + 1].base - book.types[i].base) * (axis - static_cast<float>(i));
}

void bakeCloudMap(const CloudBook& book, const CloudMapInputs& in, CloudMapImage& out) {
    const int n = book.mapSize;
    const double texel = static_cast<double>(book.mapExtent) / n;
    out.size = n;
    out.extent = book.mapExtent;
    out.inputs = in;
    // the corner snapped to the texel grid, so a rebake lands its texels where the last one's were
    out.originX = std::floor((in.centreX - 0.5 * book.mapExtent) / texel) * texel;
    out.originZ = std::floor((in.centreZ - 0.5 * book.mapExtent) / texel) * texel;
    out.rgba.assign(static_cast<std::size_t>(n) * n * 4, 0);

    const float cover = std::clamp(in.coverage, 0.0f, 1.0f);
    // THE HIGH AIR (ADR-0797): two octaves of gradient noise, longer along the sweep than across it
    float sweepX = 1.0f, sweepZ = 0.0f;
    cloudCirrusSweep(in.seed, sweepX, sweepZ);
    const Noise highAirNoise(hashPair(in.seed, 0x0C1Bu));
    // THE AIR's ORGANISATION: clouds bunch into fields and lines along the wind with clear air between, they are not
    // sprinkled evenly (the map from above was speckle: Glenn's "dense in the sky all the time"). A slow moisture
    // field, stretched along the sweep into streets, scales how many cells each square holds -- its mean about one,
    // so the cover asked for stays the sky's average. (Where the weather is simulated this is the least there is: ADR-0813.)
    // (a heavy sky is even -- an overcast's deck, a storm's mass: the bunching gives way as the cover passes 60 %)
    const double org = std::clamp(static_cast<double>(book.organisation), 0.0, 1.0) *
                       (1.0 - smoothstep(0.6, 0.9, static_cast<double>(cover)));
    const Noise airNoise(hashPair(in.seed, 0xA1F0u));
    // (the raw field: zero over wide clear stretches, rising into the fields; then scaled so its mean over the map
    // is one -- sampled, so the coverage stays the sky's average whatever its shape)
    // THE EDDIES (Glenn, 2026-11-08: "swirls and eddies in the wind that would guide the clouds"): the field read
    // through a swirling flow -- the curl of a slow noise (divergence-free: it turns and shears, never piles up), two
    // scales, so the fields and the cirrus wrap round eddies of ~10-30 km. (Part C's wind will be the real one.)
    const Noise eddyNoise(hashPair(in.seed, 0xEDD1u));
    auto swirl = [&](double& x, double& z) {
        const double scales[2] = {30000.0, 11000.0}, amps[2] = {4500.0, 1500.0};
        for (int o = 0; o < 2; ++o) {
            double cx = 0.0, cz = 0.0;
            eddyNoise.curl2(x / scales[o] + 17.3 * o, z / scales[o], cx, cz);   // (Noise::curl2: the shared curl)
            x += amps[o] * cx;
            z += amps[o] * cz;
        }
    };
    auto rawField = [&](double x, double z) {
        swirl(x, z);
        const double a = x * sweepX + z * sweepZ, b = -x * sweepZ + z * sweepX;
        const double nv = 0.6 * field01(airNoise, a / 24000.0, b / 8000.0) + 0.4 * field01(airNoise, a / 9000.0 + 31.7, b / 3500.0);
        return smoothstep(0.42, 0.72, nv);
    };
    // (sampled over a fixed 200 km round the world's origin, not the map's window: a cell's fate must not depend on
    // where the map is -- two bakes agree where they meet)
    std::vector<double> samples;
    samples.reserve(64 * 64);
    double fieldMean = 0.0;
    for (int s = 0; s < 64; ++s)
        for (int t = 0; t < 64; ++t) {
            samples.push_back(rawField((s + 0.5) / 64.0 * 200000.0 - 100000.0, (t + 0.5) / 64.0 * 200000.0 - 100000.0));
            fieldMean += samples.back();
        }
    fieldMean = std::max(1e-3, fieldMean / samples.size());
    for (double& f : samples) f = 1.0 - org + org * f / fieldMean;
    auto airField = [&](double x, double z) { return 1.0 - org + org * rawField(x, z) / fieldMean; };
    const std::array<float, 4> w = cloudTypeWeights(in.typeLo, in.typeHi);
    const Noise rimNoise(hashPair(in.seed, 0x51A7u));   // (the cells' rims; offset per type)
    std::array<Grid, 4> grids{};
    std::array<double, 4> meanAreaOf{};
    // THE CELLS AS A POISSON FIELD: footprints dropped at random cover 1 - exp(-cells per m^2 x a footprint's area)
    // of the sky, so the coverage asked for is reached exactly by -ln(1 - coverage) footprints' worth per m^2, shared
    // by the types as the weather's range spreads them -- an overcast's stratus overlapping into a deck
    // ...and where the field bunches them, the dense parts overlap and saturate: so the footprints' worth per m^2 is
    // solved over the field's samples, the mean of 1 - exp(-lambda x field) brought to the cover asked (bisection)
    double lambdaArea = -std::log(std::max(1e-4, 1.0 - static_cast<double>(cover)));
    if (org > 0.0 && cover > 0.0f) {
        double lo = 0.0, hi = 20.0;
        for (int it = 0; it < 40; ++it) {
            const double mid = 0.5 * (lo + hi);
            double got = 0.0;
            for (double f : samples) got += 1.0 - std::exp(-mid * f);
            (got / samples.size() < cover ? lo : hi) = mid;
        }
        lambdaArea = 0.5 * (lo + hi);
    }
    constexpr double kInversionEdge = 250.0;   // (m; as the simulation's own wall, weather_sim.cpp)
    for (int k = 0; k < 4; ++k) {
        Grid& g = grids[static_cast<std::size_t>(k)];
        const CloudTypeSpec& t = book.types[static_cast<std::size_t>(k)];
        g.type = &t;
        g.slot = k / 3.0f;
        g.salt = hashPair(in.seed, 0x632BE5ABu + static_cast<uint32_t>(k));
        g.spacing = 2.6 * t.radiusMax * std::sqrt(static_cast<double>(t.aspect));
        // (the mean r^2 of the skewed draw, sampled)
        double meanR2 = 0.0;
        for (int s = 0; s < 256; ++s) {
            const double r = cellRadius(t, (s + 0.5) / 256.0, book.sizeSkew);
            meanR2 += r * r / 256.0;
        }
        const double meanArea = PI * meanR2 * t.aspect * kAreaShare;
        meanAreaOf[k] = meanArea;
        g.perSquare = std::min(static_cast<double>(kMaxPerSquare),
                               lambdaArea * w[static_cast<std::size_t>(k)] * g.spacing * g.spacing / meanArea);
        if (in.field) g.perSquare = 1.0;   // (each square its own, from the simulation)
        if (g.perSquare <= 0.0) continue;
        g.i0 = static_cast<int64_t>(std::floor(out.originX / g.spacing)) - 1;
        g.j0 = static_cast<int64_t>(std::floor(out.originZ / g.spacing)) - 1;
        g.ni = static_cast<int64_t>(std::ceil(book.mapExtent / g.spacing)) + 3;
        g.nj = g.ni;
        g.mean.resize(static_cast<std::size_t>(g.ni * g.nj));
        for (int64_t b = 0; b < g.nj; ++b)
            for (int64_t a = 0; a < g.ni; ++a) {
                const double ax = (g.i0 + a + 0.5) * g.spacing, az = (g.j0 + b + 0.5) * g.spacing;
                double m = 0.0;
                if (in.field) {
                    // the simulation's cloud here, as footprints' worth per m^2, shared by the types its convection leans
                    // to (this type's share of a narrow range round that point on the axis)
                    const double wx = ax - in.driftX, wz = az - in.driftZ;
                    const double c = std::min(0.97, static_cast<double>(in.field->coverAt(wx, wz)));
                    const double t = in.typeLo + (in.typeHi - in.typeLo) * in.field->convectionAt(wx, wz);
                    const std::array<float, 4> share = cloudTypeWeights(static_cast<float>(t - 0.08), static_cast<float>(t + 0.08));
                    // ...and what the weather's own scatter has over that (ADR-0813), of the types it spreads over
                    const double simulated = -std::log(1.0 - c);
                    const double above = smoothstep(in.inversion - kInversionEdge, in.inversion + kInversionEdge,
                                                    static_cast<double>(in.field->heightAt(wx, wz)));
                    const double more = std::max(0.0, lambdaArea * airField(ax, az) * (1.0 - above) - simulated);
                    m = (simulated * share[static_cast<std::size_t>(k)] + more * w[static_cast<std::size_t>(k)]) *
                        g.spacing * g.spacing / meanAreaOf[k];
                } else {
                    m = g.perSquare * airField(ax, az);
                }
                g.mean[static_cast<std::size_t>(b * g.ni + a)] = std::min(static_cast<double>(kMaxPerSquare), m);
            }
        g.first.reserve(g.mean.size() + 1);
        for (int64_t b = 0; b < g.nj; ++b)
            for (int64_t a = 0; a < g.ni; ++a) {
                g.first.push_back(g.cells.size());
                // the whole part of the square's mean, and one more by the fraction's odds
                const int64_t ci = g.i0 + a, cj = g.j0 + b;
                const double mean = g.mean[static_cast<std::size_t>(b * g.ni + a)];
                const int whole = static_cast<int>(mean);
                const int count = whole + (roll(ci, cj, g.salt, 0) < mean - whole ? 1 : 0);
                for (int m = 0; m < count; ++m) {
                    const uint32_t o = 8u * static_cast<uint32_t>(m);
                    const double rn = roll(ci, cj, g.salt, o + 1), ang = roll(ci, cj, g.salt, o + 4) * PI;
                    Cell c;
                    c.x = (ci + roll(ci, cj, g.salt, o + 2)) * g.spacing;
                    c.z = (cj + roll(ci, cj, g.salt, o + 3)) * g.spacing;
                    c.radius = cellRadius(t, rn, book.sizeSkew);
                    c.ca = std::cos(ang);
                    c.sa = std::sin(ang);
                    c.height = std::clamp(t.low + (1.0 - t.low) * rn + 0.15 * (roll(ci, cj, g.salt, o + 5) - 0.5), 0.15, 1.0);
                    g.cells.push_back(c);
                }
            }
        g.first.push_back(g.cells.size());
    }

    // A type's height where a mass passes into it from a lower one: `share` 0 it stands no thicker than the lower
    // type's, 1 its own whole height (as a share of that)
    auto riseFrom = [&](int lower, int kind, double share) {
        const CloudTypeSpec& a = book.types[static_cast<std::size_t>(lower)];
        const CloudTypeSpec& b = book.types[static_cast<std::size_t>(kind)];
        const double from = std::min(1.0, (a.top - a.base) / std::max(1.0, static_cast<double>(b.top - b.base)));
        return from + (1.0 - from) * smoothstep(0.0, 1.0, share);
    };
    // how convective a raining deck is where it begins to tower, and where it towers whole
    constexpr double kTowersFrom = 0.6, kTowersFull = 0.95;
    // a cloud less than this share of the thickest one's thickness does not count where they meet, and how steeply the
    // thicker one rules
    constexpr double kCounts = 0.7, kRules = 10.0;
    // a mass's top rolls: this much of its height, over swells this long (m)
    constexpr double kSwell = 0.45, kSwellLong = 6000.0, kSwellShort = 2300.0;

    // the high air's noise lies about a half; this far to each side of it is spread over 0..1 (measured: test_cloud_map)
    constexpr double kHighSpread = 0.24;

    constexpr int kRun = 16;   // texels along a row that share one gathering of cells

    auto rows = [&](int j0, int j1) {
        for (int j = j0; j < j1; ++j) {
            const double z = out.originZ + (j + 0.5) * texel;
            // THE CELLS IN REACH of a short run of texels, gathered once a run: neighbours along a row ask of the same
            // few, and each texel looking through nine squares for every type was most of a storm's bake
            std::array<std::vector<const Cell*>, 4> nearby;
            for (int i = 0; i < n; ++i) {
                const double x = out.originX + (i + 0.5) * texel;
                if (i % kRun == 0) {
                    const double x1 = x + (kRun - 1) * texel;
                    for (std::size_t k = 0; k < grids.size(); ++k) cellsInReach(grids[k], x, x1, z, nearby[k]);
                }
                // THE SIMULATION's SOLID CLOUD and A RAINING STATE's CLOSED BASE (below), read first: they decide the
                // texel wherever they beat the cells, so a cell that cannot reach them is skipped unshaded (#385: under
                // a storm's deck every square holds the most cells, and the bake went from 0.6 s to 4+ s)
                double massBest = 0.0;
                float massSlot = 0.0f;
                double massHeight = 1.0;   // its top, as a share of its type's height
                double lastNeed = -1.0, lastFar = 0.0;   // (#385: the reach for the last need, kept)
                if (in.field) {
                    const double wx = x - in.driftX, wz = z - in.driftZ;
                    const double c = static_cast<double>(in.field->coverAt(wx, wz));
                    // THE SIMULATION's SOLID CLOUD: where it says the sky is closed, one continuous mass -- the
                    // structures no scatter of cells makes (a merged afternoon mass over a mountain, a front's deck)
                    const double mass = smoothstep(0.55, 0.92, c);
                    if (mass > massBest) {
                        massBest = mass;
                        const double t = in.typeLo + (in.typeHi - in.typeLo) * in.field->convectionAt(wx, wz);
                        // (its type the nearest on the axis, but its height eased between the types': a deck that
                        //  convects a little more stands a little taller. By the type alone its top jumped from 2.7 to
                        //  9 km between one texel and the next, a cliff along every edge of a storm's core)
                        const double axis = std::clamp(t, 0.0, 1.0) * 3.0;
                        const int kind = static_cast<int>(std::lround(axis));
                        massSlot = static_cast<float>(kind) / 3.0f;
                        massHeight = kind > 0 ? riseFrom(kind - 1, kind, 2.0 * (axis - (kind - 0.5))) : 1.0;
                    }
                    // A RAINING STATE's THICK CLOUD IS A CLOSED BASE (ADR-0634, ADR-0637; Glenn: "gray skies and heavy
                    // with clouds"): rain falls from a solid deck, not from between puffs -- where a state that rains
                    // past a sun shower has thick cloud (the rain cap's own rule), the cloud is one closed mass: a low
                    // nimbostratus base where the air is steady (the stratus slot), a cumulonimbus where it convects.
                    // From the cloud, not the rain falling: a storm's sky closes at once, its rain builds under it
                    if (in.rainMmH > 0.0f) {
                        const double base = smoothstep(0.0, static_cast<double>(in.sunShowerMmH), static_cast<double>(in.rainMmH)) *
                                            smoothstep(static_cast<double>(in.thickFrom), static_cast<double>(in.thickFull), c);
                        if (base > massBest) {
                            massBest = base;
                            const double conv = in.field->convectionAt(wx, wz);
                            const bool towers = conv > kTowersFrom;
                            massSlot = towers ? 1.0f : 0.0f;
                            massHeight = towers ? riseFrom(0, 3, (conv - kTowersFrom) / (kTowersFull - kTowersFrom)) : 1.0;
                        }
                    }
                }
                double best = 0.0;
                // the cloud that STANDS here: the thickest of the cells and the masses.
                // (It was the one with the widest footprint: where a low deck's heart met a tower's side the deck won,
                //  and the tower was cut off in a cliff.)
                double stands = 0.0;
                std::array<double, 4> thickOf{};   // ...the thickest of each type
                if (massBest > 0.0) {
                    const CloudTypeSpec& t = book.types[static_cast<std::size_t>(std::lround(massSlot * 3.0f))];
                    const double swell = 0.6 * field01(rimNoise, x / kSwellLong, z / kSwellLong) +
                                         0.4 * field01(rimNoise, x / kSwellShort + 5.7, z / kSwellShort);
                    massHeight *= 1.0 - kSwell * smoothstep(0.3, 0.7, swell);
                    stands = standing(t, massHeight, massBest);
                    thickOf[static_cast<std::size_t>(std::lround(massSlot * 3.0f))] = stands;
                }
                // (the tallest type first: once a tower stands here most lower cells cannot count)
                for (std::size_t kind = grids.size(); kind-- > 0;) {
                    const Grid& g = grids[kind];
                    if (g.perSquare <= 0.0) continue;
                    const CloudTypeSpec& t = *g.type;
                    double& mine = thickOf[kind];
                    const double longestAspect = std::max(1.0, static_cast<double>(t.aspect));
                    // (#385: once the cells so far or the masses decide this texel, no cell of the type can matter)
                    const double need = std::min(std::max(best, massBest), footprintToStand(t, kCounts * stands));
                    if (need != lastNeed) { lastNeed = need; lastFar = farthestThatCounts(need); }
                    if (lastFar <= 0.0) continue;
                    for (const Cell* found : nearby[kind]) {
                        const Cell& cell = *found;
                        const double dx = x - cell.x, dz = z - cell.z, r = cell.radius;
                        // (as far as it can matter, in its own radii: farthestThatCounts, or the edge of its warped rim)
                        const double reach = r * longestAspect * std::min(lastFar, kRimMost);
                        if (dx * dx + dz * dz > reach * reach) continue;
                        // (whether the most this cell can give here, `near` its centre in its own radii with the
                        //  rim's warp at its lowest, changes anything: a wider footprint than the clouds so far,
                        //  or a thicker cloud than its own type's and than kCounts of the thickest. If not it is
                        //  skipped before its noise)
                        auto counts = [&](double near) {
                            const double most = 1.0 - smoothstep(0.25, 1.0, near * kWarpLeast);
                            return most > std::max(best, massBest) ||
                                   standing(t, cell.height, most) > std::max(mine, kCounts * stands);
                        };
                        const double u = (dx * cell.ca + dz * cell.sa) / (r * t.aspect), v = (-dx * cell.sa + dz * cell.ca) / r;
                        if (!counts(std::sqrt(u * u + v * v))) continue;
                        // the rim warped by two octaves of noise at the cell's own scale: a cloud, not a disc
                        const double warp = field01(rimNoise, x / (0.7 * r) + 11.0 * g.slot, z / (0.7 * r)) +
                                            0.5 * field01(rimNoise, x / (0.3 * r) - 7.0 * g.slot, z / (0.3 * r) + 3.1) - 0.75;
                        const double d = std::sqrt(u * u + v * v) * (1.0 + 0.45 * warp);
                        const double f = 1.0 - smoothstep(0.25, 1.0, d);   // (a long soft edge, for the billows to cut into)
                        best = std::max(best, f);
                        const double thick = standing(t, cell.height, f);
                        mine = std::max(mine, thick);
                        stands = std::max(stands, thick);
                    }
                }
                best = std::max(best, massBest);
                // WHERE TWO TYPES MEET they pass into each other: the slot and the thickness are the types' own, weighed
                // by how thick each stands (steeply: the thicker one rules but where they are near equal), so a deck's
                // look does not change along a line.
                double slotSum = 0.0, thickSum = 0.0, weightSum = 0.0;
                for (std::size_t k = 0; k < 4; ++k) {
                    if (thickOf[k] <= kCounts * stands || stands <= 0.0) continue;
                    const double w = std::pow(thickOf[k] / stands, kRules);
                    weightSum += w;
                    slotSum += w * static_cast<double>(k) / 3.0;
                    thickSum += w * thickOf[k];
                }
                const double slot = weightSum > 0.0 ? slotSum / weightSum : 0.0;
                double height = 0.0;   // that thickness as a share of the blended type's own height (as the march blends it)
                if (weightSum > 0.0) {
                    const double axis = slot * 3.0;
                    const std::size_t i = std::min<std::size_t>(2, static_cast<std::size_t>(axis));
                    const CloudTypeSpec &a = book.types[i], &b = book.types[i + 1];
                    const double span = (a.top - a.base) + ((b.top - b.base) - (a.top - a.base)) * (axis - static_cast<double>(i));
                    height = std::clamp(thickSum / weightSum / std::max(1.0, span), 0.0, 1.0);
                }
                double sx = x, sz = z;
                swirl(sx, sz);   // (the high cloud wraps round the same eddies)
                const double along = sx * sweepX + sz * sweepZ, across = -sx * sweepZ + sz * sweepX;
                const double highNoise = 0.7 * field01(highAirNoise, along / 15000.0, across / 7000.0) +
                                         0.3 * field01(highAirNoise, along / 5000.0 + 53.0, across / 2400.0);
                const double highAir = smoothstep(0.5 - kHighSpread, 0.5 + kHighSpread, highNoise);
                uint8_t* p = &out.rgba[(static_cast<std::size_t>(j) * n + i) * 4];
                p[0] = static_cast<uint8_t>(std::lround(std::clamp(best, 0.0, 1.0) * 255.0));
                p[1] = static_cast<uint8_t>(std::lround(slot * 255.0));
                p[2] = static_cast<uint8_t>(std::lround(height * 255.0));
                p[3] = static_cast<uint8_t>(std::lround(highAir * 255.0));
            }
        }
    };
    // (on the caller's thread, row by row: CloudMapSystem's bake runs on a worker of its own beside the frame, and
    // the shared pool -- parallelRows -- is the frame's, where a bake's tens of ms of rows would stall its jobs)
    rows(0, n);
}

float cloudMapCover(const CloudMapImage& map, float footprint) {
    if (map.size <= 0) return 0.0f;
    const uint8_t cut = static_cast<uint8_t>(std::lround(std::clamp(footprint, 0.0f, 1.0f) * 255.0f));
    std::size_t under = 0;
    for (std::size_t i = 0; i < map.rgba.size(); i += 4)
        if (map.rgba[i] >= cut) ++under;
    return static_cast<float>(static_cast<double>(under) / (static_cast<double>(map.size) * map.size));
}

}  // namespace engine
