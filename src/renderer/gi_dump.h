#pragma once
// THE LIGHT PROBES, READ BACK (`gi? x y z`, room-probes plan step 0a): one copy of the probes' slot table and their
// irradiance atlas, taken on request, and what the probes round a point hold -- so how much light a room's probes
// gathered is a number, not a judgement of a screenshot. The renderer fills GiProbeDump; giDumpReport reads it.
#include "../rt_math.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace engine {

struct GiProbeDump {
    bool valid = false;
    int perRow = 1, rows = 1, probes = 0;                  // the atlas's layout (probes along a row, rows)
    float origin[2][4] = {};                               // each box: its first probe's grid index, its spacing (w)
    int counts[2][4] = {};                                 // each box: probes along x, y, z; its first slot (w)
    std::vector<float> probeSlots;                                // 4 a slot: the probe's grid index, 1 live / 0 dead / -1 unfilled
    std::vector<uint16_t> irradiance;                      // the atlas, RGBA16F, (perRow * 8) x (rows * 8), E / pi
    int roomFirst = 0, roomCount = 0;                      // the room probes' slots (room-probes plan step 2)
    // THE ROOM GRIDS AS THE SHADER HAS THEM (gi_common.glsl giRoomGrid): 16 floats a grid -- centre x z, u x z | the
    // probes' half span along u and across, lowest y, highest y | counts along u, up, across and the grid's first slot
    // (int bits) | its ready weight -- and the inset the lookup widens each box by (m)
    std::vector<float> roomGrids;
    float roomInset = 0.35f;
    float exposure = 1.0f;                                 // the frame's (pre-exposure) and the level's ambient strength
    float ambient = 1.0f;
};

inline float giHalfToFloat(uint16_t h) {
    const uint32_t s = (h >> 15) & 1u, e = (h >> 10) & 31u, m = h & 1023u;
    float v;
    if (e == 0) v = std::ldexp(static_cast<float>(m), -24);
    else if (e == 31) v = m ? NAN : INFINITY;
    else v = std::ldexp(static_cast<float>(m | 1024u), static_cast<int>(e) - 25);
    return s ? -v : v;
}

// (gi_common.glsl's octahedral map, giOctEncode: a direction to the tile's -1..1 square)
inline void giOctEncodeCpu(Vec3 n, float& u, float& v) {
    const double s = std::abs(n.x) + std::abs(n.y) + std::abs(n.z);
    n = n * (1.0 / s);
    double px = n.x, pz = n.z;
    if (n.y < 0) {
        const double wx = (1.0 - std::abs(pz)) * (px >= 0 ? 1.0 : -1.0), wz = (1.0 - std::abs(px)) * (pz >= 0 ? 1.0 : -1.0);
        px = wx;
        pz = wz;
    }
    u = static_cast<float>(px);
    v = static_cast<float>(pz);
}

// a probe slot's stored E / pi toward `dir`, red green blue (the nearest texel of its 6 x 6 tile)
inline Vec3 giDumpRgb(const GiProbeDump& d, int slot, const Vec3& dir) {
    float u, v;
    giOctEncodeCpu(dir, u, v);
    const int tx = std::min(5, std::max(0, static_cast<int>((u * 0.5f + 0.5f) * 6.0f)));
    const int ty = std::min(5, std::max(0, static_cast<int>((v * 0.5f + 0.5f) * 6.0f)));
    const int x = (slot % d.perRow) * 8 + 1 + tx, y = (slot / d.perRow) * 8 + 1 + ty;
    const std::size_t at = (static_cast<std::size_t>(y) * static_cast<std::size_t>(d.perRow * 8) + static_cast<std::size_t>(x)) * 4;
    if (at + 2 >= d.irradiance.size()) return Vec3(0, 0, 0);
    return Vec3(giHalfToFloat(d.irradiance[at]), giHalfToFloat(d.irradiance[at + 1]), giHalfToFloat(d.irradiance[at + 2]));
}

// ...its luminance
inline float giDumpLuminance(const GiProbeDump& d, int slot, const Vec3& dir) {
    const Vec3 c = giDumpRgb(d, slot, dir);
    return static_cast<float>(0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z);
}

// WHICH ROOM GRID HOLDS P, as the scene pass picks it (gi_common.glsl giRoomGridAt, for a point: no step off a
// surface): its index in d.roomGrids / 16, -1 none
inline int giDumpRoomGridAt(const GiProbeDump& d, const Vec3& P) {
    const int n = static_cast<int>(d.roomGrids.size() / 16);
    for (int i = 0; i < n; ++i) {
        const float* g = &d.roomGrids[static_cast<std::size_t>(i) * 16];
        const double dx = P.x - g[0], dz = P.z - g[1];
        const double su = dx * g[2] + dz * g[3], sv = dx * -g[3] + dz * g[2];
        if (std::abs(su) <= g[4] + d.roomInset && std::abs(sv) <= g[5] + d.roomInset && P.y >= g[6] - d.roomInset &&
            P.y <= g[7] + d.roomInset)
            return i;
    }
    return -1;
}

// THE ROOM GRID'S LINE: the grid the shader reads at P (a surface inside a room takes its own room's probes, not the
// camera's box), its eight probes round P by the shader's indexing, each live or dead, and their trilinear mean as a
// 0.7 surface would show it, facing up, down and sideways (the shader also weighs each probe by which side of the
// surface it is on: a point has no side)
inline std::string giDumpRoomReport(const GiProbeDump& d, const Vec3& P) {
    const int i = giDumpRoomGridAt(d, P);
    char line[320];
    if (i < 0) {
        std::snprintf(line, sizeof line, "room grid: none holds the point (%zu grids); a surface here takes the camera grid |",
                      d.roomGrids.size() / 16);
        return line;
    }
    const float* g = &d.roomGrids[static_cast<std::size_t>(i) * 16];
    int n[4];
    std::memcpy(n, g + 8, sizeof n);
    const double dx = P.x - g[0], dz = P.z - g[1];
    const double su = dx * g[2] + dz * g[3], sv = dx * -g[3] + dz * g[2];
    auto at = [](double s, double lo, double span, int count) {
        return count > 1 ? std::clamp((s - lo) / std::max(span, 1e-4) * (count - 1), 0.0, static_cast<double>(count - 1)) : 0.0;
    };
    const double gx = at(su, -g[4], 2.0 * g[4], n[0]), gy = at(P.y, g[6], g[7] - g[6], n[1]), gz = at(sv, -g[5], 2.0 * g[5], n[2]);
    const int bx = std::min(static_cast<int>(std::floor(gx)), std::max(n[0] - 2, 0)),
              by = std::min(static_cast<int>(std::floor(gy)), std::max(n[1] - 2, 0)),
              bz = std::min(static_cast<int>(std::floor(gz)), std::max(n[2] - 2, 0));
    const double tx = gx - bx, ty = gy - by, tz = gz - bz;
    std::string out;
    std::snprintf(line, sizeof line,
                  "room grid %d of %zu holds the point: centre (%.2f %.2f), %.2f x %.2f m, y %.2f..%.2f, %d x %d x %d probes, "
                  "ready %.2f |", i, d.roomGrids.size() / 16, g[0], g[1], 2.0 * g[4], 2.0 * g[5], g[6], g[7], n[0], n[1], n[2], g[12]);
    out += line;
    const Vec3 dirs[3] = {Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)};
    double sum[3] = {0, 0, 0}, wsum = 0;
    int live = 0, dead = 0, unfilled = 0;
    for (int k = 0; k < 8; ++k) {
        const int ox = k & 1, oy = (k >> 1) & 1, oz = (k >> 2) & 1;
        const int cx = std::min(bx + ox, n[0] - 1), cy = std::min(by + oy, n[1] - 1), cz = std::min(bz + oz, n[2] - 1);
        const int slot = d.roomFirst + n[3] + (cx * n[2] + cz) * n[1] + cy;
        if (slot < 0 || static_cast<std::size_t>(slot) * 4 + 3 >= d.probeSlots.size()) continue;
        const float* s = &d.probeSlots[static_cast<std::size_t>(slot) * 4];
        const char* state = s[3] < -1.5f ? "no probe" : s[3] < 0.0f ? "unfilled" : s[3] < 0.5f ? "dead" : "live";
        float L[3];
        for (int j = 0; j < 3; ++j) L[j] = giDumpLuminance(d, slot, dirs[j]);
        std::snprintf(line, sizeof line, " (%.2f %.2f %.2f) %s up %.4g down %.4g side %.4g |", s[0], s[1], s[2], state, L[0], L[1], L[2]);
        out += line;
        if (s[3] < 0.0f) { ++unfilled; continue; }
        if (s[3] < 0.5f) { ++dead; continue; }
        ++live;
        const double w = (ox ? tx : 1 - tx) * (oy ? ty : 1 - ty) * (oz ? tz : 1 - tz);
        for (int j = 0; j < 3; ++j) sum[j] += L[j] * w;
        wsum += w;
    }
    if (wsum > 1e-5) {
        const double k = d.ambient * d.exposure * 0.7 / wsum;
        std::snprintf(line, sizeof line,
                      " room grid: %d live, %d dead, %d unfilled: a 0.7 surface facing up (a floor) %.3g, down (a ceiling) %.3g, "
                      "sideways %.3g (display, before the tone map) |", live, dead, unfilled, sum[0] * k, sum[1] * k, sum[2] * k);
    } else {
        std::snprintf(line, sizeof line, " room grid: %d live, %d dead, %d unfilled: no live probe round the point |", live, dead,
                      unfilled);
    }
    out += line;
    return out;
}

// THE REPORT: first the room grid the shader reads at P (giDumpRoomReport), then the eight probes of the camera's fine
// box round P -- grid index, live or dead, and the light each holds up, down
// and sideways (E / pi luminance, engine units) -- and their mean as a surface would see it: times the ambient strength
// and the exposure, so a display value of ~0.18 on a 0.7 wall reads as mid grey before the tone map
inline std::string giDumpReport(const GiProbeDump& d, const Vec3& P) {
    if (!d.valid) return "no probes read back yet";
    const int c = 0;
    const double sp = d.origin[c][3];
    if (sp <= 0) return "the fine box is off";
    const int nx = d.counts[c][0], ny = d.counts[c][1], nz = d.counts[c][2];
    const int bx = static_cast<int>(std::floor(P.x / sp)), by = static_cast<int>(std::floor(P.y / sp)), bz = static_cast<int>(std::floor(P.z / sp));
    auto mod = [](int a, int n) { return ((a % n) + n) % n; };
    char line[256];
    std::string out;
    // (the box's own probes held in no slot at all: 0 once the box has settled; many when two places share a slot and
    //  overwrite each other -- the flicker of a wrong slot wrap -- however the wrap maps them)
    int held = 0;
    const int places = nx * ny * nz;
    for (int k = d.counts[c][3]; k < d.counts[c][3] + places && static_cast<std::size_t>(k) * 4 + 3 < d.probeSlots.size(); ++k) {
        const float* s = &d.probeSlots[static_cast<std::size_t>(k) * 4];
        const int x = static_cast<int>(s[0]) - static_cast<int>(d.origin[c][0]), y = static_cast<int>(s[1]) - static_cast<int>(d.origin[c][1]),
                  z = static_cast<int>(s[2]) - static_cast<int>(d.origin[c][2]);
        if (s[3] >= 0.0f && x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz) ++held;
    }
    std::snprintf(line, sizeof line, "exposure %.4g, ambient %.2f | ", d.exposure, d.ambient);
    out += line;
    out += giDumpRoomReport(d, P);
    std::snprintf(line, sizeof line, " camera grid: fine box %.2f m, %d of %d places held by no slot |", sp, places - held, places);
    out += line;
    const Vec3 dirs[3] = {Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)};
    double sum[3] = {0, 0, 0};
    int live = 0;
    for (int k = 0; k < 8; ++k) {
        const int gx = bx + (k & 1), gy = by + ((k >> 1) & 1), gz = bz + ((k >> 2) & 1);
        const int slot = d.counts[c][3] + (mod(gy, ny) * nz + mod(gz, nz)) * nx + mod(gx, nx);
        if (slot < 0 || static_cast<std::size_t>(slot) * 4 + 3 >= d.probeSlots.size()) continue;
        const float* s = &d.probeSlots[static_cast<std::size_t>(slot) * 4];
        const bool here = static_cast<int>(s[0]) == gx && static_cast<int>(s[1]) == gy && static_cast<int>(s[2]) == gz;
        const char* state = !here || s[3] < 0 ? "unfilled" : s[3] < 0.5f ? "dead" : "live";
        float L[3];
        for (int j = 0; j < 3; ++j) L[j] = giDumpLuminance(d, slot, dirs[j]);
        // (and the colour facing up: a gather's balance of sky and sunlit bounce, warm against blue -- ADR-0660)
        const Vec3 up = giDumpRgb(d, slot, dirs[0]);
        if (here) std::snprintf(line, sizeof line, " (%d %d %d) %s up %.4g down %.4g side %.4g, up rgb %.4g %.4g %.4g |", gx, gy, gz, state, L[0], L[1], L[2],
                                up.x, up.y, up.z);
        else std::snprintf(line, sizeof line, " (%d %d %d) slot %d holds (%g %g %g %g) |", gx, gy, gz, slot, s[0], s[1], s[2], s[3]);
        out += line;
        if (here && s[3] >= 0.5f) {
            ++live;
            for (int j = 0; j < 3; ++j) sum[j] += L[j];
        }
    }
    // THE ROOM PROBES (room-probes plan step 2): how many are live, dead or not yet gathered, and the nearest one to P
    if (d.roomCount > 0) {
        int rl = 0, rd = 0, ru = 0, nearest = -1;
        double best = 1e30;
        for (int k = d.roomFirst; k < d.roomFirst + d.roomCount && static_cast<std::size_t>(k) * 4 + 3 < d.probeSlots.size(); ++k) {
            const float* s = &d.probeSlots[static_cast<std::size_t>(k) * 4];
            if (s[3] < -1.5f) continue;   // (a grid point that is no probe)
            if (s[3] < 0.0f) ++ru; else if (s[3] < 0.5f) ++rd; else ++rl;
            const double dd = (Vec3(s[0], s[1], s[2]) - P).length();
            if (dd < best) { best = dd; nearest = k; }
        }
        std::snprintf(line, sizeof line, " room probes %d (of %d grid points): %d live, %d dead, %d not yet gathered |", rl + rd + ru,
                      d.roomCount, rl, rd, ru);
        out += line;
        if (nearest >= 0) {
            const float* s = &d.probeSlots[static_cast<std::size_t>(nearest) * 4];
            const double k = d.ambient * d.exposure * 0.7;
            std::snprintf(line, sizeof line, " nearest room probe (%.2f %.2f %.2f) %s: a 0.7 surface facing up %.3g, down %.3g, sideways %.3g |",
                          s[0], s[1], s[2], s[3] < 0.0f ? "unfilled" : s[3] < 0.5f ? "dead" : "live",
                          giDumpLuminance(d, nearest, Vec3(0, 1, 0)) * k, giDumpLuminance(d, nearest, Vec3(0, -1, 0)) * k,
                          giDumpLuminance(d, nearest, Vec3(1, 0, 0)) * k);
            out += line;
        }
    }
    if (live > 0) {
        const double k = d.ambient * d.exposure * 0.7 / live;   // (on a 0.7 wall, pre-exposed: the display value)
        std::snprintf(line, sizeof line, " camera grid, %d live: a 0.7 surface facing up (a floor) %.3g, down (a ceiling) %.3g, sideways %.3g (display, before the tone map)",
                      live, sum[0] * k, sum[1] * k, sum[2] * k);
        out += line;
    }
    return out;
}

}  // namespace engine
