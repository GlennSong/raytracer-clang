#ifndef RAYTRACER_ENGINE_LIGHTS_LIGHT_KINDS_H
#define RAYTRACER_ENGINE_LIGHTS_LIGHT_KINDS_H

// THE LIGHTS AS DATA (ADR-0362): assets/scripts/lights.lua's kinds and pools. Every real light is a kind; a kind is
// picked from a pool's budget by the one light system (light_picker.h). Read once (ensureLightsLoaded); without the
// file one plain white point kind stands -- there is no C++ copy of the catalogue.

#include "../../rt_math.h"
#include "probe_sites.h"   // ProbeRules
#include "room_grids.h"    // RoomGridRules
#include <cstdint>
#include <string>
#include <vector>

namespace engine {

struct LightKind {
    std::string name;
    bool spot = false;
    Vec3 color{1, 1, 1};
    float intensity = 1.0f;
    float candela = 0.0f;               // the real luminous intensity (cd); 0: none given (ADR-0369)
    float range = 25.0f;
    float inner = 0.3f, outer = 0.5f;   // a spot's cone (radians)
    Vec3 offset{0, 0, 0};               // from the emitter's point
    bool dusk = false;                  // rides the dusk ramp
    int pool = -1;                      // into LightBook::pools; -1: every one published is lit
    std::string fitting;                // a room's ceiling fitting this kind is the light of ("panel", "round",
                                        // "pendant": shape_grammar.h roomFittingName); "" none
    // LAMP SHADOWS (ADR-0667): whether its light is shadowed by rays through the near scene, and the radius (m) of its
    // glowing part the rays aim over -- a bigger fitting, a softer edge; the rays stop this short of it, so its own
    // housing never shadows it
    bool shadow = false;
    float size = 0.1f;
};

struct LightPool {
    std::string name;
    int count = 0;          // at most this many (groups, when `groups`)
    float within = 0.0f;    // metres from the camera; 0: no limit
    bool fade = false;      // fade toward the set's edge
    bool groups = false;    // pick the emitters' groups whole
    // the budget on a renderer of many lights (clustered): `many` set, these replace the three above
    bool hasMany = false;
    int manyCount = 0;
    float manyWithin = 0.0f;
    bool manyFade = false;
};

struct LightBook {
    std::vector<LightKind> kinds;
    std::vector<LightPool> pools;
    float emissionScale = 1.0f;   // the glows' old emission into engine units under the physical sky (ADR-0369)
    float cityGlowNits = 0.0f;    // the city's glow on the sky, low toward downtown (cd/m^2; ADR-0369)
    float moonNits = 2500.0f;     // the full moon's disc above the air (cd/m^2)
    // THE MOON'S LOOK (ADR-0642; lights.lua `moon`): its disc's angular radius, its aureole's width and strength (a share
    // of the disc's), and the most of the screen's white its disc may reach at the frame's exposure -- so its face and
    // phase read instead of clipping to a white blob
    struct MoonLook { float radiusDeg = 0.75f, haloDeg = 0.25f, halo = 0.06f, peakWhite = 1.2f; } moon;
    // THE EYE AT NIGHT (ADR-0643; lights.lua `eye`): what the auto-exposure eases to as the sun goes down
    struct Eye {
        float nightSunDeg = -6.0f, daySunDeg = 4.0f;   // the sun's elevation: full night .. full day
        float nightKeyEv = 1.75f;                      // the key's stops below the day's at full night
        float meterLow = 0.10f, meterHigh = 0.97f;     // the metered share of the frame's pixels, darkest first
        float centreWeight = 3.0f;                     // the middle pixel's extra weight
        float toBrightS = 1.0f, toDarkS = 4.0f;        // following into the light / into the dark (s)
        float clampEv = 0.5f, anchorS = 60.0f;         // within this many stops of the slow average over anchor_s
        float resetEv = 2.0f;                          // a change of scene past this: the average starts again
        float resetBrightEv = 1.25f;                   // ...or the scene brighter than it past this (into a lit shop)
        float resetHoldS = 1.5f;                       // ...or the scene outside the clamp this long (s): a doorway, not a look round
    } eye;
    // THE GLOWS (ADR-0369): a glowing surface's class and its real luminance (cd/m^2) under the physical sky
    struct Glow { std::string name; float nits = 0.0f; };
    std::vector<Glow> glows;
    ProbeRules probes;   // the reflection probes along the streets (ADR-0374)
    RoomGridRules roomProbes;   // the light probes inside the rooms you are in (room-probes plan)
    // RAY-TRACED REFLECTIONS (ADR-0376; Glenn: "close up raytraced, further away faked"): rays only from smooth surfaces
    // (roughness under maxRoughness) within `near` m, faded into the probes over the last `fade`; they hit only the
    // instances of these draw classes within `near`; the structures take at most `memoryShare` of the free GPU memory.
    // The viewer's own window glass takes them within `glassNear`, faded over the last `glassFade` (ADR-0649; 0: none)
    struct RayTrace {
        double near = 150.0, fade = 25.0, maxRoughness = 0.3, memoryShare = 0.25;
        double glassNear = 30.0, glassFade = 5.0;
        int lamps = 4;   // LAMP SHADOWS (ADR-0667): the strongest shadowing lamps a pixel traces a ray to (0..4; 0: none)
        double lampShare = 0.1;   // ...of which one after the first is traced only if it brings this share of the first's light
        std::vector<std::string> hits{"structure", "furniture"};
    };
    RayTrace raytrace;
    float glowNits(const std::string& name) const;   // 0: no such class
    int kind(const std::string& name) const;   // its index, -1 if none
    int pool(const std::string& name) const;
};

// The book in use: lights.lua's once read, else the one plain kind ("default").
const LightBook& lightBook();
void setLightBook(const LightBook& book);   // the scripting layer, a test
// A kind's index by name, looked up once per call site: `static const int k = lightKindId("headlight");`. -1 (and a
// warning, once) when lights.lua has no such kind: the emitter's lights are then skipped.
int lightKindId(const char* name);
// The kind that is a room fitting's light (LightKind::fitting; lights.lua `fitting = "panel"`), -1 none.
int lightKindForFitting(const char* fitting);
// A glowing surface's real luminance (cd/m^2) by class (lights.lua glows); 0 when lights.lua has none (it keeps its old
// emission scaled by emission_scale).
float lightGlowNits(const char* name);

}  // namespace engine

#endif
