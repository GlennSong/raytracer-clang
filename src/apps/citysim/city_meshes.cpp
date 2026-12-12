#include "city_meshes.h"
#include "../../engine/procgen/vehicle/occupant.h"   // the seated manikin (M5)

#include "../../engine/mesh_builder.h"
#include "../../engine/block_body.h"
#include "../../engine/procgen/person.h"
#include "../../engine/anim/character_kit.h"
#include "../../engine/anim/clip.h"
#include "../../hash.h"
#include "../../log.h"

#include <algorithm>
#include <cmath>

namespace citysim {

using engine::Vec3;
using engine::RenderMaterial;
using engine::MeshBuilder;

namespace {

// The outfits and the standing body are the engine's (procgen/person.h): the walkers wear them, and so can anything
// else that stands a person (the scale lab).
using engine::PersonOutfit;
const int kNumOutfits = engine::personOutfitTotal();

// Append a flat white quad (two triangles, +Y normal) — the building block of
// the ground-projected debug meshes (strips, wedge edges/arc).
// A flat quad on the ground, facing up whichever way round its corners come (the wedge's arc runs them the other
// way): MeshBuilder::emitQuad winds it.
void addQuadXZ(engine::RenderMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
    engine::MeshBuilder::emitQuad(m, a, b, c, d, Vec3(0, 1, 0), Vec3(1, 1, 1));
}

}  // namespace

int personOutfitCount() { return kNumOutfits - 1; }   // last slot = the player's

namespace {
// THE BOXES' RESTING POSES: what the kit's stand in for when there is no kit (missing or broken, logged)
engine::RenderMesh boxSeatedPerson(int outfit) {
    const PersonOutfit& o = engine::personOutfit(outfit);
    engine::OccupantParams op = engine::chairOccupant();
    op.shirt = o.shirt;
    op.trousers = o.pants;
    op.skin = o.skin;
    return engine::buildSeatedOccupant(op);
}
// SITTING ON THE GRASS (a picnic): the seated body with its hip a hand off the ground, knees drawn up, feet flat in
// front, leaning back a touch, hands round the knees. Origin at the hip, like the bench sitter's.
engine::RenderMesh boxGroundSittingPerson(int outfit) {
    const PersonOutfit& o = engine::personOutfit(outfit);
    engine::OccupantParams op;
    op.hipToHeel = kGroundSitHip - 0.02;
    op.thighRise = 38.0;
    op.sittingHeight = 0.86;
    op.backAngle = 14.0;
    op.armReach = 42.0;
    op.shirt = o.shirt;
    op.trousers = o.pants;
    op.skin = o.skin;
    return engine::buildSeatedOccupant(op);
}
engine::RenderMesh boxLyingPerson(int outfit, int variant) {
    return engine::buildPosedPerson(engine::lieBodyPose(variant), outfit);
}
}  // namespace
int playerOutfit() { return kNumOutfits - 1; }

namespace {
const engine::anim::CharacterKit& lowpolyKit() {
    static const engine::anim::CharacterKit kit = engine::anim::loadCharacterKit("lowpoly");
    return kit;
}
}  // namespace


namespace {
const char* kitBodyName(int body) {
    static const char* kNames[3] = {"adult", "child", "elder"};
    return kNames[body < 0 || body > 2 ? 0 : body];
}
}  // namespace

engine::Real kitBodyHeight(int body) {
    namespace anim = engine::anim;
    static engine::Real heights[3] = {0, 0, 0};
    engine::Real& h = heights[body < 0 || body > 2 ? 0 : body];
    if (h > 0) return h;
    const anim::CharacterKit& kit = lowpolyKit();
    const std::string name = kitBodyName(body);
    h = 1.8;
    if (!kit.valid() || !kit.bodies.count(name)) return h;
    const anim::Skeleton& sk = kit.bodies.at(name).model.skeleton;
    const std::vector<engine::Mat4> bind = anim::skinningMatrices(sk, anim::worldJointMatrices(sk, anim::Pose::bind(sk)));
    engine::Real top = 0;
    for (const anim::SkinnedMesh& m : anim::kitPersonMeshes(kit, anim::dealKitPerson(kit, name, 17u)))
        for (const engine::Vertex& v : anim::skinMesh(m, bind).vertices) top = std::max(top, v.position.y);
    if (top > 0) h = top;
    return h;
}

namespace {
// THE CLIP'S OWN STRIDE (Glenn, 2026-12-11: "their feet are slidey"): the legs ran on the engine's 1.5 m a cycle,
// whatever the clip's steps were. A walk or run clip goes on the spot, so a planted foot slides back under the body
// at the speed the clip moves; that speed over one cycle is the distance a cycle covers. Measured on the left ankle
// while it is within 2 cm of its lowest (its stance), in the 1.8 m person's metres. `fallback` without the clip.
engine::Real clipStride(int body, const char* clipName, engine::Real fallback) {
    namespace anim = engine::anim;
    const anim::CharacterKit& kit = lowpolyKit();
    const std::string name = kitBodyName(body);
    if (!kit.valid() || !kit.bodies.count(name)) return fallback;
    const anim::Clip* c = kit.clip(name, clipName);
    const anim::Skeleton& sk = kit.bodies.at(name).model.skeleton;
    const int foot = sk.find("foot.L");
    if (!c || foot < 0) return fallback;
    constexpr int kSamples = 240;
    std::vector<engine::Vec3> at(kSamples);
    engine::Real lowest = 1e9;
    for (int i = 0; i < kSamples; ++i) {
        const std::vector<engine::Mat4> w = anim::worldJointMatrices(sk, anim::sampleClip(sk, *c, c->duration * i / kSamples));
        at[static_cast<std::size_t>(i)] = w[static_cast<std::size_t>(foot)].transformPoint(engine::Vec3(0, 0, 0));
        lowest = std::min(lowest, at[static_cast<std::size_t>(i)].y);
    }
    const engine::Real dt = c->duration / kSamples;
    engine::Real back = 0, time = 0;
    for (int i = 0; i < kSamples; ++i) {
        const engine::Vec3& p = at[static_cast<std::size_t>(i)];
        const engine::Vec3& q = at[static_cast<std::size_t>((i + 1) % kSamples)];
        if (p.y > lowest + 0.02 || q.y > lowest + 0.02) continue;
        back += p.z - q.z;   // (forward is +Z: a planted foot goes back)
        time += dt;
    }
    engine::Real L = fallback;
    if (time > 0.05 * c->duration && back > 0) L = back / time * c->duration * (1.8 / kitBodyHeight(body));
    LOG_INFO << "[citywalk] " << name << " " << clipName << " clip: " << L << " m a stride (as drawn, 1.8 m tall)";
    return L;
}
}  // namespace

engine::Real kitStrideLength(int body) {
    static engine::Real strides[3] = {0, 0, 0};
    engine::Real& L = strides[body < 0 || body > 2 ? 0 : body];
    if (L <= 0) L = clipStride(body, "walk", engine::kStrideLength);
    return L;
}

engine::Real kitRunStrideLength(int body) {
    static engine::Real strides[3] = {-1, -1, -1};
    engine::Real& L = strides[body < 0 || body > 2 ? 0 : body];
    if (L < 0) L = clipStride(body, "run", 0);
    return L;
}

int kitPoseIndex(engine::Real& stridePhase, engine::Real& stillFor, engine::Real speed, engine::Real dt, engine::Real stride,
                 engine::Real runStride) {
    // (the stride phase is shared: a walker breaking into a run keeps its feet where they were in the cycle)
    const bool running = runStride > 0 && speed > kKitRunFrom;
    const engine::Real cycle = running ? runStride : stride;
    if (speed > engine::kWalkAnimMinSpeed && cycle > 0) {
        stridePhase += speed * dt / cycle;
        stridePhase -= std::floor(stridePhase);
        stillFor = 0;
    } else {
        stillFor += dt;
    }
    if (stillFor >= kKitStandAfter) return 0;
    if (running) return kKitFirstRunPose + static_cast<int>(stridePhase * kKitRunPoses) % kKitRunPoses;
    return 1 + static_cast<int>(stridePhase * engine::kWalkPoses) % engine::kWalkPoses;
}

namespace {
// ONE KIT PERSON POSED BY A CLIP: `outfit`'s person of body type `body`, skinned at `seconds` into `clip`, scaled so
// the body type's standing height is 1.8 m, in the file's frame (feet on y = 0, facing +Z). `hip` (if asked): where
// the hips joint ended up, in the same metres. False with nothing made when there is no kit or no such clip.
// (`bottom`: wear this bottom instead of the dealt one -- a measurement made on the body, not on a skirt's hem)
bool posedKitPerson(int outfit, int body, const char* clip, engine::Real seconds, engine::RenderMesh& out,
                    engine::Vec3* hip = nullptr, const char* bottom = nullptr) {
    namespace anim = engine::anim;
    const anim::CharacterKit& kit = lowpolyKit();
    const std::string bodyName = kitBodyName(body);
    if (!kit.valid() || !kit.bodies.count(bodyName)) return false;
    const anim::CharacterKit::Body& b = kit.bodies.at(bodyName);
    const anim::Skeleton& sk = b.model.skeleton;
    const anim::Clip* c = kit.clip(bodyName, clip);
    if (!c) return false;
    const std::vector<engine::Mat4> world = anim::worldJointMatrices(sk, anim::sampleClip(sk, *c, seconds));
    const std::vector<engine::Mat4> skin = anim::skinningMatrices(sk, world);
    anim::KitPerson person = anim::dealKitPerson(kit, bodyName, static_cast<uint64_t>(outfit) * 7919u + 17u);
    if (bottom && kit.bottoms.count(bottom)) person.bottom = bottom;
    out = engine::RenderMesh{};
    for (const anim::SkinnedMesh& m : anim::kitPersonMeshes(kit, person)) MeshBuilder::append(out, anim::skinMesh(m, skin));
    const engine::Real k = 1.8 / kitBodyHeight(body);
    MeshBuilder::transform(out, engine::Mat4::scale(k, k, k));
    const int h = sk.find("hips");
    if (hip) *hip = h < 0 ? Vec3(0, 0.9, 0) : world[static_cast<std::size_t>(h)].transformPoint(Vec3(0, 0, 0)) * k;
    return true;
}

void warnNoKit() {
    static bool warned = false;
    if (!warned) LOG_WARN << "[citywalk] no low-poly kit: the walkers are the ten boxes";
    warned = true;
}
}  // namespace

namespace {
std::vector<std::string>& idleSlots() {
    static std::vector<std::string> slots;
    return slots;
}
}  // namespace

int kitIdlePose(const std::string& clip, engine::Real seconds, int body) {
    const engine::anim::CharacterKit& kit = lowpolyKit();
    const engine::anim::Clip* c = kit.valid() ? kit.clip(kitBodyName(body), clip) : nullptr;
    if (!c || c->duration <= 0) return 0;
    std::vector<std::string>& slots = idleSlots();
    std::vector<std::string>::iterator it = std::find(slots.begin(), slots.end(), clip);
    if (it == slots.end()) {
        if (static_cast<int>(slots.size()) >= kKitIdleClips) {
            static bool warned = false;
            if (!warned) LOG_WARN << "[citywalk] more than " << kKitIdleClips << " idle clips: `" << clip << "` stands still";
            warned = true;
            return 0;
        }
        slots.push_back(clip);
        it = slots.end() - 1;
    }
    engine::Real u = seconds / c->duration;
    u -= std::floor(u);
    const int k = std::min(kKitIdlePoses - 1, static_cast<int>(u * kKitIdlePoses));
    return 1 + engine::kWalkPoses + static_cast<int>(it - slots.begin()) * kKitIdlePoses + k;
}

int kitIdlePose(const std::vector<std::string>& clips, engine::Real seconds, int body, uint32_t who) {
    if (clips.empty()) return 0;
    if (clips.size() == 1) return kitIdlePose(clips[0], seconds, body);
    // the turn's length: the first loop's (the set's loops are made the same length)
    const engine::anim::CharacterKit& kit = lowpolyKit();
    const engine::anim::Clip* first = kit.valid() ? kit.clip(kitBodyName(body), clips[0]) : nullptr;
    const engine::Real turn = first && first->duration > 0 ? first->duration : 5.0;
    const engine::Real t = std::max(seconds, engine::Real(0));
    const uint32_t k = static_cast<uint32_t>(t / turn);
    const uint32_t pick = engine::hashPair(who, k);
    return kitIdlePose(clips[pick % clips.size()], t - turn * k, body);
}

const std::vector<std::string>* kitWaitIdles() {
    const engine::anim::CharacterKit& kit = lowpolyKit();
    if (!kit.valid()) return nullptr;
    std::map<std::string, std::vector<std::string>>::const_iterator it = kit.idleSets.find("wait");
    return it == kit.idleSets.end() || it->second.empty() ? nullptr : &it->second;
}

engine::RenderMesh buildKitPersonMesh(int outfit, int pose, int body) {
    engine::RenderMesh out;
    bool made = false;
    if (pose == 0) {
        made = posedKitPerson(outfit, body, "stand", 0, out);
    } else if (pose >= kKitFirstRunPose) {   // the run's (its clip's 0 is the left foot striking, as the walk's)
        const engine::anim::CharacterKit& kit = lowpolyKit();
        const engine::anim::Clip* run = kit.valid() ? kit.clip(kitBodyName(body), "run") : nullptr;
        if (run) {
            engine::Real phase = static_cast<engine::Real>(pose - kKitFirstRunPose) / kKitRunPoses + 0.25;
            phase -= std::floor(phase);
            made = posedKitPerson(outfit, body, "run", phase * run->duration, out);
        }
    } else if (pose > engine::kWalkPoses) {   // an idle's
        const int i = pose - 1 - engine::kWalkPoses, slot = i / kKitIdlePoses, k = i % kKitIdlePoses;
        const engine::anim::CharacterKit& kit = lowpolyKit();
        if (slot < static_cast<int>(idleSlots().size()) && kit.valid())
            if (const engine::anim::Clip* c = kit.clip(kitBodyName(body), idleSlots()[static_cast<std::size_t>(slot)]))
                made = posedKitPerson(outfit, body, idleSlots()[static_cast<std::size_t>(slot)].c_str(),
                                      c->duration * k / kKitIdlePoses, out);
        if (!made) made = posedKitPerson(outfit, body, "stand", 0, out);
    } else {
        const engine::anim::CharacterKit& kit = lowpolyKit();
        const engine::anim::Clip* walk = kit.valid() ? kit.clip(kitBodyName(body), "walk") : nullptr;
        if (walk) {
            // the engine's stride phase 0 is the legs crossing (strideSwing = 0); the clip's 0 is the left heel
            // striking, a quarter of a stride before they cross
            engine::Real phase = static_cast<engine::Real>(pose - 1) / engine::kWalkPoses + 0.25;
            phase -= std::floor(phase);
            made = posedKitPerson(outfit, body, "walk", phase * walk->duration, out);
        }
    }
    if (!made) {
        warnNoKit();
        const int walkPose = pose >= kKitFirstRunPose ? 1 + (pose - kKitFirstRunPose) % engine::kWalkPoses
                                                       : pose > engine::kWalkPoses ? 0 : pose;
        return buildPersonMesh(walkPose == 0 ? 0 : engine::walkPoseSwing(walkPose - 1), outfit, body == kKitChild ? 1.15 : 1.0);
    }
    // frame it like the boxes: centred on y = 0
    MeshBuilder::transform(out, engine::Mat4::translate(0, -0.9, 0));
    return out;
}

// SITTING ON A SEAT: origin where the seat meets the body under the hips -- the lowest point of the buttocks and
// the backs of the thighs near the hip (the shins and feet hang forward of that, out of the reckoning), measured on
// the body in trousers: a skirt's hem hangs lower than what sits on the seat.
engine::RenderMesh buildSeatedPersonMesh(int outfit, int body) {
    engine::RenderMesh m, bare;
    Vec3 hip;
    if (!posedKitPerson(outfit, body, "sit", 0, m, &hip) || !posedKitPerson(outfit, body, "sit", 0, bare, nullptr, "trousers")) {
        warnNoKit();
        return boxSeatedPerson(outfit);
    }
    engine::Real seat = hip.y;
    for (const engine::Vertex& v : bare.vertices)
        if (v.position.z > hip.z - 0.22 && v.position.z < hip.z + 0.15) seat = std::min(seat, v.position.y);
    MeshBuilder::transform(m, engine::Mat4::translate(-hip.x, -seat, -hip.z));
    return m;
}
// SITTING ON THE GRASS: origin under the hip, kGroundSitHip above the body's lowest point (the ground).
engine::RenderMesh buildGroundSittingPersonMesh(int outfit, int body) {
    engine::RenderMesh m;
    Vec3 hip;
    if (!posedKitPerson(outfit, body, "sit_ground", 0, m, &hip)) { warnNoKit(); return boxGroundSittingPerson(outfit); }
    engine::Real low = 1e9;
    for (const engine::Vertex& v : m.vertices) low = std::min(low, v.position.y);
    MeshBuilder::transform(m, engine::Mat4::translate(-hip.x, -(low + kGroundSitHip), -hip.z));
    return m;
}
// LYING (posed in the standing frame): centred on y = 0 like the standing body, its backmost point kLieHalfDepth
// behind the origin -- the plane the caller turns down onto the ground.
engine::RenderMesh buildLyingPersonMesh(int outfit, int variant, int body) {
    const int v = ((variant % engine::kLiePoses) + engine::kLiePoses) % engine::kLiePoses;
    static const char* kClips[3] = {"lie_0", "lie_1", "lie_2"};
    engine::RenderMesh m;
    if (!posedKitPerson(outfit, body, kClips[v], 0, m)) { warnNoKit(); return boxLyingPerson(outfit, v); }
    engine::Real back = 1e9;
    for (const engine::Vertex& p : m.vertices) back = std::min(back, p.position.z);
    MeshBuilder::transform(m, engine::Mat4::translate(0, -0.9, -(back + kLieHalfDepth)));
    return m;
}

engine::RenderMesh buildPersonMesh(Real swing, int outfit, Real headScale) {
    engine::BodyPose pose = engine::walkBodyPose(swing);   // knees and elbows (block_body.h)
    pose.headScale = headScale;
    return engine::buildPosedPerson(pose, outfit);
}

engine::RenderMesh ringXZ(Real innerFrac, int segs) {
    engine::RenderMesh m;
    MeshBuilder::emitAnnulus(m, engine::MeshFrame::level(0), innerFrac, 1.0, Vec3(1, 1, 1), segs);
    return m;
}

engine::RenderMesh arrowXZ() {
    engine::RenderMesh m;
    const Vec3 white(1, 1, 1);
    addQuadXZ(m, Vec3(-0.5, 0, 0), Vec3(0.5, 0, 0), Vec3(0.5, 0, 0.7), Vec3(-0.5, 0, 0.7));   // shaft
    // Arrow head (triangle) from z=0.6 to z=1.0.
    MeshBuilder::emitTri(m, Vec3(-1.1, 0, 0.6), Vec3(1.1, 0, 0.6), Vec3(0, 0, 1.0), Vec3(0, 1, 0), white);
    return m;
}

engine::RenderMesh stripXZ() {
    engine::RenderMesh m;
    addQuadXZ(m, Vec3(-0.5, 0, 0), Vec3(0.5, 0, 0), Vec3(0.5, 0, 1), Vec3(-0.5, 0, 1));
    return m;
}

engine::RenderMesh wedgeXZ(Real halfAngleRad, int segs) {
    engine::RenderMesh m;
    const Real band = 0.04;   // thin outline band, like ringXZ's — reads as paint
    // The two straight edges, origin to rim, at +/- the half-angle off +Z.
    for (Real side : { Real(1), Real(-1) }) {
        Real a = side * halfAngleRad;
        Vec3 dir(std::sin(a), 0, std::cos(a));
        Vec3 off = Vec3(dir.z, 0, -dir.x) * (band * 0.5);   // in-plane perpendicular
        addQuadXZ(m, Vec3(0, 0, 0) - off, off, dir + off, dir - off);
    }
    // The arc between them: a ring band clipped to the wedge's angular span (angles from +Z toward +X).
    MeshBuilder::emitAnnulus(m, engine::MeshFrame{Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(0, 1, 0), Vec3(1, 0, 0)}, 1 - band, 1.0,
                             Vec3(1, 1, 1), segs, -halfAngleRad, halfAngleRad);
    return m;
}

RenderMaterial carMaterial() {
    RenderMaterial m;
    m.albedo = Vec3(1, 1, 1);            // hue carried in the car mesh's vertex colour
    m.metallic = 0.5f;
    m.roughness = 0.4f;
    m.opacity = 1.0f;
    m.emission = Vec3(0, 0, 0);
    m.flags = 0;
    return m;
}

RenderMaterial pedMaterial() {
    RenderMaterial m;
    m.albedo = Vec3(1, 1, 1);   // hue carried in the person mesh's vertex colours
    m.metallic = 0.0f;
    m.roughness = 0.85f;
    m.opacity = 1.0f;
    m.emission = Vec3(0, 0, 0);
    m.flags = 0;
    return m;
}

// An emissive lens: dark body, strong self-illumination in the signal colour so
// the active phase glows even before any scene lighting.
RenderMaterial signalMaterial(LensColour c) {
    RenderMaterial m;
    m.metallic = 0.0f;
    m.roughness = 0.4f;
    m.opacity = 1.0f;
    m.flags = 0;
    // Emission raised with the street lamps (head glow went 1.6 -> 4.5): these
    // lenses were tuned against an unlit city, and once the lamps read as real
    // fixtures a 1.6 signal beside a 4.5 lamp stopped carrying at night. A
    // signal must be the most legible light on the street, not the dimmest.
    switch (c) {
        case LensColour::Green: m.albedo = Vec3(0.0, 0.2, 0.0); m.emission = Vec3(0.2, 4.0, 0.5); break;
        case LensColour::Amber: m.albedo = Vec3(0.2, 0.18, 0.0); m.emission = Vec3(4.0, 3.2, 0.2); break;
    }
    return m;
}

// The static signal assembly (pole/arm/head housing) carries its hue in vertex
// colour, like the rest of the city's street furniture.
RenderMaterial signalPostMaterial() {
    RenderMaterial m;
    m.albedo = Vec3(1, 1, 1);
    m.metallic = 0.0f;
    m.roughness = 0.5f;
    m.opacity = 1.0f;
    m.emission = Vec3(0, 0, 0);
    m.flags = 0;
    return m;
}

// Debug colour for a behaviour state — glowing ground paint drawn like road
// markings (regular depth), see the widget notes below.
RenderMaterial widgetMaterial(Vec3 color) {
    RenderMaterial m;
    // Bright glowing paint: strong emission (pops through bloom/tonemap), dark
    // base so lighting can't wash it toward a grey "shadow ring".
    // Emission tuned DOWN from 4x (device round 3): at 4x the bloom/tonemap
    // saturated every ring toward white — a green ring read as "white looking".
    // 1.7x still glows through daylight but keeps its hue legible.
    // FLAG_OVERLAY (device feedback): debug widgets/lines draw on TOP of world
    // geometry (the road solid was burying the block/lot outlines) and are
    // skipped by every backend's shadow pass, so gizmos cast no shadows.
    m.albedo = color * 0.15; m.metallic = 0.0f; m.roughness = 1.0f; m.opacity = 1.0f;
    m.emission = color * 1.7; m.flags = RenderMaterial::FLAG_OVERLAY;
    return m;
}

Vec3 stateColor(Agent::State s) {
    switch (s) {
        // Pedestrian / shared
        case Agent::State::Walking:   return Vec3(0.15, 0.90, 0.25);   // green: go
        case Agent::State::Avoiding:  return Vec3(1.00, 0.55, 0.08);   // amber: stepping around
        case Agent::State::Waiting:   return Vec3(1.00, 0.10, 0.08);   // RED: held (signal/tether)
        // Driver FSM
        case Agent::State::Cruising:  return Vec3(0.15, 0.90, 0.25);   // green: go
        case Agent::State::Following: return Vec3(0.10, 0.65, 0.70);   // teal: pacing a leader
        case Agent::State::Yielding:  return Vec3(1.00, 0.55, 0.08);   // amber: braking for someone
        case Agent::State::Turning:   return Vec3(0.70, 0.35, 0.95);   // violet: arcing a node
        default:                      return Vec3(0.45, 0.45, 0.48);   // grey: resting/parked
    }
}

}  // namespace citysim
