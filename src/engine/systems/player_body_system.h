#ifndef RAYTRACER_ENGINE_PLAYER_BODY_SYSTEM_H
#define RAYTRACER_ENGINE_PLAYER_BODY_SYSTEM_H

#include "../system.h"
#include "../block_body.h"
#include "../anim/kit_body.h"
#include "../components.h"

namespace engine {

struct PlayerPose;
struct Transform;

// THE PLAYER'S BODY, in third person (Glenn, 2026-10-24: "3rd person might be fun as well"): a person of the low-poly
// kit, like everyone in the city (ADR-0765; who: `player` in assets/characters/lowpoly/character.lua). Each step says
// what the body is doing as the ten blocks' pose (engine/block_body.h) -- walking in the walkers' stride, against the
// wall reaching for the holds, prone in a crawl, under the canopy, hanging off the rope, sat in a seat -- or, gone limp,
// where the ragdoll's bodies are; each frame the kit's skeleton is put there, between the last two steps, and skinned
// (engine/anim/kit_body.h). The first-person arms are the same person's (PlayerArmsSystem).
class PlayerBodySystem : public System {
public:
    void fixedUpdate(FrameContext& ctx) override;   // (with the capsule: drawn between ticks like it)
    // AT THE WHEEL (ADR-0252): sat in the vehicle as it is DRAWN this frame (between its steps), so the body never
    // lags the seat by a step -- VehicleSystem moves the car after this system's fixed step. ABOARD (a bus, a train,
    // a car's passenger seat): carried with the rider where RidingSystem's render put them, for the same reason.
    void render(FrameContext& ctx) override;

private:
    using Blocks = std::array<PartTransform, BlockBody::kParts>;
    // THE BODY AS A STEP LEFT IT: what a frame is drawn between
    struct Step {
        Blocks blocks;
        anim::KitBody::Held held;
        Real scale = 1;
        bool headless = false;   // the eye is in the head (sat down in first person)
        Vec3 centre;             // the capsule's, for carrying the body with its rider
    };
    anim::KitBody kit_;
    Entity body_;            // the one skinned mesh
    Step now_, before_;
    Step drawn_;             // what the mesh on the GPU was made from: the same pose again is not made again
    bool haveMesh_ = false;
    bool made_ = false;
    bool shown_ = false;
    bool driving_ = false;   // the body is in the driver's seat: render() places it
    void wear(FrameContext& ctx, const Step& step);          // the mesh for this pose, about its torso
    void put(World& world, const Vec3& at, const Vec3& was);   // where the mesh is drawn, and was a step ago
    Vec3 facing_{0, 0, 1};   // held while there is nothing better to face
    Real clock_ = 0;
    // THE STRIDE (procgen/person.h advanceStride): advanced by the body's real horizontal speed -- the capsule's
    // motion, or aboard, the feet's way through the carrier (standing still on a moving train stands still)
    Real stride_ = 0;
    Vec3 lastPos_, lastLocal_;
    bool haveLast_ = false, wasAboard_ = false;
    bool aboard_ = false;   // carried: render() puts the body with the rider
    // THE BOARD under the feet (skateboard or scooter), drawn in either view
    Entity board_[2];
    bool boardsMade_ = false;
    void drawBoards(FrameContext& ctx, const PlayerPose* p, const Transform* body, Real lift);
};

}  // namespace engine

#endif
