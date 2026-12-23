#ifndef RAYTRACER_ENGINE_PLAYER_BODY_SYSTEM_H
#define RAYTRACER_ENGINE_PLAYER_BODY_SYSTEM_H

#include "../system.h"
#include "../block_body.h"
#include "../anim/kit_body.h"
#include "../anim/kit_play.h"
#include "../components.h"

namespace engine {

struct PlayerPose;
struct Transform;

// THE PLAYER'S BODY, in third person (Glenn, 2026-10-24: "3rd person might be fun as well"): a person of the low-poly
// kit, like everyone in the city (ADR-0765; who: `player` in assets/characters/lowpoly/character.lua), posed on its
// SKELETON (ADR-0766). On its feet it plays the crowd's clips (engine/anim/kit_play.h: stand, idle, walk, run). What has
// to touch the world -- the holds of a wall, a crawl through the water, a canopy, a rope, a seat -- is worked out as the
// ten blocks' pose (engine/block_body.h), and gone limp the ragdoll's bodies say; the same skeleton is put there
// (engine/anim/kit_body.h). Going from one to another it is blended over a moment. Each frame is drawn between the
// last two steps. The first-person arms are the same person's (PlayerArmsSystem).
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
        anim::KitBody::Posed posed;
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
    static void showHands(World& world, Entity player, const anim::KitBody& kit, const anim::KitBody::Posed* posed);
    void put(World& world, const Vec3& at, const Vec3& was);   // where the mesh is drawn, and was a step ago
    Vec3 facing_{0, 0, 1};   // held while there is nothing better to face
    Real clock_ = 0;
    // ON ITS FEET: the clip it plays, run on by the body's real horizontal speed -- the capsule's motion, or aboard, the
    // feet's way through the carrier (standing still on a moving train stands still)
    anim::KitAnim anim_;
    Real stride_ = 0, stillFor_ = 1;
    Real airFor_ = 0;        // s off the ground
    bool leaps_ = false;     // it left the ground running
    Real crouch_ = 0;        // how far down it is, 0..1, eased
    anim::KitBody::Posed onFeet(const PlayerPose& p, const Vec3& feet, const Quat& facing, Real scale, Real speed, Real dt);
    anim::KitBody::Posed inAir(const PlayerPose& p, const Vec3& feet, const Quat& facing, Real scale, Real dt);
    // FROM ONE THING TO ANOTHER (walking to a climb, a fall to the feet, limp to up again): the pose it was in, about
    // the capsule's centre, fading out
    int doing_ = -1;
    anim::KitBody::Posed left_;
    Real leftFor_ = 0, leaveIn_ = 0;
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
