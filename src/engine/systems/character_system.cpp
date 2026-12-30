#include "character_system.h"

#include "../components.h"
#include "../posed_character.h"
#include "physics_system.h"

#include <algorithm>

namespace engine {

Real CharacterSystem::since(double time) {
    if (!playing_) return 0;
    if (began_ < 0) began_ = time;
    return static_cast<Real>(std::max(time - began_, 0.0));
}

void CharacterSystem::fixedUpdate(FrameContext& ctx) {
    const Real dt = ctx.clock.fixedStep();
    // (the clock already stands at the end of the last of this frame's steps)
    if (playing_) moveCapsules(ctx.world, since(ctx.clock.simulatedTime() - (ctx.fixedStepCount - 1 - ctx.fixedStepIndex) * dt), dt);
}

void CharacterSystem::moveCapsules(World& world, Real seconds, Real dt) {
    if (physics_ == nullptr) return;
    world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        const RigidBody* body = who.capsule.valid() ? world.get<RigidBody>(who.capsule) : nullptr;
        if (body == nullptr || body->motion != BodyMotion::Kinematic || body->bodyId == INVALID_PHYSICS_BODY) return;
        const Vec3 place = capsulePlace(who, seconds);
        const long round = who.clip->rounds(who.time + seconds);
        // (a clip that jumps back to its start takes the capsule with it: driven there, it would hit all in between)
        if (round != who.capsuleRound && who.clip->hold > 0) physics_->physicsWorld().teleport(body->bodyId, place, who.at.orientation);
        else physics_->physicsWorld().moveKinematic(body->bodyId, place, who.at.orientation, dt);
        who.capsuleRound = round;
    });
}

void CharacterSystem::render(FrameContext& ctx) {
    // Everything else is drawn between its last two steps, so the moment shown is up to a step before the clock's.
    const Real now = since(ctx.clock.simulatedTime() - (1.0 - ctx.interpolation) * ctx.clock.fixedStep());
    ctx.world.each<PosedCharacter>([&](Entity, PosedCharacter& who) { showPose(who, now, ctx.renderer); });
}

}  // namespace engine
