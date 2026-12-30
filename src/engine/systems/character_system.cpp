#include "character_system.h"

#include "../components.h"
#include "../posed_character.h"
#include "physics_system.h"

#ifdef RT_ENABLE_IMGUI
#include <imgui.h>
#endif

#include <algorithm>
#include <cstdio>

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
    ctx.world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        showPose(who, now, ctx.renderer);
        if (showBones_) drawBones(who, now, ctx.debug);
    });
    drawPanel(ctx);
}

void CharacterSystem::onStart(FrameContext& ctx) {
    World* world = &ctx.world;
    if (ctx.commands != nullptr)
        bonesCmd_ = ctx.commands->bind("bones", "CharacterSystem",
                                       [this, world](const ControlCommand& cmd) { return bonesCommand(*world, cmd); });
}

std::string CharacterSystem::bonesCommand(World& world, const ControlCommand& cmd) {
    const std::string usage = "err usage: bones [show | hide | sleep <set> | wake <set>]";
    if (cmd.args.size() == 1 && (cmd.args[0] == "show" || cmd.args[0] == "hide")) {
        showBones_ = cmd.args[0] == "show";
    } else if (cmd.args.size() == 2 && (cmd.args[0] == "sleep" || cmd.args[0] == "wake")) {
        bool found = false;
        world.each<PosedCharacter>([&](Entity, PosedCharacter& who) { found |= setAsleep(who, cmd.args[1], cmd.args[0] == "sleep"); });
        if (!found) return "err bones: nobody here has a set '" + cmd.args[1] + "'";
    } else if (!cmd.args.empty()) {
        return usage;
    }
    std::string out = showBones_ ? "ok shown" : "ok hidden";
    world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        out += "; " + who.name + ":";
        for (size_t s = 0; who.sets != nullptr && s < who.sets->names.size(); ++s)
            out += " " + who.sets->names[s] + " " + std::to_string(who.sets->count(static_cast<int>(s))) +
                   (s < who.asleep.size() && who.asleep[s] != 0 ? " (asleep)" : "");
    });
    return out;
}

void CharacterSystem::drawPanel(FrameContext& ctx) {
#ifdef RT_ENABLE_IMGUI
    if (!ctx.debugOverlayActive || ImGui::GetCurrentContext() == nullptr) return;
    bool any = false;
    ctx.world.each<PosedCharacter>([&](Entity, PosedCharacter&) { any = true; });
    if (!any) return;
    ImGui::Begin("Debug");
    if (ImGui::CollapsingHeader("Characters", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Checkbox("Show their bones", &showBones_);
        ImGui::TextWrapped("Untick a set and it sleeps: its bones stay as they were modelled.");
        ctx.world.each<PosedCharacter>([&](Entity e, PosedCharacter& who) {
            ImGui::PushID(static_cast<int>(e.index));
            ImGui::SeparatorText(who.name.c_str());
            for (size_t s = 0; who.sets != nullptr && s < who.sets->names.size(); ++s) {
                const Vec3 c = setColour(static_cast<int>(s));
                bool awake = s >= who.asleep.size() || who.asleep[s] == 0;
                char label[96];
                std::snprintf(label, sizeof label, "%s, %d bones", who.sets->names[s].c_str(), who.sets->count(static_cast<int>(s)));
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z), 1.0f));
                if (ImGui::Checkbox(label, &awake)) setAsleep(who, who.sets->names[s], !awake);
                ImGui::PopStyleColor();
            }
            ImGui::PopID();
        });
    }
    ImGui::End();
#else
    (void)ctx;
#endif
}

}  // namespace engine
