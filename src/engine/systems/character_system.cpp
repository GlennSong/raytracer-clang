#include "character_system.h"

#include "../components.h"
#include "../posed_character.h"
#include "physics_system.h"

#ifdef RT_ENABLE_IMGUI
#include <imgui.h>
#endif

#include <algorithm>
#include <cmath>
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
    if (!playing_) return;
    const Real now = since(ctx.clock.simulatedTime() - (ctx.fixedStepCount - 1 - ctx.fixedStepIndex) * dt);
    moveCapsules(ctx.world, now, dt);
    moveLoose(ctx.world, now, dt);
    if (showBalance_) feelBalance(ctx.world, now, dt);
}

void CharacterSystem::weigh(PosedCharacter& who) const {
    if (!who.heavy.empty() || who.solid == nullptr) return;
    for (const anim::SolidPiece& piece : who.solid->pieces) who.heavy.push_back(physics_->physicsWorld().middleOfHull(piece.skin));
}

void CharacterSystem::feelBalance(World& world, Real seconds, Real dt) {
    if (physics_ == nullptr) return;
    world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        weigh(who);
        who.live = true;
        who.ground = groundFor(world, who);
        // (one that goes by its muscles goes by its balance, and has it)
        if (!who.fallen || !who.muscled) who.poise = poiseAt(who, seconds, dt, physics_->physicsWorld().gravity());
    });
}

void CharacterSystem::moveLoose(World& world, Real seconds, Real dt) {
    if (physics_ == nullptr) return;
    PhysicsWorld& physics = physics_->physicsWorld();
    // Those whose character has gone, or goes as recorded
    for (size_t i = loose_.size(); i-- > 0;) {
        PosedCharacter* who = world.get<PosedCharacter>(loose_[i].first);
        if (who != nullptr && LoosePhysics::wants(*who)) continue;
        loose_[i].second.letGo(physics, who);
        loose_.erase(loose_.begin() + static_cast<std::ptrdiff_t>(i));
    }
    world.each<PosedCharacter>([&](Entity e, PosedCharacter& who) {
        if (!LoosePhysics::wants(who)) return;
        auto its = std::find_if(loose_.begin(), loose_.end(), [&](const std::pair<Entity, LoosePhysics>& l) { return l.first == e; });
        if (its == loose_.end()) its = loose_.insert(its, {e, LoosePhysics()});
        weigh(who);
        who.live = true;
        who.ground = groundFor(world, who);
        if (who.fallen) {
            world.each<CharacterController>([&](Entity, CharacterController& walker) {
                if (!physics.characterMeets(walker.characterId, who.fallen->bodies)) return;
                its->second.bump(physics, who, physics.characterPosition(walker.characterId), physics.characterVelocity(walker.characterId), seconds, dt);
            });
        }
        its->second.step(physics, who, seconds, dt);
    });
}

void CharacterSystem::moveCapsules(World& world, Real seconds, Real dt) {
    if (physics_ == nullptr) return;
    world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        const RigidBody* body = who.capsule.valid() ? world.get<RigidBody>(who.capsule) : nullptr;
        if (body == nullptr || body->motion != BodyMotion::Kinematic || body->bodyId == INVALID_PHYSICS_BODY) return;
        // Once the physics has its body, and until it has given that back, its own pieces are what others meet
        if (who.takenByPhysics() || who.fallen) {
            physics_->physicsWorld().setBodyMet(body->bodyId, false);   // (it may never have been sent anywhere yet)
            who.capsuleAt = -1;
            return;
        }
        if (who.capsuleAt < 0) physics_->physicsWorld().setBodyMet(body->bodyId, true);
        const Vec3 place = capsulePlace(who, seconds);
        // (a clip that jumps back to its start takes the capsule with it: driven there, it would hit all in between)
        if (who.capsuleAt < 0 || leapt(who, who.capsuleAt, seconds)) physics_->physicsWorld().teleport(body->bodyId, place, who.at.orientation);
        else physics_->physicsWorld().moveKinematic(body->bodyId, place, who.at.orientation, dt);
        who.capsuleAt = seconds;
    });
}

GroundBelow CharacterSystem::groundFor(World& world, const PosedCharacter& who) const {
    if (physics_ == nullptr) return {};
    const RigidBody* own = who.capsule.valid() ? world.get<RigidBody>(who.capsule) : nullptr;
    const PhysicsWorld* physics = &physics_->physicsWorld();
    std::vector<PhysicsBodyId> itself = who.fallen ? who.fallen->bodies : std::vector<PhysicsBodyId>();
    if (own != nullptr) itself.push_back(own->bodyId);
    return [physics, ignore = std::move(itself)](const Vec3& from, const Vec3& way, Vec3& at, Vec3& out) {
        constexpr Real kSteepest = 0.6;   // (the upward part of its normal: 53 degrees. Steeper than that is a wall)
        PhysicsWorld::RayHit hit;
        if (!physics->castRayHit(from, way, hit, ignore) || hit.dynamic || hit.normal.y < kSteepest) return false;
        at = hit.point;
        out = hit.normal;
        return true;
    };
}

void CharacterSystem::render(FrameContext& ctx) {
    // Everything else is drawn between its last two steps, so the moment shown is up to a step before the clock's.
    const Real now = since(ctx.clock.simulatedTime() - (1.0 - ctx.interpolation) * ctx.clock.fixedStep());
    now_ = now;
    ctx.world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        who.live = playing_;
        who.looksAt.reset();
        if (who.watchesCamera) who.looksAt = ctx.view.camera.position;
        who.ground = groundFor(ctx.world, who);
        who.between = static_cast<Real>(ctx.interpolation);
        showPose(who, now, ctx.renderer);
        if (showBones_) drawBones(who, ctx.debug);
        if (showBalance_) drawPoise(who, ctx.debug);
    });
    drawPanel(ctx);
}

void CharacterSystem::onStart(FrameContext& ctx) {
    World* world = &ctx.world;
    if (ctx.commands != nullptr)
        bonesCmd_ = ctx.commands->bind("bones", "CharacterSystem",
                                       [this, world](const ControlCommand& cmd) { return bonesCommand(*world, cmd); });
    if (ctx.commands != nullptr)
        characterCmd_ = ctx.commands->bind("character", "CharacterSystem",
                                           [this, world](const ControlCommand& cmd) { return characterCommand(*world, cmd); });
}

std::string CharacterSystem::characterCommand(World& world, const ControlCommand& cmd) {
    const std::string what = cmd.args.empty() ? "" : cmd.args[0];
    if (what == "look" && cmd.args.size() == 2 && (cmd.args[1] == "camera" || cmd.args[1] == "clip")) {
        world.each<PosedCharacter>([&](Entity, PosedCharacter& who) { who.watchesCamera = cmd.args[1] == "camera"; });
    } else if (what == "play" && cmd.args.size() >= 2) {
        bool found = false;
        const std::vector<std::string> sets(cmd.args.begin() + 2, cmd.args.end());
        world.each<PosedCharacter>([&](Entity, PosedCharacter& who) { found |= playMovement(who, cmd.args[1], sets, now_, playing_); });
        if (!found) return "err character: nobody here has the movement '" + cmd.args[1] + "' for those sets";
    } else if ((what == "feet" || what == "hands" || what == "loose" || what == "limp" || what == "muscles") && cmd.args.size() == 2 && (cmd.args[1] == "on" || cmd.args[1] == "off")) {
        world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
            (what == "feet" ? who.feelsGround : what == "hands" ? who.holdsOn : what == "loose" ? who.loose : what == "limp" ? who.limp : who.muscled) = cmd.args[1] == "on";
        });
    } else if (what == "balance" && cmd.args.size() == 2 && (cmd.args[1] == "on" || cmd.args[1] == "off")) {
        showBalance_ = cmd.args[1] == "on";
    } else if (what == "stop" && cmd.args.size() == 1) {
        world.each<PosedCharacter>([&](Entity, PosedCharacter& who) { stopLayers(who, now_, playing_); });
    } else if (!cmd.args.empty()) {
        return "err usage: character [look camera | look clip | play <movement> [<set> ...] | stop | feet on | feet off | hands on | hands off | loose on | loose off | muscles on | muscles off | limp on | limp off | balance on | balance off]";
    }
    std::string out = "ok";
    world.each<PosedCharacter>([&](Entity, PosedCharacter& who) {
        out += " " + who.name + ": looks at " + (who.watchesCamera ? "the camera" : "what its clip has");
        if (who.watchesCamera) out += who.shown.gaze.sees ? " (and sees it)" : " (out of reach)";
        out += ", plays " + std::to_string(who.plays.size()) + " at once, can play";
        for (const std::pair<const std::string, Movement>& m : *who.movements) out += " " + m.first;
        if (who.fallen) {
            char hips[64];
            const Vec3& at = who.fallen->after.front().at;
            std::snprintf(hips, sizeof hips, "%.2f %.2f %.2f", static_cast<double>(at.x), static_cast<double>(at.y), static_cast<double>(at.z));
            out += std::string(who.limp ? ", is limp" : !who.down ? ", moves by its muscles" : who.down->rises >= 0 ? ", is getting up" : ", is down") + ", its hips at " + hips;
        }
        if (showBalance_ && who.poise) {
            const Real inside = who.poise->inside;
            char dot[96];
            std::snprintf(dot, sizeof dot, ", its weight heads %.0f cm %s its footprint", static_cast<double>(std::abs(inside) * 100), inside >= 0 ? "inside" : "outside");
            out += who.poise->is.stands() ? dot : ", has no foot on the ground";
        }
        out += ";";
    });
    return out;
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
        if (playing_) ImGui::Checkbox("Show their balance", &showBalance_);
        if (playing_ && showBalance_)
            ImGui::TextWrapped("White: what they stand on. The dot: where their weight is heading, green inside of that and red outside. Grey: where it would be if nobody had touched them.");
        ImGui::TextWrapped("Untick a set and it sleeps: its bones stay as they were modelled.");
        ctx.world.each<PosedCharacter>([&](Entity e, PosedCharacter& who) {
            ImGui::PushID(static_cast<int>(e.index));
            ImGui::SeparatorText(who.name.c_str());
            if (playing_) ImGui::Checkbox("Looks at the camera", &who.watchesCamera);
            if (playing_) ImGui::Checkbox("Feet on the ground", &who.feelsGround);
            if (playing_ && !who.holds.empty()) ImGui::Checkbox("Holds on", &who.holdsOn);
            if (playing_ && who.parts != nullptr && !who.parts->empty()) ImGui::Checkbox("Loose parts swing (off: as recorded)", &who.loose);
            if (playing_ && who.solid != nullptr) ImGui::Checkbox("Moves by its own muscles (off: as recorded)", &who.muscled);
            if (playing_ && who.solid != nullptr) ImGui::Checkbox("Limp", &who.limp);
            // Each movement: for the whole body, or for the face alone over what the body does
            const bool face = who.sets != nullptr && who.sets->find("face") >= 0;
            for (const std::pair<const std::string, Movement>& m : *who.movements) {
                ImGui::PushID(m.first.c_str());
                if (ImGui::Button("Play")) playMovement(who, m.first, {}, now_, playing_);
                if (face) {
                    ImGui::SameLine();
                    if (ImGui::Button("Face only")) playMovement(who, m.first, {"face"}, now_, playing_);
                }
                ImGui::SameLine();
                ImGui::TextUnformatted(m.first.c_str());
                ImGui::PopID();
            }
            if (std::any_of(who.plays.begin(), who.plays.end(), [](const anim::Playing& p) { return !p.everywhere(); }) &&
                ImGui::Button("Stop the face"))
                stopLayers(who, now_, playing_);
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
