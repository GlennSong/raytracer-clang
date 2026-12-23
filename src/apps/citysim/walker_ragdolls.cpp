#include "walker_ragdolls.h"

#include "../../engine/asset_manager.h"
#include "../../engine/components.h"
#include "city_meshes.h"   // kitPersonOf, the stand

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace citysim {

using engine::PhysicsWorld;
using engine::Quat;
using engine::Real;
using engine::Vec2;
using engine::Vec3;
using engine::World;

namespace {
constexpr Real kStillFor = 1.0;    // s lying still before it gets up
constexpr Real kMaxDown = 6.0;     // s at most, still or not
constexpr Real kRise = 0.8;        // s getting to its feet
constexpr Real kOut = -100000.0;   // a free slot's blocks: far below the world
}  // namespace

int WalkerRagdolls::knock(World& world, engine::AssetManager& assets, PhysicsWorld& pw, int owner, const Vec3& centre,
                          Vec2 facing, Real scale, int outfit, int body, const Vec3& velocity) {
    // a free slot, else the one down longest
    int pick = -1;
    Real oldest = -1;
    for (int i = 0; i < kSlots; ++i) {
        if (slots_[static_cast<std::size_t>(i)].owner == owner) { pick = i; break; }   // hit again: re-thrown
        if (slots_[static_cast<std::size_t>(i)].owner < 0) { pick = i; oldest = 1e9; break; }
        if (slots_[static_cast<std::size_t>(i)].age > oldest) {
            oldest = slots_[static_cast<std::size_t>(i)].age;
            pick = i;
        }
    }
    if (pick < 0) return -1;
    // (never from a pose gone bad: a ragdoll at NaN hangs Jolt's swing-twist solver)
    for (const Real c : {centre.x, centre.y, centre.z, velocity.x, velocity.y, velocity.z})
        if (!std::isfinite(c)) return -1;
    Slot& s = slots_[static_cast<std::size_t>(pick)];
    if (s.body != PhysicsWorld::INVALID_RAGDOLL) pw.removeRagdoll(s.body);
    assets_ = &assets;
    engine::BodyPose pose;
    pose.position = centre;
    pose.scale = scale;
    pose.orientation = Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(facing.x, facing.y));
    s.body = pw.addRagdoll(engine::blockRagdoll(pose), velocity);
    if (s.body == PhysicsWorld::INVALID_RAGDOLL) return -1;
    if (!s.made) {
        s.drawn = world.create();
        engine::Transform away;
        away.position = Vec3(0, kOut, 0);
        world.add<engine::Transform>(s.drawn, away);
        world.add<engine::PrevTransform>(s.drawn, engine::PrevTransform{away});
        engine::Renderable r;
        r.material.albedo = Vec3(1, 1, 1);   // (the person's colours are in the vertices)
        r.material.roughness = 0.9f;
        r.material.metallic = 0.0f;
        r.material.opacity = 1.0f;
        r.drawClass = engine::DrawClass::SimBody;
        world.add<engine::Renderable>(s.drawn, r);
        s.made = true;
    }
    engine::anim::KitBody& person = people_[outfit * 3 + body];
    if (!person.valid()) person.make(engine::anim::peopleKit(), kitPersonOf(outfit, body));
    s.person = person.valid() ? &person : nullptr;
    s.bodyType = body;
    s.facing = facing;
    s.rising = -1;
    s.posed = engine::anim::KitBody::Posed{};
    s.owner = owner;
    s.age = 0;
    s.still = 0;
    s.scale = scale;
    return pick;
}

void WalkerRagdolls::draw(World& world, Slot& s, const engine::anim::KitBody::Posed& posed) {
    engine::Transform* t = world.get<engine::Transform>(s.drawn);
    engine::PrevTransform* pt = world.get<engine::PrevTransform>(s.drawn);
    engine::Renderable* r = world.get<engine::Renderable>(s.drawn);
    if (!t || !r || !s.person || !assets_) return;
    const Vec3 at = s.person->hip(posed);
    const engine::MeshHandle old = r->mesh;
    r->mesh = assets_->acquireMesh(s.person->mesh(posed, engine::anim::KitBody::Whole, at));
    assets_->releaseMesh(old);
    const bool first = t->position.y < kOut * 0.5;   // (no streak up from below the world)
    if (pt) pt->value = *t;
    t->position = at;
    if (pt && first) pt->value = *t;
    s.posed = posed;
}

std::vector<WalkerRagdolls::Up> WalkerRagdolls::step(World& world, PhysicsWorld& pw, Real dt) {
    std::vector<Up> up;
    for (Slot& s : slots_) {
        if (s.owner < 0) continue;
        s.age += dt;
        if (s.rising < 0) {
            // LIMP: the skeleton where physics has the blocks
            const Real speed = pw.ragdollSpeed(s.body);
            s.still = speed < 0.4 ? s.still + dt : 0;
            std::array<engine::PartTransform, engine::BlockBody::kParts> blocks;
            bool all = true;
            for (int i = 0; i < engine::BlockBody::kParts; ++i) {
                engine::PartTransform& b = blocks[static_cast<std::size_t>(i)];
                all = pw.ragdollPart(s.body, i, b.position, b.orientation) && all;
                b.size = engine::BlockBody::parts()[static_cast<std::size_t>(i)].size * s.scale;
            }
            if (all && s.person && (speed > 0.01 || s.posed.joints.empty())) draw(world, s, s.person->pose(blocks, s.scale, {}));
            if (s.still <= kStillFor && s.age <= kMaxDown) continue;
            // UP AGAIN, on the ground under where it lies
            Vec3 torso;
            Quat q;
            pw.ragdollPart(s.body, engine::BlockBody::Torso, torso, q);
            pw.removeRagdoll(s.body);
            s.body = PhysicsWorld::INVALID_RAGDOLL;
            PhysicsWorld::RayHit ground;
            s.feet = pw.castRayHit(torso + Vec3(0, 1.0, 0), Vec3(0, -3.0, 0), ground) ? Vec3(torso.x, ground.point.y, torso.z) : torso;
            s.lay = s.posed;
            s.rising = 0;
        }
        s.rising += dt;
        if (s.rising < kRise && s.person && !s.lay.joints.empty()) {
            const Real u = s.rising / kRise, k = u * u * (3 - 2 * u);
            KitAnim stand;
            stand.clip = kitClipId("stand");
            engine::anim::KitBody::Posed to =
                s.person->played(engine::anim::kitAnimPose(s.bodyType, stand), s.feet,
                                 Quat::fromAxisAngle(Vec3(0, 1, 0), std::atan2(s.facing.x, s.facing.y)), s.scale);
            s.person->crouch(to, 0.4 * (1 - k) * s.scale, 0.6 * (1 - k));   // (up through a crouch)
            draw(world, s, s.person->blend(s.lay, to, std::min(Real(1), k * 1.3)));
            continue;
        }
        up.push_back({s.owner, s.feet});
        s.owner = -1;
        s.rising = -1;
        stow(world, s);
    }
    return up;
}

std::string WalkerRagdolls::describe(PhysicsWorld& pw) const {
    std::string out;
    int n = 0;
    for (const Slot& s : slots_) {
        if (s.owner < 0) continue;
        ++n;
        if (s.rising >= 0) {
            out += "; agent " + std::to_string(s.owner) + " getting up";
            continue;
        }
        Vec3 p;
        Quat q;
        pw.ragdollPart(s.body, engine::BlockBody::Torso, p, q);
        char b[128];
        std::snprintf(b, sizeof b, "; agent %d torso (%.2f %.2f %.2f) speed %.2f down %.1f s", s.owner, p.x, p.y, p.z,
                      pw.ragdollSpeed(s.body), s.age);
        out += b;
    }
    return std::to_string(n) + " down" + out;
}

bool WalkerRagdolls::down(int owner) const {
    for (const Slot& s : slots_)
        if (s.owner == owner) return true;
    return false;
}

void WalkerRagdolls::stow(World& world, Slot& s) {
    engine::Transform* t = world.get<engine::Transform>(s.drawn);
    engine::PrevTransform* pt = world.get<engine::PrevTransform>(s.drawn);
    if (!t) return;
    t->position = Vec3(0, kOut, 0);
    if (pt) pt->value = *t;
}

void WalkerRagdolls::clear(World& world, PhysicsWorld& pw) {
    for (Slot& s : slots_) {
        if (s.body != PhysicsWorld::INVALID_RAGDOLL) pw.removeRagdoll(s.body);
        s.body = PhysicsWorld::INVALID_RAGDOLL;
        s.owner = -1;
        if (s.made) stow(world, s);
    }
}

}  // namespace citysim
