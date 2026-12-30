#include "loose_physics.h"

#include "physics/physics_world.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace engine {

namespace {

PhysicsWorld::HangingPart partOf(const anim::HangingBone& bone, Real size) {
    PhysicsWorld::HangingPart part;
    part.along = bone.along;
    part.away = bone.away;
    part.length = bone.length * size;
    part.behind = bone.behind;
    part.lift = bone.lift;
    part.side = bone.side;
    part.damping = bone.damping;
    return part;
}

// `at`: its knots as it is made
PhysicsWorld::SoftPart partOf(const anim::SoftNet& net, const std::vector<Vec3>& at) {
    const anim::SoftRule& rule = net.rule;
    PhysicsWorld::SoftPart part;
    part.damping = rule.damping;
    part.thick = rule.thick;
    part.shaped = rule.shaped;
    const auto tie = [&](size_t a, size_t b, Real give) { part.ties.push_back({static_cast<int>(a), static_cast<int>(b), give}); };
    const size_t strands = net.strands.size();
    for (size_t s = 0; s < strands; ++s) {
        const size_t knots = net.knots(net.strands[s]), start = part.points.size();
        Real down = 0;   // how far down its strand the knot is
        for (size_t k = 0; k < knots; ++k) {
            // (the first goes with the body)
            const Real share = knots > 2 ? static_cast<Real>(k - std::min<size_t>(k, 1)) / static_cast<Real>(knots - 2) : 1;
            if (k > 0) down += (at[start + k] - at[start + k - 1]).length();
            part.points.push_back({k == 0 ? 0 : rule.spring + (rule.tip - rule.spring) * share, rule.strays * down, net.round ? rule.sinks : -1});
            if (k > 0) tie(start + k - 1, start + k, rule.along);
            if (k > 1 && rule.bend >= 0) tie(start + k - 2, start + k, rule.bend);
        }
        if (!net.round) continue;
        const size_t beside = (s + 1) % strands * knots;
        for (size_t k = 1; k < knots; ++k) {
            const int above = static_cast<int>(start + k - 1), below = static_cast<int>(start + k), next = static_cast<int>(beside + k);
            part.faces.push_back({above, below, next});
            part.faces.push_back({above, next, next - 1});
        }
        for (size_t k = 1; k < knots && rule.across >= 0; ++k) {
            tie(start + k, beside + k, rule.across);
            tie(start + k - 1, beside + k, rule.across);   // and crosswise, so that it does not shear
            tie(start + k, beside + k - 1, rule.across);
        }
    }
    // Their fronts look out from the middle, whichever way round the bones are numbered
    Vec3 middle;
    for (const Vec3& p : at) middle = middle + p / static_cast<Real>(at.size());
    Real out = 0;
    for (const PhysicsWorld::SoftPart::Face& f : part.faces) {
        const Vec3 a = at[static_cast<size_t>(f.a)], b = at[static_cast<size_t>(f.b)], c = at[static_cast<size_t>(f.c)];
        out += dot(cross(b - a, c - a), a - middle);
    }
    for (PhysicsWorld::SoftPart::Face& f : part.faces)
        if (out < 0) std::swap(f.b, f.c);
    return part;
}

}  // namespace

void LoosePhysics::letGo(PhysicsWorld& physics) {
    for (const uint32_t id : hanging_) physics.removeHanging(id);
    for (const uint32_t id : nets_) physics.removeSoft(id);
    for (const uint32_t id : solids_) physics.removeBody(id);
    *this = {};
}

void LoosePhysics::make(PhysicsWorld& physics, const PosedCharacter& who, const Holding& held) {
    const anim::LooseParts& parts = *who.parts;
    const Real size = who.size * who.at.scale.y;
    for (size_t p = 0; p < parts.hanging.size(); ++p) hanging_.push_back(physics.addHanging(partOf(parts.hanging[p], size), held.hinges[p].at, held.hinges[p].turned));
    for (size_t s = 0; s < parts.solids.size(); ++s) {
        std::vector<Vec3> skin;
        for (const Vec3& p : parts.solids[s].skin) skin.push_back(p * size);
        solids_.push_back(physics.addLimb(skin, held.solids[s].at, held.solids[s].turned));
    }
    for (size_t n = 0; n < parts.nets.size(); ++n) {
        PhysicsWorld::SoftPart part = partOf(parts.nets[n], held.nets[n].knots);
        const std::vector<std::string>& on = parts.nets[n].rule.on;
        for (size_t s = 0; s < solids_.size() && !on.empty(); ++s)
            if (std::find(on.begin(), on.end(), parts.solids[s].role) != on.end()) part.meets.push_back(solids_[s]);
        if (!on.empty() && part.meets.empty()) part.meets.push_back(INVALID_PHYSICS_BODY);   // (none of them, not any)
        nets_.push_back(physics.addSoft(part, held.nets[n].knots));
    }
    made_ = true;
}

void LoosePhysics::note(PhysicsWorld& physics, PosedCharacter& who) {
    std::vector<PosedCharacter::Drift> now;
    for (size_t n = 0; n < nets_.size(); ++n) {
        std::vector<Vec3> knots;
        if (!physics.softPoints(nets_[n], knots)) knots = sent_.nets[n].knots;
        const std::vector<PosedCharacter::Drift> drifts = driftsOf(who, n, sent_.nets[n], knots);
        now.insert(now.end(), drifts.begin(), drifts.end());
    }
    for (size_t p = 0; p < hanging_.size(); ++p) {
        Quat turned = sent_.hinges[p].turned;
        physics.hangingTurn(hanging_[p], turned);
        now.push_back({Vec3(0, 0, 0), sent_.hinges[p].turned.inverse() * turned});
    }
    const bool first = who.swings.size() != now.size();
    who.swings.resize(now.size());
    for (size_t i = 0; i < now.size(); ++i) {
        who.swings[i].before = placed_ || first ? now[i] : who.swings[i].after;
        who.swings[i].after = now[i];
    }
}

void LoosePhysics::step(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt) {
    if (made_) note(physics, who);
    const Real then = now + dt;
    Holding held = holdingAt(who, then);
    if (!made_) {
        make(physics, who, held);
        size_t moved = held.hinges.size();
        for (const Holding::Net& net : held.nets) moved += net.turns.size();
        who.swings.assign(moved, {});   // (all where it is held, until the first step has moved it)
        placed_ = true;
    } else {
        constexpr Real kFastest = 30;   // (m/s: past this it did not go there, it was put there)
        const auto leaps = [&](const Vec3& from, const Vec3& to) { return (to - from).length() > kFastest * dt; };
        placed_ = then < at_ || who.jumped || leapt(who, at_, then);
        for (size_t p = 0; p < held.hinges.size(); ++p) placed_ = placed_ || leaps(sent_.hinges[p].at, held.hinges[p].at);
        for (size_t n = 0; n < held.nets.size(); ++n) placed_ = placed_ || leaps(sent_.nets[n].knots.front(), held.nets[n].knots.front());
        for (size_t p = 0; p < hanging_.size(); ++p) {
            const Holding::Place& h = held.hinges[p];
            if (placed_) physics.placeHanging(hanging_[p], h.at, h.turned);
            else physics.moveHanging(hanging_[p], h.at, h.turned, dt);
        }
        for (size_t n = 0; n < nets_.size(); ++n) {
            if (placed_) physics.placeSoft(nets_[n], held.nets[n].knots);
            else physics.moveSoft(nets_[n], held.nets[n].knots, held.nets[n].turned, dt);
        }
        for (size_t s = 0; s < solids_.size(); ++s) {
            if (placed_) physics.teleport(solids_[s], held.solids[s].at, held.solids[s].turned);
            else physics.moveKinematic(solids_[s], held.solids[s].at, held.solids[s].turned, dt);
        }
    }
    sent_ = std::move(held);
    at_ = then;
}

}  // namespace engine
