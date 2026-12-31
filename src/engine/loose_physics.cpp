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

// The solid pieces a net lies on, as bodies of the world: `solids`, one a piece
std::vector<PhysicsBodyId> metBy(const anim::SoftNet& net, const anim::SolidBody& body, const std::vector<uint32_t>& solids) {
    const std::vector<std::string>& on = net.rule.on;
    std::vector<PhysicsBodyId> out;
    for (size_t s = 0; s < solids.size(); ++s) {
        const anim::SolidPiece& piece = body.pieces[s];
        if (on.empty() ? !piece.bare : std::find(on.begin(), on.end(), piece.role) != on.end()) out.push_back(solids[s]);
    }
    if (out.empty()) out.push_back(INVALID_PHYSICS_BODY);   // (none of them, not any)
    return out;
}

std::vector<Vec3> skinOf(const anim::SolidPiece& piece, Real size) {
    std::vector<Vec3> out;
    for (const Vec3& p : piece.skin) out.push_back(p * size);
    return out;
}

// How it turns, about an axis, getting from one to the other in `dt` (radians a second)
Vec3 spinBetween(const Quat& from, const Quat& to, Real dt) {
    Quat by = to * from.inverse();
    if (by.w < 0) by = Quat(-by.x, -by.y, -by.z, -by.w);
    Vec3 axis;
    Real angle = 0;
    by.toAxisAngle(axis, angle);
    return axis * (angle / dt);
}

}  // namespace

bool LoosePhysics::wants(const PosedCharacter& who) {
    // (a body it still has is given back by the next step)
    return who.takenByPhysics() || who.fallen || (who.loose && who.parts != nullptr && !who.parts->empty());
}

void LoosePhysics::letGo(PhysicsWorld& physics, PosedCharacter* who) {
    for (const uint32_t id : hanging_) physics.removeHanging(id);
    for (const uint32_t id : nets_) physics.removeSoft(id);
    for (const uint32_t id : driven_) physics.removeBody(id);
    if (body_) physics.removeRagdoll(*body_);
    if (who != nullptr) {
        who->swings.clear();
        who->jumped = who->jumped || who->fallen;
        who->fallen.reset();
    }
    *this = {};
}

std::vector<uint32_t> LoosePhysics::solids(const PhysicsWorld& physics, const PosedCharacter& who) const {
    if (!body_) return driven_;
    std::vector<uint32_t> out;
    for (size_t p = 0; p < who.solid->pieces.size(); ++p) out.push_back(physics.ragdollBody(*body_, static_cast<int>(p)));
    return out;
}

// From driven to a body with muscles or without, or from the one to the other: its pieces are where they are now, and go on as
// they were going
void LoosePhysics::fall(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt) {
    const anim::SolidBody& solid = *who.solid;
    const bool leaps = leapt(who, now, now + dt);
    const std::vector<BonePlace> there = holdingAt(who, now).solids, next = leaps && !body_ ? there : holdingAt(who, now + dt).solids;
    const Real size = who.size * who.at.scale.y;
    std::vector<PhysicsWorld::RagdollPart> parts;
    for (size_t p = 0; p < solid.pieces.size(); ++p) {
        const Quat above = solid.pieces[p].parent < 0 ? Quat() : there[static_cast<size_t>(solid.pieces[p].parent)].turned;
        const anim::SolidPiece piece = p == 0 ? solid.pieces[p] : anim::reaching(solid.pieces[p], above, there[p].turned);
        PhysicsWorld::RagdollPart part;
        part.hull = skinOf(piece, size);
        part.position = part.joint = there[p].at;
        part.orientation = there[p].turned;
        part.mass = solid.weight * size * size * piece.share;
        part.parent = piece.parent;
        part.own = there[p].turned * piece.own;
        part.middle = above * piece.middle;
        part.ahead = piece.ahead;
        part.aside = piece.aside;
        part.round = piece.round;
        part.stiff = piece.stiff;
        part.strong = who.limp ? 0 : piece.strong;
        part.velocity = (next[p].at - there[p].at) / dt;
        part.spin = spinBetween(there[p].turned, next[p].turned, dt);
        parts.push_back(std::move(part));
    }
    const PhysicsWorld::RagdollId id = physics.addRagdoll(parts, Vec3(0, 0, 0));
    if (id == PhysicsWorld::INVALID_RAGDOLL) {
        who.limp = who.muscled = false;   // (the log says why)
        return;
    }
    beginFall(who, now, there, next);
    for (const uint32_t old : driven_) physics.removeBody(old);
    driven_.clear();
    if (body_) physics.removeRagdoll(*body_);
    body_ = id;
    who.fallen->bodies = solids(physics, who);
    sought_ = there;
    for (size_t n = 0; n < nets_.size(); ++n) physics.letSoftMeet(nets_[n], metBy(who.parts->nets[n], solid, who.fallen->bodies), who.limp);
}

// From its muscles back to what it plays: its pieces are driven again, from where they are
void LoosePhysics::giveBack(PhysicsWorld& physics, PosedCharacter& who, Real now) {
    const std::vector<BonePlace> there = who.fallen->after;
    endFall(who, now);
    physics.removeRagdoll(*body_);
    body_.reset();
    if (nets_.empty()) return;
    const anim::SolidBody& solid = *who.solid;
    for (size_t p = 0; p < solid.pieces.size(); ++p)
        driven_.push_back(physics.addLimb(skinOf(solid.pieces[p], who.size * who.at.scale.y), there[p].at, there[p].turned));
    for (size_t n = 0; n < nets_.size(); ++n) physics.letSoftMeet(nets_[n], metBy(who.parts->nets[n], solid, driven_), false);
}

// Its muscles pull, for the step that ends at `then`, towards what it plays then. `taken`: the physics has only just got it
void LoosePhysics::pull(PhysicsWorld& physics, PosedCharacter& who, Real then, Real dt, bool taken) {
    const anim::SolidBody& solid = *who.solid;
    const Real quick = TAU * solid.muscles.quick, size = who.size * who.at.scale.y;
    std::vector<BonePlace> sought = soughtAt(who, then);
    // Muscles come that much late, so they pull towards where the movement will be by then, going on as it goes now
    const Real early = 2 / quick;
    std::vector<Quat> turned;
    for (size_t p = 0; p < sought.size(); ++p) {
        const Vec3 spin = spinBetween(sought_[p].turned, sought[p].turned, dt);
        const Real fast = spin.length();
        turned.push_back(fast > 0 ? (Quat::fromAxisAngle(spin / fast, fast * early) * sought[p].turned).normalized() : sought[p].turned);
    }
    physics.flexRagdoll(*body_, turned, quick);
    // No legs carry anybody through the air. (Its own pieces hide the ground for the first step: groundFor knows them after that)
    const Real down = taken ? 1 : footDown(who), weight = solid.weight * size * size * physics.gravity();
    physics.carryRagdoll(*body_, sought.front().at, sought.front().turned, quick, down * solid.muscles.legs * weight, down * solid.muscles.upright, dt);
    sought_ = std::move(sought);
}

// Whether its hips are too far from where the movement has them for any legs to hold. Held all the same, somebody knocked across
// the floor was thrown back over it by every touch of a foot, faster each time.
bool LoosePhysics::lostFooting(const PosedCharacter& who) const {
    if (who.limbs == nullptr) return false;
    const Real leg = who.limbs->leg * who.size * who.at.scale.y;
    return (who.fallen->after.front().at - sought_.front().at).length() > who.solid->muscles.reach * leg;
}

void LoosePhysics::noteBody(PhysicsWorld& physics, PosedCharacter& who, Real now) {
    PosedCharacter::Fallen& fallen = *who.fallen;
    fallen.before = fallen.after;
    fallen.at = now;
    for (size_t p = 0; p < fallen.after.size(); ++p) {
        const BonePlace& was = fallen.before[p];
        BonePlace& is = fallen.after[p];
        physics.ragdollPart(*body_, static_cast<int>(p), is.at, is.turned);
        fallen.next[p] = {is.at + (is.at - was.at), (is.turned * was.turned.inverse() * is.turned).normalized()};
    }
}

void LoosePhysics::make(PhysicsWorld& physics, const PosedCharacter& who, const Holding& held) {
    made_ = true;
    if (who.parts == nullptr) return;
    const anim::LooseParts& parts = *who.parts;
    const Real size = who.size * who.at.scale.y;
    for (size_t p = 0; p < parts.hanging.size(); ++p) hanging_.push_back(physics.addHanging(partOf(parts.hanging[p], size), held.hinges[p].at, held.hinges[p].turned));
    if (parts.nets.empty()) return;
    const anim::SolidBody none, &solid = who.solid != nullptr ? *who.solid : none;
    for (size_t s = 0; s < solid.pieces.size() && !body_; ++s)
        driven_.push_back(physics.addLimb(skinOf(solid.pieces[s], size), held.solids[s].at, held.solids[s].turned));
    for (size_t n = 0; n < parts.nets.size(); ++n) {
        PhysicsWorld::SoftPart part = partOf(parts.nets[n], held.nets[n].knots);
        part.meets = metBy(parts.nets[n], solid, solids(physics, who));
        nets_.push_back(physics.addSoft(part, held.nets[n].knots));
        if (body_) physics.letSoftMeet(nets_.back(), part.meets, who.limp);
    }
}

void LoosePhysics::note(PhysicsWorld& physics, PosedCharacter& who, const Holding& held) {
    std::vector<PosedCharacter::Drift> now;
    for (size_t n = 0; n < nets_.size(); ++n) {
        std::vector<Vec3> knots;
        if (!physics.softPoints(nets_[n], knots)) knots = held.nets[n].knots;
        const std::vector<PosedCharacter::Drift> drifts = driftsOf(who, n, held.nets[n], knots);
        now.insert(now.end(), drifts.begin(), drifts.end());
    }
    for (size_t p = 0; p < hanging_.size(); ++p) {
        Quat turned = held.hinges[p].turned;
        physics.hangingTurn(hanging_[p], turned);
        now.push_back({Vec3(0, 0, 0), held.hinges[p].turned.inverse() * turned});
    }
    const bool first = who.swings.size() != now.size();
    who.swings.resize(now.size());
    for (size_t i = 0; i < now.size(); ++i) {
        who.swings[i].before = placed_ || first ? now[i] : who.swings[i].after;
        who.swings[i].after = now[i];
    }
}

void LoosePhysics::step(PhysicsWorld& physics, PosedCharacter& who, Real now, Real dt) {
    const Real then = now + dt;
    // A clip that starts again starts elsewhere, and no muscles take anybody there. Limp, nobody gets up yet
    const bool leaps = !who.limp && leapt(who, now, then);
    if (body_ && !who.limp && (wasLimp_ || leaps)) letGo(physics, &who);
    // (a body the physics has ends up where it does, not where it was sent)
    const bool had = body_.has_value();
    if (had) noteBody(physics, who, now);
    if (had && !who.limp && lostFooting(who)) who.limp = true;
    if (had && !who.takenByPhysics()) giveBack(physics, who, now);
    if (made_) note(physics, who, had ? holdingAt(who, now) : sent_);
    const bool taken = who.takenByPhysics() && !leaps && (!body_ || (who.limp && !wasLimp_));
    if (taken) fall(physics, who, now, dt);
    if (body_ && !who.limp) pull(physics, who, then, dt, taken);
    wasLimp_ = body_ && who.limp;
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
        placed_ = !body_ && (then < at_ || who.jumped || leapt(who, at_, then));
        for (size_t p = 0; p < held.hinges.size(); ++p) placed_ = placed_ || leaps(sent_.hinges[p].at, held.hinges[p].at);
        for (size_t n = 0; n < held.nets.size(); ++n) placed_ = placed_ || leaps(sent_.nets[n].knots.front(), held.nets[n].knots.front());
        for (size_t p = 0; p < hanging_.size(); ++p) {
            const BonePlace& h = held.hinges[p];
            if (placed_) physics.placeHanging(hanging_[p], h.at, h.turned);
            else physics.moveHanging(hanging_[p], h.at, h.turned, dt);
        }
        for (size_t n = 0; n < nets_.size(); ++n) {
            if (placed_) physics.placeSoft(nets_[n], held.nets[n].knots);
            else physics.moveSoft(nets_[n], held.nets[n].knots, held.nets[n].turned, dt);
        }
        for (size_t s = 0; s < driven_.size(); ++s) {
            if (placed_) physics.teleport(driven_[s], held.solids[s].at, held.solids[s].turned);
            else physics.moveKinematic(driven_[s], held.solids[s].at, held.solids[s].turned, dt);
        }
    }
    sent_ = std::move(held);
    at_ = then;
}

}  // namespace engine
