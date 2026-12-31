#include "posed_character.h"

#include "anim/skinned_mesh.h"
#include "debug_draw.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {

bool sleeps(const PosedCharacter& who, int set) { return anim::marked(who.asleep, set); }

// Which joints sleep (empty: none does)
std::vector<char> sleepingJoints(const PosedCharacter& who) {
    std::vector<char> out;
    if (who.sets == nullptr || std::find(who.asleep.begin(), who.asleep.end(), 1) == who.asleep.end()) return out;
    out.reserve(who.sets->of.size());
    for (const int set : who.sets->of) out.push_back(sleeps(who, set) ? 1 : 0);
    return out;
}

// From the skeleton's space to the world
Mat4 stands(const PosedCharacter& who) { return who.at.matrix() * Mat4::scale(who.size, who.size, who.size); }

// The pose stood on the ground there is, and its hands put on what they hold
void standAndHold(const PosedCharacter& who, Real now, Settled& settled, anim::Pose& pose) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const anim::LimbRig& limbs = *who.limbs;
    const anim::StanceRules& rules = anim::humanoidRig().stance;
    const Mat4 toWorld = stands(who), toSelf = toWorld.inverse();
    const Quat upright = who.at.orientation.inverse();
    const Real floor = who.footwork.floor;

    std::vector<anim::Footing> ground;
    if (who.ground && who.feelsGround) {
        const Real above = floor + rules.step * limbs.leg, below = rules.drop * limbs.leg - floor;
        for (const Vec3& probe : anim::footProbes(limbs, anim::worldJointMatrices(skeleton, pose))) {
            anim::Footing f;
            const Vec3 from = toWorld.transformPoint(Vec3(probe.x, above, probe.z)), to = toWorld.transformPoint(Vec3(probe.x, -below, probe.z));
            f.found = who.ground(from, to - from, f.at, f.out);
            f.at = toSelf.transformPoint(f.at);
            f.at.y -= floor;
            f.out = upright.rotate(f.out);
            ground.push_back(f);
        }
    }
    const anim::Pose flat = pose;
    anim::standOn(rules, limbs, skeleton, ground, now, settled.stance, pose);
    if (floor != 0) anim::slideJoint(skeleton, limbs.hips, Vec3(0, floor, 0), pose);
    anim::carrySkirt(limbs, skeleton, flat, pose);

    const Real dt = now - settled.heldAt;
    const bool glides = settled.heldAt >= 0 && dt >= 0 && dt < rules.hold;
    settled.heldAt = now;
    settled.holding.resize(who.holds.size(), 0);
    for (size_t h = 0; h < who.holds.size(); ++h) {
        constexpr Real kTakes = 0.96;   // (of the arm's length: nearer than this it takes hold; it lets go when it must)
        const PosedCharacter::Hold& hold = who.holds[h];
        Real& weight = settled.holding[h];
        const Vec3 at = toSelf.transformPoint(hold.at), out = upright.rotate(hold.out);
        const Real far = anim::layHand(limbs, limbs.limbs[hold.limb], skeleton, at, out, 0, pose);
        const Real goal = who.holdsOn && far < (weight > 0 ? Real(1) : kTakes) ? 1 : 0;
        weight = glides ? std::clamp(goal, weight - dt / rules.hold, weight + dt / rules.hold) : goal;
        anim::layHand(limbs, limbs.limbs[hold.limb], skeleton, at, out, smoothstep01(weight), pose);
    }
}

// How much of what its lids do comes from clips with blinks of their own, 0 .. 1
Real recordedBlinks(const PosedCharacter& who, int lid, Real now) {
    Real share = 0;
    for (const anim::Playing& play : who.plays) {
        if (!play.moves(lid)) continue;
        const Real weight = play.weight(now);
        share += ((play.blinks ? 1 : 0) - share) * weight;
    }
    return share;
}

// Nothing it does would look any different at `now` than it did when last shown
bool still(const PosedCharacter& who, Real now) {
    if (who.shownAt < 0 || who.jumped) return false;
    if (now == who.shownAt) return true;   // (while editing, or paused)
    if (who.fallen || (who.back && who.back->left(who.shownAt) > 0)) return false;
    if (who.live && (who.gazeRig != nullptr || !who.swings.empty())) return false;
    return std::all_of(who.plays.begin(), who.plays.end(), [&](const anim::Playing& p) {   // (holding its last pose)
        return p.weight(now) == p.weight(who.shownAt) && p.clip->loopTime(p.into(now)) == p.clip->loopTime(p.into(who.shownAt));
    });
}

// What it plays, with no elbow or knee the wrong way
anim::Pose playedAt(const PosedCharacter& who, Real now) {
    const std::vector<char> asleep = sleepingJoints(who);
    anim::Pose pose = anim::playedPose(*who.skeleton, who.plays, now, asleep);
    if (who.limbs != nullptr) anim::limitFolds(*who.limbs, *who.skeleton, pose, asleep);
    return pose;
}

// The ground at a spot as somebody getting up has it: from where they are going to stand, facing as they will
anim::Footing groundByRising(const PosedCharacter& who, const Vec3& p) {
    anim::Footing out;
    if (!who.ground) return out;
    const anim::Standing& spot = who.down->stands;
    const Mat4 toWorld = stands(who);
    const Vec3 on = spot.place(p), up(0, who.limbs->leg, 0);   // (a leg's length up or down is in reach)
    const Vec3 from = toWorld.transformPoint(Vec3(on.x, spot.by.y, on.z) + up), to = toWorld.transformPoint(Vec3(on.x, spot.by.y, on.z) - up);
    out.found = who.ground(from, to - from, out.at, out.out);
    if (!out.found) return out;
    const Quat back = spot.turned().inverse();
    out.at = back.rotate(toWorld.inverse().transformPoint(out.at) - spot.by);
    out.out = back.rotate(who.at.orientation.inverse().rotate(out.out));
    return out;
}

// How it holds itself while it is down (ADR-0831)
anim::Pose downPose(const PosedCharacter& who, Real now) {
    const PosedCharacter::Down& down = *who.down;
    const anim::Skeleton& skeleton = *who.skeleton;
    const anim::FallRules& rules = anim::fallRules();
    anim::Floor floor;
    if (down.rises >= 0) floor = {down.slope, [&who](const Vec3& p) { return groundByRising(who, p); }};
    anim::Pose pose = anim::posturePose(rules, downAt(who, now).posture, *who.solid, *who.limbs, skeleton, down.rises >= 0 ? &floor : nullptr);
    if (down.rises >= 0) anim::moveBy(down.stands, *who.limbs, skeleton, pose);
    anim::carrySkirt(*who.limbs, skeleton, anim::Pose::bind(skeleton), pose);

    // Its eyes are screwed up from the moment it goes over, and open as it gets up. So go its face and fingers, which no posture
    // speaks of: from what it plays to how they were modelled, and back
    const auto part = [&](Real since, Real over) { return over > 0 ? smoothstep01(std::clamp(since / over, Real(0), Real(1))) : Real(1); };
    const Real gone = part(now - down.since, rules.shuts) * (down.rises < 0 ? 1 : 1 - part(now - down.rises, rules.opens));
    if (gone < 1) {
        std::vector<char> spoken(pose.locals.size(), 0);   // (the solid pieces and all they hang from, and the skirt, which goes by the legs)
        for (const anim::SolidPiece& piece : who.solid->pieces)
            for (int j = piece.joint; j >= 0; j = skeleton.joint(j).parent) spoken[static_cast<size_t>(j)] = 1;
        for (const int j : who.limbs->skirt) spoken[static_cast<size_t>(j)] = 1;
        const anim::Pose plays = playedAt(who, now);
        for (size_t j = 0; j < pose.locals.size(); ++j)
            if (!spoken[j]) pose.locals[j] = lerp(plays.locals[j], pose.locals[j], gone);
    }
    if (who.gazeRig != nullptr && !who.gazeRig->lids.empty()) anim::shutLids(*who.gazeRig, skeleton, gone, pose, sleepingJoints(who));
    return pose;
}

// The body at `now`, all but its loose parts, going on from `settled`, with its movement on that spot
anim::Pose bodyOn(const PosedCharacter& who, const anim::Footwork& footwork, Real now, Settled& settled) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const std::vector<char> asleep = sleepingJoints(who);
    if (who.down && !who.limp) {
        settled = {};
        return downPose(who, now);
    }

    // 1. What it plays, and the layers over it
    anim::Pose pose = anim::playedPose(skeleton, who.plays, now, asleep);
    if (who.live && who.limbs != nullptr) {
        // 2. No elbow or knee the wrong way, on the spot it was pushed to; then feet and hands where they have to be
        anim::limitFolds(*who.limbs, skeleton, pose, asleep);
        if (footwork.moved()) {
            const anim::Pose clip = pose;
            anim::standAt(footwork, *who.limbs, skeleton, now, pose);
            anim::carrySkirt(*who.limbs, skeleton, clip, pose);
        }
        standAndHold(who, now, settled, pose);
    }
    if (who.live && who.gazeRig != nullptr) {
        const anim::GazeRules& rules = anim::gazeRules();
        anim::Gaze& gaze = settled.gaze;
        // 3. Where it looks (and the way back from there, once it no longer does)
        constexpr Real kBack = 1e-4;   // (radians, and as a share: nobody sees less)
        const bool away = gaze.attention > kBack || std::abs(gaze.head.side) > kBack || std::abs(gaze.head.up) > kBack;
        if (who.looksAt) {
            const Vec3 target = stands(who).inverse().transformPoint(*who.looksAt);
            anim::lookAt(rules, *who.gazeRig, skeleton, &target, now, gaze, pose, asleep);
        } else if (away) {
            anim::lookAt(rules, *who.gazeRig, skeleton, nullptr, now, gaze, pose, asleep);
        } else {
            gaze = {};
        }
        // 4. Its blinks: a shut eye is shut wherever it points
        if (!who.gazeRig->lids.empty()) {
            const Real own = recordedBlinks(who, who.gazeRig->lids.front().joint, now);
            anim::shutLids(*who.gazeRig, skeleton, anim::blinkAt(rules, now, who.seed) * (1 - own), pose, asleep);
        }
    }
    // 5. What is left of where its muscles had it
    const Real left = who.back ? who.back->left(now) : 0;
    if (left > 0) {
        const anim::Pose played = pose;
        for (size_t j = 0; j < pose.locals.size(); ++j) pose.locals[j].orientation = (pose.locals[j].orientation * Quat::slerp(Quat(), who.back->turned[j], left)).normalized();
        Transform& first = pose.locals[static_cast<size_t>(who.solid->pieces.front().joint)];
        first.position = first.position + who.back->slid * left;
        if (who.back->steps && who.limbs != nullptr) anim::feetAs(played, *who.limbs, skeleton, pose);
        if (who.limbs != nullptr) anim::carrySkirt(*who.limbs, skeleton, played, pose);
    }
    return pose;
}

anim::Pose bodyAt(const PosedCharacter& who, Real now, Settled& settled) { return bodyOn(who, who.footwork, now, settled); }

// The body the physics has, with its pieces at `places` and all else as in `rest`. The first piece takes it there; of the
// others only how they are turned counts, so no bone is longer or shorter than it was.
anim::Pose fallenPose(const PosedCharacter& who, const anim::Pose& rest, const std::vector<BonePlace>& places) {
    const anim::Skeleton& skeleton = *who.skeleton;
    anim::Pose pose = rest;
    const Mat4 toSelf = stands(who).inverse();
    const Quat upright = who.at.orientation.inverse();
    std::vector<int> pieceOf(pose.locals.size(), -1);
    for (size_t p = 0; p < who.solid->pieces.size(); ++p) pieceOf[static_cast<size_t>(who.solid->pieces[p].joint)] = static_cast<int>(p);
    std::vector<BonePlace> joints(pose.locals.size());
    for (size_t j = 0; j < joints.size(); ++j) {
        const int parent = skeleton.joint(static_cast<int>(j)).parent, piece = pieceOf[j];
        const BonePlace over = parent < 0 ? BonePlace{} : joints[static_cast<size_t>(parent)];
        Transform& local = pose.locals[j];
        if (piece >= 0) {
            const BonePlace& there = places[static_cast<size_t>(piece)];
            const Quat back = over.turned.inverse();
            local.orientation = (back * upright * there.turned).normalized();
            if (piece == 0) local.position = back.rotate(toSelf.transformPoint(there.at) - over.at);
        }
        joints[j] = {over.at + over.turned.rotate(local.position), (over.turned * local.orientation).normalized()};
    }
    if (who.limbs != nullptr) anim::carrySkirt(*who.limbs, skeleton, rest, pose);
    return pose;
}

// Each of its solid pieces' joints in the world, in that pose
std::vector<BonePlace> piecesOf(const PosedCharacter& who, const anim::Pose& pose) {
    const Mat4 toWorld = stands(who);
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, pose);
    const std::vector<Quat> turns = anim::jointTurns(*who.skeleton, pose);
    std::vector<BonePlace> out;
    for (const anim::SolidPiece& piece : who.solid->pieces)
        out.push_back({toWorld.transformPoint(anim::BodyPoint{piece.joint, Vec3(0, 0, 0)}.in(bones)), who.at.orientation * turns[static_cast<size_t>(piece.joint)]});
    return out;
}

// Whether physics moves that joint: its set is awake
bool awake(const PosedCharacter& who, int joint) { return who.sets == nullptr || !sleeps(who, who.sets->of[static_cast<size_t>(joint)]); }

// Its nets put where they are held: as they were modelled on the body, a skirt carried by the thighs
void holdNets(const PosedCharacter& who, anim::Pose& pose) {
    const anim::Skeleton& skeleton = *who.skeleton;
    bool skirt = false;
    for (const anim::SoftNet& net : who.parts->nets)
        for (const anim::SoftNet::Strand& strand : net.strands)
            for (const int j : strand.joints) {
                if (!awake(who, j)) continue;
                pose.locals[static_cast<size_t>(j)] = skeleton.joint(j).bindLocal;
                skirt = skirt || (who.limbs != nullptr && std::find(who.limbs->skirt.begin(), who.limbs->skirt.end(), j) != who.limbs->skirt.end());
            }
    if (!skirt) return;
    anim::carrySkirt(*who.limbs, skeleton, anim::Pose::bind(skeleton), pose);
    for (const anim::SoftNet& net : who.parts->nets) {
        anim::tighten(net, skeleton, pose);
        anim::clearSkin(net, skeleton, pose);
    }
}

// From where they are held, its nets (and what hangs from it, if `hanging`) moved as far as physics has: `share` of the way
// from the step before the last to the last
void drift(const PosedCharacter& who, Real share, bool hanging, anim::Pose& pose) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const anim::LooseParts& parts = *who.parts;
    const auto by = [&](const PosedCharacter::Swing& s) {
        return PosedCharacter::Drift{s.before.slid + (s.after.slid - s.before.slid) * share, Quat::slerp(s.before.turned, s.after.turned, share)};
    };
    const std::vector<Mat4> bones = anim::worldJointMatrices(skeleton, pose);
    std::vector<Quat> turns = anim::jointTurns(skeleton, pose);
    std::vector<Vec3> places;
    for (const Mat4& m : bones) places.push_back(m.transformPoint(Vec3(0, 0, 0)));
    size_t n = 0;
    for (const anim::SoftNet& net : parts.nets)
        for (const anim::SoftNet::Strand& strand : net.strands)
            for (const int joint : strand.joints) {   // (from the top: one that hangs from another finds that where it now is)
                const PosedCharacter::Drift to = by(who.swings[n++]);
                if (!awake(who, joint)) continue;
                const size_t j = static_cast<size_t>(joint), over = static_cast<size_t>(skeleton.joint(joint).parent);
                places[j] = places[j] + turns[j].rotate(to.slid);
                turns[j] = (turns[j] * to.turned).normalized();
                const Quat back = turns[over].inverse();
                pose.locals[j].position = back.rotate(places[j] - places[over]);
                pose.locals[j].orientation = (back * turns[j]).normalized();
            }
    for (size_t p = 0; hanging && p < parts.hanging.size(); ++p) {
        const int joint = parts.hanging[p].joint;
        if (!awake(who, joint)) continue;
        Transform& its = pose.locals[static_cast<size_t>(joint)] = skeleton.joint(joint).bindLocal;
        its.orientation = its.orientation * by(who.swings[n + p]).turned;
    }
}

}  // namespace

bool playMovement(PosedCharacter& who, const std::string& name, const std::vector<std::string>& sets, Real now, bool fades) {
    if (who.movements == nullptr) return false;
    const std::map<std::string, Movement>::const_iterator found = who.movements->find(name);
    if (found == who.movements->end()) return false;
    anim::Playing next;
    next.clip = found->second.clip;
    next.blinks = found->second.blinks;
    next.began = now;
    if (!sets.empty()) next.on.assign(static_cast<size_t>(who.skeleton->jointCount()), 0);
    for (const std::string& set : sets) {
        const int which = who.sets != nullptr ? who.sets->find(set) : -1;
        if (which < 0) return false;
        for (size_t j = 0; j < next.on.size(); ++j)
            if (who.sets->of[j] == which) next.on[j] = 1;
    }
    if (who.hips >= 0 && next.moves(who.hips) && !who.plays.empty()) anim::startWhere(*who.skeleton, who.plays, who.hips, now, next);
    next.fade = fades && !who.plays.empty() ? found->second.fade : 0;
    if (next.fade <= 0) who.jumped = true;
    anim::addPlaying(who.plays, std::move(next));
    return true;
}

void stopLayers(PosedCharacter& who, Real now, bool fades) {
    for (anim::Playing& play : who.plays) {
        if (play.everywhere() || play.ends >= 0) continue;
        if (!fades) play.fade = 0;
        play.ends = now;
    }
    if (!fades) who.jumped = true;
}

bool setAsleep(PosedCharacter& who, const std::string& set, bool asleep) {
    const int which = who.sets != nullptr ? who.sets->find(set) : -1;
    if (which < 0) return false;
    who.asleep.resize(who.sets->names.size(), 0);
    who.asleep[static_cast<size_t>(which)] = asleep ? 1 : 0;
    who.jumped = true;
    return true;
}

const std::vector<Mat4>& poseAt(PosedCharacter& who, Real now) {
    const anim::Skeleton& skeleton = *who.skeleton;
    anim::dropCovered(who.plays, now);
    anim::Pose pose;
    if (who.fallen) {
        std::vector<BonePlace> places;
        for (size_t p = 0; p < who.fallen->after.size(); ++p) {
            const BonePlace &a = who.fallen->before[p], &b = who.fallen->after[p];
            places.push_back({a.at + (b.at - a.at) * who.between, Quat::slerp(a.turned, b.turned, who.between)});
        }
        pose = fallenPose(who, who.limp ? who.fallen->pose : bodyAt(who, now, who.shown), places);
    } else {
        pose = bodyAt(who, now, who.shown);
    }
    // 6. Its loose parts, last: where they hang is where all the rest has ended up
    if (who.live && who.loose && !who.swings.empty()) {
        holdNets(who, pose);
        drift(who, who.between, true, pose);
    }
    who.bones = anim::worldJointMatrices(skeleton, pose);
    return who.bones;
}

Holding holdingAt(PosedCharacter& who, Real now) {
    Holding out;
    const anim::Skeleton& skeleton = *who.skeleton;
    const Mat4 toWorld = stands(who);
    anim::Pose pose = who.fallen ? fallenPose(who, who.fallen->pose, now > who.fallen->at ? who.fallen->next : who.fallen->after) : bodyAt(who, now, who.stepped);
    if (who.solid != nullptr) out.solids = piecesOf(who, pose);
    if (who.parts != nullptr) holdNets(who, pose);
    std::vector<Mat4> bones = anim::worldJointMatrices(skeleton, pose);
    std::vector<Quat> turns = anim::jointTurns(skeleton, pose);
    const auto placeOf = [&](int joint) {
        return BonePlace{toWorld.transformPoint(anim::BodyPoint{joint, Vec3(0, 0, 0)}.in(bones)), who.at.orientation * turns[static_cast<size_t>(joint)]};
    };
    if (who.parts == nullptr) return out;
    const anim::LooseParts& parts = *who.parts;
    const std::vector<Quat> made = anim::jointTurns(skeleton, anim::Pose::bind(skeleton));
    for (const anim::SoftNet& net : parts.nets) {
        Holding::Net held;
        for (const Vec3& knot : anim::netKnots(net, bones)) held.knots.push_back(toWorld.transformPoint(knot));
        for (const anim::SoftNet::Strand& strand : net.strands)
            for (const int j : strand.joints) held.turns.push_back(who.at.orientation * turns[static_cast<size_t>(j)]);
        const int fixed = skeleton.joint(net.strands.front().joints.front()).parent;
        held.turned = fixed < 0 ? who.at.orientation : who.at.orientation * turns[static_cast<size_t>(fixed)] * made[static_cast<size_t>(fixed)].inverse();
        out.nets.push_back(std::move(held));
    }
    for (const anim::HangingBone& part : parts.hanging) pose.locals[static_cast<size_t>(part.joint)] = skeleton.joint(part.joint).bindLocal;
    if (!who.swings.empty()) drift(who, 1, false, pose);
    bones = anim::worldJointMatrices(skeleton, pose);
    turns = anim::jointTurns(skeleton, pose);
    for (const anim::HangingBone& part : parts.hanging) out.hinges.push_back(placeOf(part.joint));
    return out;
}

void beginFall(PosedCharacter& who, Real now, const std::vector<BonePlace>& there, const std::vector<BonePlace>& next) {
    Settled settled = who.stepped;
    PosedCharacter::Fallen fallen;
    fallen.pose = bodyAt(who, now, settled);
    fallen.before = fallen.after = there;
    fallen.next = next;
    fallen.at = now;
    who.fallen = std::move(fallen);
}

std::vector<BonePlace> soughtAt(PosedCharacter& who, Real now) {
    who.fallen->pose = bodyAt(who, now, who.stepped);
    return piecesOf(who, who.fallen->pose);
}

std::vector<BonePlace> soughtOver(PosedCharacter& who, Real now, const Vec3& hips) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const anim::LimbRig& rig = *who.limbs;
    const anim::Pose plays = bodyAt(who, now, who.stepped);
    anim::Pose pose = plays;
    const std::vector<Mat4> feet = anim::worldJointMatrices(skeleton, plays);
    const Vec3 is = anim::placeOf(feet, rig.hips), to = stands(who).inverse().transformPoint(hips);
    anim::slideJoint(skeleton, rig.hips, Vec3(to.x - is.x, 0, to.z - is.z), pose);
    // (legs that do not reach that far bring it down)
    const std::vector<Mat4> bones = anim::worldJointMatrices(skeleton, pose);
    Real shift = 0;
    for (const anim::Limb& limb : rig.limbs)
        if (limb.leg) shift = std::min(shift, anim::legRoom(limb, bones, anim::placeOf(feet, limb.end)));
    anim::slideJoint(skeleton, rig.hips, Vec3(0, shift, 0), pose);
    anim::feetAs(plays, rig, skeleton, pose);
    anim::carrySkirt(rig, skeleton, plays, pose);
    who.fallen->pose = pose;
    return piecesOf(who, pose);
}

namespace {

// From how it is at `now` it goes over to what it plays, in so many seconds
void goBack(PosedCharacter& who, const anim::Pose& is, Real now, Real over) {
    who.back.reset();
    Settled settled = who.stepped;
    const anim::Pose plays = bodyAt(who, now, settled);
    PosedCharacter::Back back;
    for (size_t j = 0; j < is.locals.size(); ++j) back.turned.push_back((plays.locals[j].orientation.inverse() * is.locals[j].orientation).normalized());
    const size_t first = static_cast<size_t>(who.solid->pieces.front().joint);
    back.slid = is.locals[first].position - plays.locals[first].position;
    back.from = now;
    back.over = over;
    who.back = std::move(back);
}

}  // namespace

void endFall(PosedCharacter& who, Real now) {
    if (!who.fallen) return;
    who.back.reset();
    Settled settled = who.stepped;
    goBack(who, fallenPose(who, bodyAt(who, now, settled), who.fallen->after), now, who.solid->muscles.back);
    who.fallen.reset();
}

anim::Rising downAt(const PosedCharacter& who, Real now) {
    const PosedCharacter::Down& down = *who.down;
    const anim::FallRules::Way& way = anim::fallRules().way(down.back);
    if (down.rises >= 0) return anim::risingAt(way, now - down.rises);
    anim::Rising out{way.brace.posture, way.brace.quick, false};
    if (down.landed < 0) return out;
    Real since = now - down.landed;
    for (const anim::FallRules::Phase* to : {&way.land, &way.lie}) {
        const Real part = to->over > 0 ? smoothstep01(std::clamp(since / to->over, Real(0), Real(1))) : Real(1);
        out.posture = anim::mixed(out.posture, to->posture, part);
        out.quick += (to->quick - out.quick) * part;
        since -= to->over;
    }
    return out;
}

size_t chestOf(const PosedCharacter& who) {
    const int upper = who.solid->find("upper_chest"), chest = who.solid->find("chest");
    return static_cast<size_t>(std::max(upper >= 0 ? upper : chest, 0));
}

Vec3 chestFaces(const PosedCharacter& who) {
    const size_t chest = chestOf(who), joint = static_cast<size_t>(who.solid->pieces[chest].joint);
    return (who.fallen->after[chest].turned * who.limbs->rest[joint].inverse()).rotate(Vec3(0, 0, 1));
}

void beginRising(PosedCharacter& who, Real now) {
    const Mat4 toSelf = stands(who).inverse();
    const BonePlace &hips = who.fallen->after.front(), &top = who.fallen->after[chestOf(who)];
    PosedCharacter::Down& down = *who.down;
    // Which way it would face, getting up from there: the way its head is, on its face; its feet, on its back
    down.back = chestFaces(who).y > 0;
    const Vec3 at = toSelf.transformPoint(hips.at), along = (toSelf.transformPoint(top.at) - at) * (down.back ? -1 : 1);
    down.stands.turn = std::atan2(along.x, along.z);
    down.stands.by = Vec3(at.x, 0, at.z) + down.stands.turned().rotate(Vec3(0, 0, anim::fallRules().way(down.back).place * who.limbs->leg));
    const Vec3 from = stands(who).transformPoint(down.stands.by + Vec3(0, at.y + 0.3 * who.solid->tall, 0));
    Vec3 floor, out;
    if (who.ground && who.ground(from, Vec3(0, -who.solid->tall * who.size * who.at.scale.y, 0), floor, out)) down.stands.by.y = toSelf.transformPoint(floor).y;
    else down.stands.by.y = at.y - anim::fallRules().lands / 2 * who.solid->tall;   // (on a thing that is no ground, such as a car)
    // The lie of the land, a leg's length all round where it lies
    constexpr int kSides = 2;
    const Real leg = who.limbs->leg;
    const Vec3 lies = down.stands.turned().inverse().rotate(Vec3(at.x - down.stands.by.x, 0, at.z - down.stands.by.z));
    std::vector<anim::Footing> found;
    for (int x = -kSides; x <= kSides; ++x)
        for (int z = -kSides; z <= kSides; ++z) found.push_back(groundByRising(who, lies + Vec3(x, 0, z) * (leg / kSides)));
    down.slope = anim::slopeOf(found, lies, leg / kSides);
    down.rises = now;
}

void standUp(PosedCharacter& who, Real now) {
    const anim::Pose is = downPose(who, now), clip = playedAt(who, now);
    const anim::RigTable::Muscles::Step& step = who.solid->muscles.step;
    who.footwork.lift = step.lift * who.limbs->leg;
    who.footwork.floor = who.down->stands.by.y;
    anim::Pose level = is;   // (as if the floor it began on were there: `floor` is added last)
    anim::slideJoint(*who.skeleton, who.limbs->hips, Vec3(0, -who.footwork.floor, 0), level);
    anim::joinAt(who.footwork, *who.limbs, *who.skeleton, level, clip, anim::fallRules().turns, now, step.over);
    who.down.reset();
    goBack(who, is, now, anim::fallRules().joins);
    who.back->steps = true;
}

bool joinsAgain(const PosedCharacter& who, Real now) {
    return who.back && who.back->steps && (who.back->left(now) > 0 || who.footwork.under(now));
}

void faceAgain(PosedCharacter& who, Real now) {
    if (who.limbs == nullptr || who.solid == nullptr || who.footwork.to.turn == 0 || who.footwork.under(now)) return;
    anim::turnBack(who.footwork, *who.limbs, *who.skeleton, playedAt(who, now), anim::fallRules().turns, now, who.solid->muscles.step.over);
}

void stepRound(PosedCharacter& who, Real by, Real now) {
    if (who.limbs == nullptr || who.limbs->hips < 0 || who.solid == nullptr) return;
    const anim::RigTable::Muscles::Step& step = who.solid->muscles.step;
    who.footwork.lift = step.lift * who.limbs->leg;
    anim::turnBy(who.footwork, *who.limbs, *who.skeleton, playedAt(who, now), by, now, step.over);
}

namespace {

// How far off the ground a foot is in the air (m)
Real liftedOff(const PosedCharacter& who) { return anim::humanoidRig().stance.lifted * who.limbs->leg * who.size * who.at.scale.y; }

// The points of its soles that have ground within that, posed so: where that ground is, and how far above it they are
struct Sole {
    Vec3 on;
    Real above = 0;
    size_t leg = 0, point = 0;        // which of a leg's it is
    Vec3 out;                         // the way the ground faces there
    bool edge = false;                // none of a leg's own: where the ground ends under a foot, half over the edge of a step
};
std::vector<Sole> solesOver(const PosedCharacter& who, const anim::Pose& pose) {
    const Mat4 toWorld = stands(who);
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, pose);
    const Real air = liftedOff(who);
    std::vector<Sole> out;
    for (size_t l = 0; l < who.limbs->limbs.size(); ++l)
        for (size_t p = 0; p < who.limbs->limbs[l].sole.size(); ++p) {
            const Vec3 sole = toWorld.transformPoint(who.limbs->limbs[l].sole[p].in(bones));
            Vec3 at, up;
            if (who.ground(sole + Vec3(0, air, 0), Vec3(0, -2 * air, 0), at, up)) out.push_back({at, sole.y - at.y, l, p, up});
        }
    // A foot is held up as far as the ground goes under it, not only at its heel and its ball
    const Real touches = anim::humanoidRig().stance.touches * who.limbs->leg * who.size * who.at.scale.y;
    for (size_t s = 0, all = out.size(); s < all; ++s) {
        const Sole from = out[s];
        const std::vector<anim::BodyPoint>& points = who.limbs->limbs[from.leg].sole;
        if (from.point > 1 || from.above > touches || points.size() < 2) continue;
        const Vec3 is = toWorld.transformPoint(points[from.point].in(bones)), to = toWorld.transformPoint(points[1 - from.point].in(bones));
        const anim::Footing goes{true, from.on, from.out};
        const auto on = [&](Real way, Sole& there) {
            const Vec3 p = is + (to - is) * way, level(p.x, goes.under(p), p.z);
            there = {level, p.y - level.y, from.leg, from.point, from.out, true};
            Vec3 up;
            return who.ground(level + Vec3(0, touches, 0), Vec3(0, -2 * touches, 0), there.on, up);
        };
        Sole edge, over;
        if (on(1, over)) continue;
        Real holds = 0, ends = 1;
        for (int halves = 0; halves < 6; ++halves) {   // (to a few millimetres)
            const Real way = (holds + ends) / 2;
            if (on(way, over)) {
                holds = way;
                edge = over;
            } else {
                ends = way;
            }
        }
        if (holds > 0 && edge.above <= touches) out.push_back(edge);
    }
    return out;
}

// How close to the ground its soles are where it stands on them (m). Recorded feet often float a little: if none is on the ground, it
// stands on the lowest, as long as they hold it up at all (footDown)
Real standsWithin(const PosedCharacter& who, const std::vector<Sole>& soles) {
    const Real touches = anim::humanoidRig().stance.touches * who.limbs->leg * who.size * who.at.scale.y;
    Real lowest = soles.empty() ? 0 : soles.front().above;
    for (const Sole& sole : soles) lowest = std::min(lowest, sole.above);
    return lowest <= touches ? touches : lowest + touches;
}

// Whether that point of its soles presses on the ground, where they do so `within` that. Up on its toes a foot has the ball down as
// well: toes bend, and many a skeleton has none. (A tip is no more than an edge to stand on, and a runner had nothing to press with)
bool presses(const std::vector<Sole>& soles, const Sole& sole, Real within) {
    constexpr size_t kHeel = 0;   // (Limb::sole begins with it)
    if (sole.above <= within) return true;
    return !sole.edge && sole.point != kHeel && std::any_of(soles.begin(), soles.end(), [&](const Sole& s) { return !s.edge && s.leg == sole.leg && s.point != kHeel && s.above <= within; });
}

// The one leg it stands on, as the physics has it; none, if it stands on both, or on neither
size_t onlyLeg(const PosedCharacter& who) {
    const size_t none = who.limbs->limbs.size();
    if (!who.fallen || !who.ground) return none;
    size_t only = none;
    const std::vector<Sole> soles = solesOver(who, fallenPose(who, who.fallen->pose, who.fallen->after));
    const Real within = standsWithin(who, soles);
    for (const Sole& sole : soles) {
        if (sole.above > within || sole.leg == only) continue;
        if (only != none) return none;
        only = sole.leg;
    }
    return only;
}

// The leg that goes first, for its movement (posed so) to go on over there. Nobody steps with the only foot they stand on. A foot
// that still waits to follow the last step goes before the other one goes again, or they end up two steps apart (none: not yet). Else,
// going forward or back, the foot that is behind comes past the other; going sideways, the one on that side goes first, or the legs
// would cross
size_t firstLeg(const PosedCharacter& who, const anim::Pose& is, const Vec3& slide, Real now) {
    const anim::LimbRig& rig = *who.limbs;
    const std::vector<anim::Footwork::Part>& feet = who.footwork.feet;
    const auto waits = std::find_if(feet.begin(), feet.end(), [&](const anim::Footwork::Part& f) { return f.held && now < f.since + f.over; });
    if (waits != feet.end()) {
        const size_t next = static_cast<size_t>(waits - feet.begin());
        return next == onlyLeg(who) ? rig.limbs.size() : next;
    }
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, is);
    const Vec3 way = normalize(slide), ahead = anim::jointTurns(*who.skeleton, is)[static_cast<size_t>(rig.hips)].rotate(rig.rest[static_cast<size_t>(rig.hips)].inverse().rotate(Vec3(0, 0, 1)));
    const bool aside = std::abs(dot(way, ahead)) < std::sqrt(Real(0.5));
    const size_t standsOn = onlyLeg(who);
    size_t first = rig.limbs.size();
    Real best = 0;
    for (size_t l = 0; l < rig.limbs.size(); ++l) {
        if (!rig.limbs[l].leg || l == standsOn) continue;
        const Vec3 foot = anim::placeOf(bones, rig.limbs[l].end);
        const Real along = dot(foot, way) * (aside ? 1 : -1);
        if (first == rig.limbs.size() || along > best) {
            first = l;
            best = along;
        }
    }
    return first;
}

// What it plays at `now`, where its feet have taken that by then
anim::Pose steppedAt(const PosedCharacter& who, const anim::Pose& clip, Real now) {
    anim::Pose out = clip;
    anim::standAt(who.footwork, *who.limbs, *who.skeleton, now, out);
    return out;
}

// Somewhere over the floor (the world's), in the skeleton's own space
Vec3 ownSlide(const PosedCharacter& who, const Vec3& by) {
    return who.at.orientation.inverse().rotate(Vec3(by.x, 0, by.z)) / (who.size * who.at.scale.y);
}

// How much of that slide (0 .. 1) that foot can go on by, from where its movement has it now, and land no further from the other
// one than the thighs open
Real strideOf(const PosedCharacter& who, const anim::Pose& clip, const anim::Pose& is, size_t foot, const Vec3& slide) {
    const anim::LimbRig& rig = *who.limbs;
    const Real hips = who.solid->muscles.step.opens * DEG_TO_RAD, opens = rig.opens > 0 ? std::min(rig.opens, hips) : hips, apart = 2 * rig.leg * std::sin(opens / 2);
    const Vec3 lands = who.footwork.to.place(anim::placeOf(anim::worldJointMatrices(*who.skeleton, clip), rig.limbs[foot].end));
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, is);
    const Real long2 = slide.lengthSquared();
    Real most = 1;
    for (size_t l = 0; l < rig.limbs.size() && long2 > 0; ++l) {
        if (!rig.limbs[l].leg || l == foot) continue;
        Vec3 from = lands - anim::placeOf(bones, rig.limbs[l].end);
        from.y = 0;
        // Along the slide: where it is nearest the other foot, and how far on from there it is that far from it
        const Real nearest = -dot(from, slide) / long2, off2 = (from + slide * nearest).lengthSquared();
        most = std::min(most, nearest + std::sqrt(std::max(apart * apart - off2, Real(0)) / long2));
    }
    return std::max(most, Real(0));
}

}  // namespace

std::optional<Vec3> stepAside(PosedCharacter& who, const Vec3& by, Real now) {
    if (who.limbs == nullptr || who.limbs->hips < 0 || who.solid == nullptr) return {};
    const anim::LimbRig& rig = *who.limbs;
    const Mat4 toWorld = stands(who);
    Vec3 slide = ownSlide(who, by);
    const anim::Pose clip = playedAt(who, now), is = steppedAt(who, clip, now);
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, clip);
    const anim::StanceRules& rules = anim::humanoidRig().stance;
    const size_t first = firstLeg(who, is, slide, now);
    if (first == rig.limbs.size()) return {};
    const Real goes = strideOf(who, clip, is, first, slide);
    slide = slide * goes;
    if (slide.length() < who.solid->muscles.step.from * rig.leg) return {};
    const Vec3 lands = toWorld.transformPoint(who.footwork.to.place(anim::placeOf(bones, rig.limbs[first].end)) + slide + Vec3(0, who.footwork.floor, 0)), up(0, rules.step * rig.leg * who.size * who.at.scale.y, 0);
    Vec3 at, out;
    if (who.ground && !who.ground(lands + up, up * -3, at, out)) return {};
    anim::Standing to = who.footwork.to;
    to.by = to.by + slide;
    who.footwork.lift = who.solid->muscles.step.lift * rig.leg;
    anim::stepTo(who.footwork, rig, *who.skeleton, clip, to, first, now, who.solid->muscles.step.over, true);
    return by * goes;
}

Vec3 aimStep(PosedCharacter& who, const Vec3& by, Real now) {
    const std::vector<anim::Footwork::Part>& feet = who.footwork.feet;
    const auto flies = std::find_if(feet.begin(), feet.end(), [&](const anim::Footwork::Part& f) { return f.over > 0 && now >= f.since && now < f.since + f.over; });
    const Vec3 slide = ownSlide(who, by);
    Real goes = 1;
    if (flies != feet.end()) {
        const anim::Pose clip = playedAt(who, now);
        goes = strideOf(who, clip, steppedAt(who, clip, now), static_cast<size_t>(flies - feet.begin()), slide);
    }
    who.footwork.to.by = who.footwork.to.by + slide * goes;
    return by * goes;
}

namespace {

// The middle of its weight, with its solid pieces there
Vec3 weightAt(const PosedCharacter& who, const std::vector<BonePlace>& pieces) {
    const Real size = who.size * who.at.scale.y;
    Vec3 out;
    for (size_t p = 0; p < pieces.size(); ++p) out = out + (pieces[p].at + pieces[p].turned.rotate(who.heavy[p] * size)) * who.solid->pieces[p].share;
    return out;
}

// `plays`: the soles of what it plays, if that is another pose. Where that has one down, one that is as good as down counts as well:
// held to the millimetre, a body that did just what it plays was left with a sliver to stand on, and thrown off it
anim::Balance balanceIn(const PosedCharacter& who, const anim::Pose& pose, const std::vector<Sole>& soles, const std::vector<Sole>& plays, const Vec3& before, Real dt, Real gravity) {
    const Real within = standsWithin(who, soles), meant = standsWithin(who, plays);
    const auto down = [&](const Sole& sole) {
        return presses(soles, sole, within) || std::any_of(plays.begin(), plays.end(), [&](const Sole& p) { return p.leg == sole.leg && p.point == sole.point && p.edge == sole.edge && presses(plays, p, meant); });
    };
    std::vector<Vec3> touching;
    for (const Sole& sole : soles)
        if (down(sole)) touching.push_back(sole.on);
    const Vec3 weight = weightAt(who, piecesOf(who, pose));
    const Real floor = who.at.position.y + who.footwork.floor * who.size * who.at.scale.y;
    return anim::balanceOf(touching, floor, weight, (weight - before) / dt, gravity);
}

// How far from their middle its soles press, all of a foot that is down, if only on its toes (m). In the air: nothing
Real spreadOf(const PosedCharacter& who, const std::vector<Sole>& soles) {
    const Real within = standsWithin(who, soles);
    std::vector<Vec3> on;
    for (const Sole& sole : soles)
        if (std::any_of(soles.begin(), soles.end(), [&](const Sole& s) { return s.leg == sole.leg && s.above <= within; })) on.push_back(sole.on);
    Vec3 middle;
    for (const Vec3& p : on) middle = middle + p / static_cast<Real>(on.size());
    Real out = 0;
    for (const Vec3& p : on) out += Vec3(p.x - middle.x, 0, p.z - middle.z).length() / static_cast<Real>(on.size());
    return out;
}

}  // namespace

Real footDown(const PosedCharacter& who) {
    if (!who.fallen || who.limbs == nullptr || !who.ground) return 0;
    const Real air = liftedOff(who);
    Real lowest = air;
    for (const Sole& sole : solesOver(who, fallenPose(who, who.fallen->pose, who.fallen->after))) lowest = std::min(lowest, sole.above);
    return 1 - smoothstep(Real(0), air, lowest);
}

Poly2 standsWhileStepping(const PosedCharacter& who, const Vec3& by, Real now) {
    if (!who.fallen || who.limbs == nullptr || who.limbs->hips < 0 || !who.ground) return {};
    const std::vector<anim::Footwork::Part>& feet = who.footwork.feet;
    const auto goes = std::find_if(feet.begin(), feet.end(), [&](const anim::Footwork::Part& f) { return f.over > 0 && now >= f.since && now < f.since + f.over; });
    const size_t first = goes != feet.end() ? static_cast<size_t>(goes - feet.begin()) : firstLeg(who, steppedAt(who, playedAt(who, now), now), ownSlide(who, by), now);
    const std::vector<Sole> soles = solesOver(who, fallenPose(who, who.fallen->pose, who.fallen->after));
    const Real within = standsWithin(who, soles);
    Poly2 rest;
    for (const Sole& sole : soles)
        if (sole.leg != first && presses(soles, sole, within)) rest.push_back(Vec2(sole.on.x, sole.on.z));
    return convexHull(rest);
}

std::optional<PosedCharacter::Poise> poiseAt(const PosedCharacter& who, Real now, Real dt, Real gravity) {
    if (who.limbs == nullptr || who.solid == nullptr || who.heavy.size() != who.solid->pieces.size() || !who.ground || who.down || who.limp || joinsAgain(who, now)) return {};
    // What it plays a step ago, now and in a step, on the spot it goes on from: a step it is still taking is not of the recording.
    // (Worked out on the side: nothing of it has moved on for this)
    anim::Footwork there = who.footwork;
    there.feet.clear();
    there.hips = {};
    const auto playsAt = [&](Real when) {
        // (on the ground as its feet have settled on it by now. Settled anew for each moment, they were millimetres apart, which in a
        // sixtieth of a second is a push: on a slope of 5 degrees it threw a dancer off their feet)
        Settled settled = who.stepped;
        if (settled.stance.last >= 0) settled.stance.last = when;
        return bodyOn(who, there, when, settled);
    };
    const anim::Pose plays = playsAt(now);
    const std::vector<BonePlace> pieces = piecesOf(who, plays);
    const Vec3 at = weightAt(who, pieces), was = leapt(who, now - dt, now) ? at : weightAt(who, piecesOf(who, playsAt(now - dt)));
    PosedCharacter::Poise out;
    const std::vector<Sole> soles = solesOver(who, plays);
    out.plays = balanceIn(who, plays, soles, {}, was, dt, gravity);
    out.hips = pieces.front();
    if (!leapt(who, now, now + dt)) out.drives = (weightAt(who, piecesOf(who, playsAt(now + dt))) - at * 2 + was) / (dt * dt);
    out.is = out.plays;
    out.spread = spreadOf(who, soles);
    if (who.fallen) {
        const anim::Pose is = fallenPose(who, who.fallen->pose, who.fallen->after);
        const std::vector<Sole> its = solesOver(who, is);
        out.is = balanceIn(who, is, its, soles, weightAt(who, who.fallen->before), dt, gravity);
        out.spread = spreadOf(who, its);
        const Real within = standsWithin(who, its);
        Vec3 faces;
        for (const Sole& sole : its)
            if (presses(its, sole, within)) faces = faces + sole.out;
        if (faces.y > 0) out.ground = normalize(faces);
    }
    out.leans = anim::keptWithin(out.plays.stands() ? out.plays.footprint : out.is.footprint, out.plays.heads, anim::humanoidRig().stance.leans);
    out.dot = out.leans + (out.is.heads - out.plays.heads);
    // A foot that moves fast is a little late. What it plays leans on is under it all the same, unless it is stepping there
    if (out.is.stands() && !who.footwork.under(now)) {
        out.is.footprint.push_back(out.leans);
        out.is.footprint = convexHull(out.is.footprint);
    }
    out.inside = anim::insideBy(out.is.footprint, out.dot);
    return out;
}

void drawPoise(const PosedCharacter& who, DebugDraw& out) {
    if (!who.poise) return;
    constexpr Real kAbove = 0.01, kDot = 0.03;   // (m)
    const Vec3 lines(1, 1, 1), steady(0.2, 1, 0.3), tips(1, 0.2, 0.15), recorded(0.5, 0.5, 0.55), up(0, 1, 0);
    const PosedCharacter::Poise& poise = *who.poise;
    const Poly2& feet = poise.is.footprint;
    if (!poise.is.stands()) return;
    const auto on = [&](const Vec2& p) { return Vec3(p.x, poise.is.floor + kAbove, p.y); };
    for (size_t k = 0; k < feet.size(); ++k) out.line(on(feet[k]), on(feet[(k + 1) % feet.size()]), lines);
    out.circle(on(poise.leans), up, kDot, recorded);
    const Vec3 colour = poise.inside >= 0 ? steady : tips;
    out.line(on(poise.leans), on(poise.dot), colour);
    for (const Real wide : {kDot, kDot * 0.66, kDot * 0.33}) out.circle(on(poise.dot), up, wide, colour);
}

std::vector<PosedCharacter::Drift> driftsOf(const PosedCharacter& who, size_t net, const Holding::Net& held, const std::vector<Vec3>& now) {
    const anim::SoftNet& its = who.parts->nets[net];
    const std::vector<Quat> turned = anim::netTurns(its, held.knots, now);
    const Real size = who.size * who.at.scale.y;
    std::vector<PosedCharacter::Drift> out;
    size_t start = 0;
    for (const anim::SoftNet::Strand& strand : its.strands) {
        for (size_t k = 0; k < strand.joints.size(); ++k) {
            const size_t knot = start + its.first() + k;
            const Quat was = held.turns[out.size()], back = was.inverse();
            out.push_back({back.rotate(now[knot] - held.knots[knot]) / size, back * turned[out.size()] * was});
        }
        start += its.knots(strand);
    }
    return out;
}

std::vector<float> poseRows(PosedCharacter& who, Real now) {
    const anim::Skeleton& skeleton = *who.skeleton;
    std::vector<float> rows;
    rows.reserve(static_cast<size_t>(skeleton.jointCount()) * 12);
    anim::appendSkinRows(anim::skinningMatrices(skeleton, poseAt(who, now)), Mat4::scale(who.size, who.size, who.size),
                         static_cast<uint32_t>(skeleton.jointCount()), rows);
    return rows;
}

bool showPose(PosedCharacter& who, Real now, Renderer& renderer) {
    if (still(who, now)) return false;
    const bool cut = who.shownAt < 0 || who.jumped || leapt(who, who.shownAt, now);
    renderer.poseMeshes(who.meshes, poseRows(who, now), cut);
    who.shownAt = now;
    who.jumped = false;
    return true;
}

void drawBones(const PosedCharacter& who, DebugDraw& out) {
    const Mat4 toWorld = stands(who);
    std::vector<Mat4> bones = who.bones;
    std::vector<Vec3> colours;
    for (size_t j = 0; j < bones.size(); ++j) {
        bones[j] = toWorld * bones[j];
        const int set = who.sets != nullptr ? who.sets->of[j] : 0;
        colours.push_back(sleeps(who, set) ? Vec3(0.35, 0.35, 0.35) : setColour(set));
    }
    anim::debugDrawSkeleton(out, *who.skeleton, bones, colours);
}

Vec3 setColour(int set) {
    constexpr Real kGolden = 0.61803398875;   // steps round the colour wheel by this never come close to an earlier one
    const auto wave = [&](Real shift) { return 0.5 + 0.5 * std::cos(TAU * (set * kGolden + shift)); };
    return Vec3(wave(0), wave(1.0 / 3.0), wave(2.0 / 3.0));
}

Vec3 capsulePlace(const PosedCharacter& who, Real now) {
    Vec3 under(0, 0, 0);
    if (who.hips >= 0) under = anim::hipsAt(who.footwork, anim::playedPlace(*who.skeleton, who.plays, who.hips, now, sleepingJoints(who)), now) * who.size;
    return who.at.position +
           who.at.orientation.rotate(Vec3(under.x * who.at.scale.x, who.capsuleMiddle + who.footwork.floor * who.size * who.at.scale.y, under.z * who.at.scale.z));
}

bool leapt(const PosedCharacter& who, Real from, Real to) {
    return std::any_of(who.plays.begin(), who.plays.end(), [&](const anim::Playing& p) {
        return p.clip->hold > 0 && from >= p.began && p.clip->rounds(p.into(from)) != p.clip->rounds(p.into(to));
    });
}

}  // namespace engine
