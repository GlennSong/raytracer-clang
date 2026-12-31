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

    std::vector<anim::Footing> ground;
    if (who.ground && who.feelsGround) {
        const Real above = rules.step * limbs.leg, below = rules.drop * limbs.leg;
        for (const Vec3& probe : anim::footProbes(limbs, anim::worldJointMatrices(skeleton, pose))) {
            anim::Footing f;
            const Vec3 from = toWorld.transformPoint(Vec3(probe.x, above, probe.z)), to = toWorld.transformPoint(Vec3(probe.x, -below, probe.z));
            f.found = who.ground(from, to - from, f.at, f.out);
            f.at = toSelf.transformPoint(f.at);
            f.out = upright.rotate(f.out);
            ground.push_back(f);
        }
    }
    const anim::Pose flat = pose;
    anim::standOn(rules, limbs, skeleton, ground, now, settled.stance, pose);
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

// The body at `now`, all but its loose parts, going on from `settled`
anim::Pose bodyAt(const PosedCharacter& who, Real now, Settled& settled) {
    const anim::Skeleton& skeleton = *who.skeleton;
    const std::vector<char> asleep = sleepingJoints(who);

    // 1. What it plays, and the layers over it
    anim::Pose pose = anim::playedPose(skeleton, who.plays, now, asleep);
    if (who.live && who.limbs != nullptr) {
        // 2. No elbow or knee the wrong way; then feet and hands where they have to be
        anim::limitFolds(*who.limbs, skeleton, pose, asleep);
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
        if (who.limbs != nullptr) anim::carrySkirt(*who.limbs, skeleton, played, pose);
    }
    return pose;
}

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
    for (const anim::SoftNet& net : who.parts->nets) anim::tighten(net, skeleton, pose);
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

void endFall(PosedCharacter& who, Real now) {
    if (!who.fallen) return;
    who.back.reset();
    Settled settled = who.stepped;
    const anim::Pose plays = bodyAt(who, now, settled), is = fallenPose(who, plays, who.fallen->after);
    PosedCharacter::Back back;
    for (size_t j = 0; j < is.locals.size(); ++j) back.turned.push_back((plays.locals[j].orientation.inverse() * is.locals[j].orientation).normalized());
    const size_t first = static_cast<size_t>(who.solid->pieces.front().joint);
    back.slid = is.locals[first].position - plays.locals[first].position;
    back.from = now;
    back.over = who.solid->muscles.back;
    who.back = std::move(back);
    who.fallen.reset();
}

Real footDown(const PosedCharacter& who) {
    if (!who.fallen || who.limbs == nullptr || !who.ground) return 0;
    const Mat4 toWorld = stands(who);
    const std::vector<Mat4> bones = anim::worldJointMatrices(*who.skeleton, fallenPose(who, who.fallen->pose, who.fallen->after));
    const Real air = anim::humanoidRig().stance.lifted * who.limbs->leg * who.size * who.at.scale.y;
    Real lowest = air;
    for (const anim::Limb& limb : who.limbs->limbs)
        for (const anim::BodyPoint& p : limb.sole) {
            const Vec3 sole = toWorld.transformPoint(p.in(bones));
            Vec3 at, out;
            if (who.ground(sole + Vec3(0, air, 0), Vec3(0, -2 * air, 0), at, out)) lowest = std::min(lowest, sole.y - at.y);
        }
    return 1 - smoothstep(Real(0), air, lowest);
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
    if (who.hips >= 0) under = anim::playedPlace(*who.skeleton, who.plays, who.hips, now, sleepingJoints(who)) * who.size;
    return who.at.position +
           who.at.orientation.rotate(Vec3(under.x * who.at.scale.x, who.capsuleMiddle, under.z * who.at.scale.z));
}

bool leapt(const PosedCharacter& who, Real from, Real to) {
    return std::any_of(who.plays.begin(), who.plays.end(), [&](const anim::Playing& p) {
        return p.clip->hold > 0 && from >= p.began && p.clip->rounds(p.into(from)) != p.clip->rounds(p.into(to));
    });
}

}  // namespace engine
