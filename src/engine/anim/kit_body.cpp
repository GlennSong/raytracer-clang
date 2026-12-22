#include "kit_body.h"

#include "../mesh_builder.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace engine {
namespace anim {

namespace {

constexpr Real kFirstPersonGirth = 0.7;
constexpr Real kArmHang = 0.27;      // a free arm hangs at least this far out (x per length): the kit's own stand clip
constexpr Real kAnkleTurn = 0.7;     // how far a foot turns on its ankle to lie flat (radians)
constexpr Real kReachShift = 0.3;    // the most a body moves toward a hold its arm is too short for (m, a 1.8 m person)
constexpr Real kStandDrop = 0.06;    // the most the hips come down to put the soles where the blocks' are

Real clampCos(Real c) { return std::clamp(c, Real(-1), Real(1)); }

int heaviest(const VertexWeights& w) {
    int best = 0;
    for (int k = 1; k < 4; ++k)
        if (w.weights[k] > w.weights[best]) best = k;
    return w.joints[best];
}

// The triangles all of whose corners follow one of `keep`, on their own vertices.
SkinnedMesh cut(const SkinnedMesh& whole, const std::set<int>& keep) {
    SkinnedMesh out;
    std::vector<int> moved(whole.bind.vertices.size(), -1);
    for (std::size_t t = 0; t + 2 < whole.bind.indices.size(); t += 3) {
        bool in = true;
        for (std::size_t c = 0; c < 3; ++c) in = in && keep.count(heaviest(whole.influences[whole.bind.indices[t + c]])) > 0;
        if (!in) continue;
        for (std::size_t c = 0; c < 3; ++c) {
            const std::size_t v = whole.bind.indices[t + c];
            if (moved[v] < 0) {
                moved[v] = static_cast<int>(out.bind.vertices.size());
                out.bind.vertices.push_back(whole.bind.vertices[v]);
                out.influences.push_back(whole.influences[v]);
            }
            out.bind.indices.push_back(static_cast<uint32_t>(moved[v]));
        }
    }
    return out;
}

}  // namespace

bool KitBody::make(const CharacterKit& kit, const KitPerson& person) {
    made_ = false;
    cuff_ = 0;
    std::map<std::string, CharacterKit::Body>::const_iterator found = kit.bodies.find(person.body);
    if (found == kit.bodies.end()) return false;
    const RigTable& table = humanoidRig();
    const RoleMap& roles = found->second.roles;
    skeleton_ = found->second.model.skeleton;
    bindWorld_ = worldJointMatrices(skeleton_, Pose::bind(skeleton_));
    fit_ = 1.8 / standingHeight(kit, person.body);
    std::vector<Vec3> at;
    for (const Mat4& m : bindWorld_) at.push_back(m.transformPoint(Vec3(0, 0, 0)) * fit_);

    bindAt_ = at;

    SkinnedMesh whole;
    for (const SkinnedMesh& m : kitPersonMeshes(kit, person)) {
        MeshBuilder::append(whole.bind, m.bind);
        whole.influences.insert(whole.influences.end(), m.influences.begin(), m.influences.end());
    }
    const std::vector<Mat4> bindSkin = skinningMatrices(skeleton_, bindWorld_);
    const RenderMesh stood = skinMesh(whole, bindSkin);

    static const char* const kSide[2] = {".L", ".R"};
    for (int k = 0; k < BlockBody::kLimbs; ++k) {
        const bool leg = k >= 2;
        const std::string side = kSide[k % 2];
        Limb& l = limbs_[static_cast<std::size_t>(k)];
        l.upper = roles.joint(table, (leg ? "thigh" : "upper_arm") + side);
        l.lower = roles.joint(table, (leg ? "shin" : "forearm") + side);
        l.end = roles.joint(table, (leg ? "foot" : "hand") + side);
        l.toe = leg ? roles.joint(table, "toe" + side) : -1;
        if (l.upper < 0 || l.lower < 0 || l.end < 0) return false;
        l.root = at[static_cast<std::size_t>(l.upper)];
        l.mid = at[static_cast<std::size_t>(l.lower)];
        l.tip = at[static_cast<std::size_t>(l.end)];
        l.a = (l.mid - l.root).length();
        l.b = (l.tip - l.mid).length();
        const Vec3 u = normalize(l.mid - l.root), d = normalize(l.tip - l.mid);
        // hanging, a knee folds about +x and an elbow about -x (solveLimb); in the bind the limb is swung out from there
        const Vec3 hinge(leg ? 1 : -1, 0, 0);
        l.upperFrame = frameOf(hangAlong(u).rotate(hinge), u * -1.0);
        l.lowerFrame = frameOf(hangAlong(d).rotate(hinge), d * -1.0);
        if (leg) {
            l.past = l.tip.y;   // (the file's people stand on y = 0)
        } else {
            Real reach = 0;
            for (std::size_t v = 0; v < stood.vertices.size(); ++v)
                if (heaviest(whole.influences[v]) == l.end)
                    reach = std::max(reach, dot(stood.vertices[v].position * fit_ - l.tip, d));
            l.past = reach * 0.6;   // the palm, short of the fingertips
        }
    }
    hip_ = (limbs_[2].root + limbs_[3].root) * 0.5;
    neck_ = roles.joint(table, "neck");
    head_ = roles.joint(table, "head");
    if (neck_ < 0 || head_ < 0) return false;
    neckAt_ = at[static_cast<std::size_t>(neck_)];
    headAt_ = at[static_cast<std::size_t>(head_)];

    std::set<int> body;
    for (int j = 0; j < skeleton_.jointCount(); ++j)
        if (j != head_ && j != neck_) body.insert(j);
    skins_[Headless] = cut(whole, body);
    for (int k = 0; k < 2; ++k) {
        const Limb& l = limbs_[static_cast<std::size_t>(k)];
        SkinnedMesh& arm = skins_[static_cast<std::size_t>(k == 0 ? LeftArm : RightArm)];
        arm = cut(whole, {l.upper, l.lower, l.end});
        // slimmer about the line of its bones (the bind's arm is straight), the bones as long
        const Vec3 from = l.root * (1.0 / fit_), along = normalize(l.tip - l.root);
        int atWrist = 0;
        for (std::size_t v = 0; v < arm.bind.vertices.size(); ++v) {
            Vec3& p = arm.bind.vertices[v].position;
            const Vec3 onLine = from + along * dot(p - from, along);
            p = onLine + (p - onLine) * kFirstPersonGirth;
            const Real past = dot(p * fit_ - l.tip, along);
            if (k == 0 && std::abs(past) < 0.03) { cuff_ += (p - onLine).length() * fit_; ++atWrist; }
        }
        if (k == 0) cuff_ = atWrist > 0 ? cuff_ / atWrist : Real(0.03);
    }
    skins_[Whole] = std::move(whole);
    made_ = true;
    return true;
}

KitBody::Move KitBody::limbMove(const Quat& bindFrame, const Vec3& hinge, const Vec3& dir, const Vec3& bindJoint,
                                const Vec3& at) const {
    Move m;
    m.turn = frameOf(hinge, dir * -1.0) * bindFrame.conjugate();
    m.shift = at - m.turn.rotate(bindJoint);
    return m;
}

// (p.joints[upper] must still be the torso's move: the limb hangs from where the torso put its root)
void KitBody::setLimb(Posed& p, int limb, Real scale, const Vec3& upperDir, const Vec3& lowerDir, const Vec3& hinge) const {
    const Limb& l = limbs_[static_cast<std::size_t>(limb)];
    const Vec3 u = normalize(upperDir), d = normalize(lowerDir);
    const Vec3 h = normalize(hinge - u * dot(hinge, u));
    const Vec3 root = p.joints[static_cast<std::size_t>(l.upper)](l.root * scale);
    const Move upper = limbMove(l.upperFrame, h, u, l.root * scale, root);
    const Vec3 lowerHinge = normalize(h - d * dot(h, d));
    const Move lower = limbMove(l.lowerFrame, lowerHinge, d, l.mid * scale, upper(l.mid * scale));
    Move end = lower;
    if (limb >= 2 && d.y < -0.2) {
        // A FOOT LIES FLAT as far as its ankle turns: the blocks have none, and would point the toes on every step
        const Vec3 flatHinge(lowerHinge.x, 0, lowerHinge.z);
        if (flatHinge.lengthSquared() > 0.25) {
            const Quat flat = frameOf(normalize(flatHinge), Vec3(0, 1, 0));
            const Real c = std::abs(end.turn.x * flat.x + end.turn.y * flat.y + end.turn.z * flat.z + end.turn.w * flat.w);
            const Real angle = 2.0 * std::acos(std::min(Real(1), c));
            const Vec3 ankle = lower(l.tip * scale);
            end.turn = Quat::slerp(end.turn, flat, angle > kAnkleTurn ? kAnkleTurn / angle : Real(1));
            end.shift = ankle - end.turn.rotate(l.tip * scale);
        }
    }
    p.joints[static_cast<std::size_t>(l.upper)] = upper;
    p.joints[static_cast<std::size_t>(l.lower)] = lower;
    p.joints[static_cast<std::size_t>(l.end)] = end;
    if (l.toe >= 0) p.joints[static_cast<std::size_t>(l.toe)] = end;
}

void KitBody::aimLimb(Posed& p, int limb, Real scale, const Vec3& end, const Vec3& hinge) const {
    const Limb& l = limbs_[static_cast<std::size_t>(limb)];
    const Vec3 root = p.joints[static_cast<std::size_t>(l.upper)](l.root * scale);
    // a hand goes with its forearm, so the grip is the bone's end; a foot turns on its ankle, so `end` is the ankle's
    const Real a = l.a * scale, b = (l.b + (limb < 2 ? l.past : Real(0))) * scale;
    const Vec3 to = end - root;
    const Real dist = to.length();
    const Vec3 d = dist > 1e-6 ? to * (1.0 / dist) : Vec3(0, -1, 0);
    const Real c = std::clamp(dist, std::abs(a - b) + Real(1e-4), a + b - Real(1e-5));
    const Vec3 flat = hinge - d * dot(hinge, d);
    const Vec3 h = flat.lengthSquared() > 1e-8 ? normalize(flat) : normalize(cross(d, Vec3(0.31, 0.2, 0.93)));
    const Vec3 side = cross(d, h);   // the way the elbow or knee points (hinge = side x d)
    const Real ca = clampCos((a * a + c * c - b * b) / (2 * a * c));
    const Vec3 u = d * ca + side * std::sqrt(std::max(Real(0), 1 - ca * ca));
    setLimb(p, limb, scale, u, normalize(d * c - u * a), h);
}

KitBody::Posed KitBody::pose(const std::array<PartTransform, BlockBody::kParts>& blocks, Real scale, const Held& held) const {
    Posed p;
    p.size = fit_ * scale;
    const PartTransform& torso = blocks[BlockBody::Torso];
    Move body;
    body.turn = torso.orientation;
    const Vec3 hipBlock = jointOf(BlockBody::Torso, torso, scale);
    body.shift = hipBlock - body.turn.rotate(hip_ * scale);

    struct Way { Vec3 upper, lower, hinge, end; };
    std::array<Way, BlockBody::kLimbs> ways;
    for (int k = 0; k < BlockBody::kLimbs; ++k) {
        const PartTransform& up = blocks[static_cast<std::size_t>(BlockBody::upper(k))];
        const PartTransform& lo = blocks[static_cast<std::size_t>(BlockBody::lower(k))];
        ways[static_cast<std::size_t>(k)] = {up.orientation.rotate(Vec3(0, -1, 0)), lo.orientation.rotate(Vec3(0, -1, 0)),
                                             up.orientation.rotate(Vec3(1, 0, 0)), endOf(BlockBody::lower(k), lo, scale)};
        if (k < 2 && !held.hand[k]) {
            // AN ARM HANGS A LITTLE OUT from the ribs, as the kit's people stand: the blocks' hangs plumb
            const Real side = k == 0 ? 1 : -1;
            for (Vec3* d : {&ways[static_cast<std::size_t>(k)].upper, &ways[static_cast<std::size_t>(k)].lower}) {
                Vec3 own = body.turn.conjugate().rotate(*d);
                const Real least = kArmHang * std::max(Real(0), -own.y);
                if (own.x * side < least) *d = body.turn.rotate(normalize(Vec3(side * least, own.y, own.z)));
            }
        }
    }
    if (!held.hip) {
        // STANDING, the kit's shorter legs would hang the soles off the ground: the hips come down by what they lack
        const Vec3 down = body.turn.rotate(Vec3(0, -1, 0));
        Real lack = 0;
        for (int k = 2; k < 4; ++k) {
            const Limb& l = limbs_[static_cast<std::size_t>(k)];
            const Way& w = ways[static_cast<std::size_t>(k)];
            const Vec3 kitEnd = body(l.root * scale) + (w.upper * l.a + w.lower * (l.b + l.past)) * scale;
            lack += 0.5 * dot(w.end - kitEnd, down);
        }
        body.shift = body.shift + down * std::clamp(lack, Real(0), kStandDrop * scale);
        // A HOLD PAST THE KIT'S SHORTER ARM draws the whole body to it
        // (one hand at a time, a few rounds: two holds apart settle where both reach)
        Vec3 pull(0, 0, 0);
        for (int round = 0; round < 6; ++round)
            for (int k = 0; k < 2; ++k) {
                if (!held.hand[k]) continue;
                const Limb& l = limbs_[static_cast<std::size_t>(k)];
                const Vec3 to = ways[static_cast<std::size_t>(k)].end - body(l.root * scale) - pull;
                const Real lacks = to.length() - 0.995 * (l.a + l.b + l.past) * scale;
                if (lacks > 0) pull = pull + normalize(to) * lacks;
            }
        const Real most = kReachShift * scale;
        if (pull.length() > most) pull = normalize(pull) * most;
        body.shift = body.shift + pull;
    }
    p.joints.assign(static_cast<std::size_t>(skeleton_.jointCount()), body);

    Move neck, head;
    head.turn = blocks[BlockBody::Head].orientation;
    neck.turn = Quat::slerp(body.turn, head.turn, 0.5);
    neck.shift = body(neckAt_ * scale) - neck.turn.rotate(neckAt_ * scale);
    head.shift = neck(headAt_ * scale) - head.turn.rotate(headAt_ * scale);
    p.joints[static_cast<std::size_t>(neck_)] = neck;
    p.joints[static_cast<std::size_t>(head_)] = head;

    for (int k = 0; k < BlockBody::kLimbs; ++k) {
        const Way& w = ways[static_cast<std::size_t>(k)];
        if (k < 2 && held.hand[k])
            aimLimb(p, k, scale, w.end, w.hinge);
        else if (k >= 2 && held.feet)
            aimLimb(p, k, scale, w.end - w.lower * (limbs_[static_cast<std::size_t>(k)].past * scale), w.hinge);
        else
            setLimb(p, k, scale, w.upper, w.lower, w.hinge);
    }
    return p;
}

KitBody::Posed KitBody::armOnly(int side, const Vec3& shoulder, const Quat& facing, const Vec3& grip, const Vec3& hinge,
                                Real scale) const {
    const Limb& l = limbs_[static_cast<std::size_t>(side)];
    Posed p;
    p.size = fit_ * scale;
    const Vec3 to = grip - shoulder;
    const Real lacks = to.length() - 0.995 * (l.a + l.b + l.past) * scale;
    const Vec3 root = lacks > 0 ? shoulder + normalize(to) * lacks : shoulder;
    Move body;
    body.turn = facing;
    body.shift = root - facing.rotate(l.root * scale);
    p.joints.assign(static_cast<std::size_t>(skeleton_.jointCount()), body);
    aimLimb(p, side, scale, grip, hinge);
    return p;
}

KitBody::Posed KitBody::played(const Pose& locals, const Vec3& feet, const Quat& facing, Real scale) const {
    Posed p;
    p.size = fit_ * scale;
    p.joints.resize(static_cast<std::size_t>(skeleton_.jointCount()));
    if (locals.locals.size() != p.joints.size()) return p;
    const std::vector<Mat4> moves = skinningMatrices(skeleton_, worldJointMatrices(skeleton_, locals));
    for (std::size_t j = 0; j < moves.size(); ++j) {
        p.joints[j].turn = facing * Quat::fromRotationMatrix(moves[j]);
        p.joints[j].shift = feet + facing.rotate(moves[j].transformPoint(Vec3(0, 0, 0)) * p.size);
    }
    return p;
}

Pose KitBody::strided(Pose locals, const Pose& about, Real by) const {
    if (locals.locals.size() != about.locals.size()) return locals;
    for (int k = 0; k < BlockBody::kLimbs; ++k) {
        const std::size_t j = static_cast<std::size_t>(limbs_[static_cast<std::size_t>(k)].upper);
        const Real reach = k >= 2 ? by : 1 + (by - 1) * 0.5;
        locals.locals[j].orientation = Quat::slerp(about.locals[j].orientation, locals.locals[j].orientation, reach).normalized();
    }
    return locals;
}

void KitBody::crouch(Posed& p, Real down, Real lean) const {
    if (down <= 0 && lean == 0) return;
    const Real scale = p.size / fit_;
    std::array<Move, 2> feet, toes;
    for (int s = 0; s < 2; ++s) {
        const Limb& l = limbs_[static_cast<std::size_t>(2 + s)];
        feet[static_cast<std::size_t>(s)] = p.joints[static_cast<std::size_t>(l.end)];
        if (l.toe >= 0) toes[static_cast<std::size_t>(s)] = p.joints[static_cast<std::size_t>(l.toe)];
    }
    const int hips = skeleton_.joint(limbs_[2].upper).parent;
    const Vec3 at = hip(p);
    const Vec3 left = (hips >= 0 ? p.joints[static_cast<std::size_t>(hips)] : p.joints[0]).turn.rotate(Vec3(1, 0, 0));
    const Quat tip = Quat::fromAxisAngle(left, lean);
    // (the hips go back as the back goes forward, to stay over the feet)
    const Vec3 back = normalize(cross(left, Vec3(0, 1, 0))) * (-0.25 * lean * scale);
    for (Move& m : p.joints) {
        m.shift = at + tip.rotate(m.shift - at) + back - Vec3(0, down, 0);
        m.turn = tip * m.turn;
    }
    // the eyes stay on the way ahead
    Move& head = p.joints[static_cast<std::size_t>(head_)];
    const Vec3 neck = head(headAt_ * scale);
    head.turn = Quat::fromAxisAngle(left, -0.8 * lean) * head.turn;
    head.shift = neck - head.turn.rotate(headAt_ * scale);
    for (int s = 0; s < 2; ++s) {
        const Limb& l = limbs_[static_cast<std::size_t>(2 + s)];
        const Move& foot = feet[static_cast<std::size_t>(s)];
        const Vec3 knee = p.joints[static_cast<std::size_t>(l.upper)].turn.rotate(Vec3(1, 0, 0));
        if (hips >= 0) p.joints[static_cast<std::size_t>(l.upper)] = p.joints[static_cast<std::size_t>(hips)];
        aimLimb(p, 2 + s, scale, foot(l.tip * scale), knee);
        // the foot as it was, on the ankle the leg reached
        const Vec3 ankle = p.joints[static_cast<std::size_t>(l.lower)](l.tip * scale), off = ankle - foot(l.tip * scale);
        p.joints[static_cast<std::size_t>(l.end)] = Move{foot.turn, foot.shift + off};
        if (l.toe >= 0) {
            const Move& toe = toes[static_cast<std::size_t>(s)];
            p.joints[static_cast<std::size_t>(l.toe)] = Move{toe.turn, toe.shift + off};
        }
    }
}

void KitBody::reach(Posed& p, int side, const Vec3& point) const {
    const Limb& l = limbs_[static_cast<std::size_t>(side)];
    const int parent = skeleton_.joint(l.upper).parent;
    if (parent < 0) return;
    const Move shoulder = p.joints[static_cast<std::size_t>(parent)];
    p.joints[static_cast<std::size_t>(l.upper)] = shoulder;
    aimLimb(p, side, p.size / fit_, point, shoulder.turn.rotate(Vec3(-1, 0, 0)));   // (the elbow hangs under it)
}

KitBody::Posed KitBody::blend(const Posed& from, const Posed& to, Real k) const {
    if (k >= 1 || from.joints.size() != to.joints.size()) return to;
    if (k <= 0) return from;
    Posed out;
    out.size = from.size + (to.size - from.size) * k;
    out.joints.resize(to.joints.size());
    const Real sa = from.size / fit_, sb = to.size / fit_, so = out.size / fit_;
    for (std::size_t j = 0; j < to.joints.size(); ++j) {
        const int parent = skeleton_.joint(static_cast<int>(j)).parent;
        const Move &a = from.joints[j], &b = to.joints[j];
        const Vec3 pa = a(bindAt_[j] * sa), pb = b(bindAt_[j] * sb);
        Vec3 at;
        if (parent < 0) {
            out.joints[j].turn = Quat::slerp(a.turn, b.turn, k);
            at = pa + (pb - pa) * k;
        } else {
            const std::size_t q = static_cast<std::size_t>(parent);
            const Move &ma = from.joints[q], &mb = to.joints[q], &mo = out.joints[q];
            const Quat ta = ma.turn.conjugate(), tb = mb.turn.conjugate();
            out.joints[j].turn = (mo.turn * Quat::slerp(ta * a.turn, tb * b.turn, k)).normalized();
            const Vec3 ra = ta.rotate(pa - ma(bindAt_[q] * sa)), rb = tb.rotate(pb - mb(bindAt_[q] * sb));
            at = mo(bindAt_[q] * so) + mo.turn.rotate(ra + (rb - ra) * k);
        }
        out.joints[j].shift = at - out.joints[j].turn.rotate(bindAt_[j] * so);
    }
    return out;
}

KitBody::Posed KitBody::moved(Posed p, const Vec3& by) {
    for (Move& m : p.joints) m.shift = m.shift + by;
    return p;
}

Vec3 KitBody::hip(const Posed& posed) const {
    const Real scale = posed.size / fit_;
    return (posed.joints[static_cast<std::size_t>(limbs_[2].upper)](limbs_[2].root * scale) +
            posed.joints[static_cast<std::size_t>(limbs_[3].upper)](limbs_[3].root * scale)) * 0.5;
}

RenderMesh KitBody::mesh(const Posed& posed, Show show, const Vec3& origin) const {
    std::vector<Mat4> world;
    world.reserve(posed.joints.size());
    for (std::size_t j = 0; j < posed.joints.size(); ++j) {
        Transform t;
        t.position = posed.joints[j].shift - origin;
        t.orientation = posed.joints[j].turn;
        t.scale = Vec3(posed.size, posed.size, posed.size);
        world.push_back(t.matrix() * bindWorld_[j]);
    }
    return skinMesh(skins_[static_cast<std::size_t>(show)], skinningMatrices(skeleton_, world));
}

Vec3 KitBody::wrist(const Posed& posed, int side) const {
    const Limb& l = limbs_[static_cast<std::size_t>(side)];
    return posed.joints[static_cast<std::size_t>(l.end)](l.tip * (posed.size / fit_));
}

Vec3 KitBody::grip(const Posed& posed, int side) const {
    const Limb& l = limbs_[static_cast<std::size_t>(side)];
    return posed.joints[static_cast<std::size_t>(l.end)]((l.tip + normalize(l.tip - l.mid) * l.past) * (posed.size / fit_));
}

Vec3 KitBody::sole(const Posed& posed, int side) const {
    const Limb& l = limbs_[static_cast<std::size_t>(2 + side)];
    return posed.joints[static_cast<std::size_t>(l.end)]((l.tip - Vec3(0, l.past, 0)) * (posed.size / fit_));
}

}  // namespace anim
}  // namespace engine
