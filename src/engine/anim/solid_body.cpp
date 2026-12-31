#include "solid_body.h"

#include "skinned_mesh.h"

#include <algorithm>
#include <cmath>

namespace engine {
namespace anim {

int SolidBody::find(const std::string& role) const {
    for (size_t p = 0; p < pieces.size(); ++p)
        if (pieces[p].role == role) return static_cast<int>(p);
    return -1;
}

SolidBody solidBody(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes,
                    const LimbRig& limbs, Real tall, const std::vector<char>& without) {
    constexpr size_t kLeast = 4;   // (points: fewer make no solid)
    const std::vector<Mat4> bones = skeleton.bindWorld();
    const std::vector<Quat> turns = jointTurns(skeleton, Pose::bind(skeleton));
    const std::vector<SkinPoint> skin = restSkin(skeleton, meshes, without), all = restSkin(skeleton, meshes);
    const size_t rules = table.pieces.size(), joints = static_cast<size_t>(skeleton.jointCount());

    // Which piece each joint is of. One with no skin of its own is no piece: its joint goes with the one above.
    std::vector<int> jointOf(rules, -1), of;
    for (size_t r = 0; r < rules; ++r) jointOf[r] = roles.joint(table, table.pieces[r].joint);
    const auto sort = [&] {
        of.assign(joints, -1);
        for (size_t j = 0; j < joints; ++j) {
            const int parent = skeleton.joint(static_cast<int>(j)).parent;
            if (parent >= 0) of[j] = of[static_cast<size_t>(parent)];
            for (size_t r = 0; r < rules; ++r)
                if (jointOf[r] == static_cast<int>(j)) of[j] = static_cast<int>(r);
        }
    };
    sort();
    std::vector<size_t> points(rules, 0);
    for (const SkinPoint& p : skin)
        if (of[static_cast<size_t>(p.joint)] >= 0) ++points[static_cast<size_t>(of[static_cast<size_t>(p.joint)])];
    for (size_t r = 0; r < rules; ++r)
        if (points[r] < kLeast) jointOf[r] = -1;
    sort();

    SolidBody out;
    out.tall = tall;
    out.weight = table.build * tall * tall;
    out.muscles = table.muscles;
    std::vector<int> made(rules, -1);   // which piece came of each rule
    for (size_t r = 0; r < rules; ++r) {
        const RigTable::Piece& rule = table.pieces[r];
        if (jointOf[r] < 0) {
            // Its weight goes to the nearest piece above, by the table of joints
            int role = table.roleIndex(rule.joint), above = -1;
            while (role >= 0 && above < 0) {
                role = table.roles[static_cast<size_t>(role)].parent;
                for (size_t k = 0; k < r && role >= 0; ++k)
                    if (made[k] >= 0 && table.pieces[k].joint == table.roles[static_cast<size_t>(role)].name) above = made[k];
            }
            if (above >= 0) out.pieces[static_cast<size_t>(above)].share += rule.weight;
            continue;
        }
        SolidPiece piece;
        piece.role = rule.joint;
        piece.joint = jointOf[r];
        const int parent = skeleton.joint(piece.joint).parent;
        const int from = parent < 0 ? -1 : of[static_cast<size_t>(parent)];
        piece.parent = from < 0 ? -1 : made[static_cast<size_t>(from)];
        if (piece.parent < 0 && !out.pieces.empty()) continue;   // (it hangs from nothing solid)
        piece.share = rule.weight;
        piece.bare = rule.bare;
        piece.stiff = rule.stiff;
        piece.strong = rule.strong;
        piece.ahead = rule.ahead * DEG_TO_RAD;
        piece.aside = rule.aside * DEG_TO_RAD;
        piece.round = rule.round * DEG_TO_RAD;
        made[r] = static_cast<int>(out.pieces.size());
        out.pieces.push_back(std::move(piece));
    }
    // A bare piece has the roots of its hair too, which nothing lies on: they are what it rests on
    const auto give = [&](const std::vector<SkinPoint>& points_, bool bare) {
        for (const SkinPoint& p : points_) {
            const int rule = of[static_cast<size_t>(p.joint)];
            if (rule < 0 || made[static_cast<size_t>(rule)] < 0 || marked(without, p.joint)) continue;
            SolidPiece& piece = out.pieces[static_cast<size_t>(made[static_cast<size_t>(rule)])];
            if (piece.bare == bare) piece.skin.push_back(p.at);
        }
    };
    give(skin, false);
    give(all, true);

    // Which way each points: at the first piece that hangs from it, or else down the middle of its own skin
    const auto placeOf = [&](const SolidPiece& p) { return bones[static_cast<size_t>(p.joint)].transformPoint(Vec3(0, 0, 0)); };
    std::vector<Vec3> along(out.pieces.size());
    for (size_t p = 0; p < out.pieces.size(); ++p) {
        for (size_t c = p + 1; c < out.pieces.size() && along[p].lengthSquared() <= 0; ++c)
            if (out.pieces[c].parent == static_cast<int>(p)) along[p] = placeOf(out.pieces[c]) - placeOf(out.pieces[p]);
        if (along[p].lengthSquared() > 0) continue;
        for (const Vec3& s : out.pieces[p].skin) along[p] = along[p] + (s - placeOf(out.pieces[p])) / static_cast<Real>(out.pieces[p].skin.size());
    }
    for (size_t p = 0; p < out.pieces.size(); ++p) {
        SolidPiece& piece = out.pieces[p];
        const size_t joint = static_cast<size_t>(piece.joint);
        const Mat4 toJoint = bones[joint].inverse();
        for (Vec3& s : piece.skin) s = toJoint.transformPoint(s);
        if (piece.parent < 0) continue;
        Quat own, middle;   // (both in the body's own space, as modelled)
        const std::vector<Limb>::const_iterator limb =
            std::find_if(limbs.limbs.begin(), limbs.limbs.end(), [&](const Limb& l) { return l.lower == piece.joint; });
        if (limb != limbs.limbs.end()) {
            // An elbow or a knee: from straight, which is the way of the upper half
            const Real half = (limb->least + limb->most) / 2;
            own = hingedFrame(along[p], limb->hinge);
            middle = hingedFrame(Quat::fromAxisAngle(limb->hinge, half).rotate(along[static_cast<size_t>(piece.parent)]), limb->hinge);
            piece.ahead = (limb->most - limb->least) / 2;
        } else {
            const RigTable::Piece& rule = table.pieces[static_cast<size_t>(of[joint])];
            const Vec3 goes = normalize(rule.middle.lengthSquared() > 0 ? rule.middle : along[p]);
            // Ahead is about the body's own left where it points up, down or ahead; about upright where it points sideways
            middle = hingedFrame(goes,std::abs(goes.x) > std::abs(goes.y) && std::abs(goes.x) > std::abs(goes.z) ? Vec3(0, 1, 0) : Vec3(1, 0, 0));
            own = Quat::between(goes, along[p]) * middle;
        }
        piece.own = (turns[joint].inverse() * own).normalized();
        piece.middle = (turns[static_cast<size_t>(out.pieces[static_cast<size_t>(piece.parent)].joint)].inverse() * middle).normalized();
    }
    return out;
}

JointBend jointBend(const SolidPiece& piece, const Quat& parent, const Quat& own) {
    // First round about x, then the swing, which has no x of its own
    Quat q = ((parent * piece.middle).inverse() * (own * piece.own)).normalized();
    if (q.w < 0) q = Quat(-q.x, -q.y, -q.z, -q.w);
    const Quat round = Quat(q.x, 0, 0, q.w).normalized(), swing = q * round.inverse();
    return {2 * std::atan2(swing.z, swing.w), 2 * std::atan2(swing.y, swing.w), 2 * std::atan2(round.x, round.w)};
}

Real pastLimit(const SolidPiece& piece, const JointBend& bend) {
    return std::max({std::abs(bend.ahead) - piece.ahead, std::abs(bend.aside) - piece.aside, std::abs(bend.round) - piece.round});
}

namespace {

// The swing jointBend took apart into these two (the tangents of half of each)
Quat swung(Real ahead, Real aside) { return Quat(0, std::tan(aside / 2), std::tan(ahead / 2), 1).normalized(); }

}  // namespace

Quat withinRange(const SolidPiece& piece, const Quat& parent, const Quat& own) {
    const JointBend bend = jointBend(piece, parent, own);
    if (pastLimit(piece, bend) <= 0) return own;
    const Quat swing = swung(std::clamp(bend.ahead, -piece.ahead, piece.ahead), std::clamp(bend.aside, -piece.aside, piece.aside));
    const Quat round = Quat::fromAxisAngle(Vec3(1, 0, 0), std::clamp(bend.round, -piece.round, piece.round));
    return (parent * piece.middle * swing * round * piece.own.inverse()).normalized();
}

SolidPiece reaching(SolidPiece piece, const Quat& parent, const Quat& own) {
    const JointBend bend = jointBend(piece, parent, own);
    if (pastLimit(piece, bend) <= 0) return piece;
    // From its limit on the one side to the bend on the other. Returns how far the middle of that is from the middle it had.
    const auto grow = [](Real& half, Real is) {
        const Real more = std::max(std::abs(is) - half, Real(0)) / 2;
        half += more;
        return is < 0 ? -more : more;
    };
    const Real ahead = grow(piece.ahead, bend.ahead), aside = grow(piece.aside, bend.aside), round = grow(piece.round, bend.round);
    piece.middle = (piece.middle * swung(ahead, aside)).normalized();
    piece.own = (piece.own * Quat::fromAxisAngle(Vec3(1, 0, 0), -round)).normalized();
    // Turns do not add up, so what is still past, of a large one, is let go both ways
    const JointBend left = jointBend(piece, parent, own);
    piece.ahead = std::max(piece.ahead, std::abs(left.ahead));
    piece.aside = std::max(piece.aside, std::abs(left.aside));
    piece.round = std::max(piece.round, std::abs(left.round));
    return piece;
}

}  // namespace anim
}  // namespace engine
