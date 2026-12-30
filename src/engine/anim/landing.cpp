#include "landing.h"

#include "skinned_mesh.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace engine {
namespace anim {

namespace {

Vec3 placeOf(const std::vector<Mat4>& bones, int joint) { return bones[static_cast<size_t>(joint)].transformPoint(Vec3(0, 0, 0)); }

constexpr int kAlong = 14, kRound = 24;   // places on a roll of skin: along its line, and round it

}  // namespace

BodyShape bodyShape(const RigTable& table, const RoleMap& roles, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    BodyShape out;
    out.limbs = limbRig(table, roles, skeleton, meshes);
    const std::vector<Mat4> bones = skeleton.bindWorld(), skin = skinningMatrices(skeleton, bones);

    // Whose skin a bone's is: its own role's, or that of the one it hangs from (a skirt's bones, a finger's)
    std::vector<int> roleOf(static_cast<size_t>(skeleton.jointCount()), -1);
    for (size_t r = 0; r < roles.joints.size(); ++r)
        if (roles.joints[r] >= 0 && table.roles[r].set == "body") roleOf[static_cast<size_t>(roles.joints[r])] = static_cast<int>(r);
    for (int j = 0; j < skeleton.jointCount(); ++j)
        if (roleOf[static_cast<size_t>(j)] < 0 && skeleton.joint(j).parent >= 0) roleOf[static_cast<size_t>(j)] = roleOf[static_cast<size_t>(skeleton.joint(j).parent)];

    struct Point {
        Vec3 at;
        int role;
    };
    std::vector<Point> points;
    for (const SkinnedMesh& mesh : meshes) {
        const RenderMesh stood = skinMesh(mesh, skin);
        for (size_t v = 0; v < stood.vertices.size(); ++v) {
            const VertexWeights& w = mesh.influences[v];
            const int role = roleOf[w.joints[std::max_element(w.weights, w.weights + 4) - w.weights]];
            if (role >= 0) points.push_back({stood.vertices[v].position, role});
        }
    }
    for (const RigTable::Roll& roll : table.skin) {
        const size_t first = out.skin.size();
        out.skin.resize(first + kAlong * kRound);
        const int from = roles.joint(table, roll.from), to = roll.to.empty() ? -1 : roles.joint(table, roll.to);
        if (from < 0) continue;
        std::vector<char> its(table.roles.size(), 0);
        for (const std::string& role : roll.of)
            if (table.roleIndex(role) >= 0) its[static_cast<size_t>(table.roleIndex(role))] = 1;
        const Vec3 foot = placeOf(bones, from);
        Vec3 top = to >= 0 ? placeOf(bones, to) : foot;
        if (to < 0)
            for (const Point& p : points)
                if (its[static_cast<size_t>(p.role)] != 0) top.y = std::max(top.y, p.at.y);
        const Real length = (top - foot).length();
        if (length <= 0) continue;
        const Vec3 up = (top - foot) / length, side = normalize(cross(up, Vec3(0, 0, 1))), front = cross(side, up);
        std::vector<Real> out_(kAlong * kRound, 0);   // the outermost there so far
        for (const Point& p : points) {
            if (its[static_cast<size_t>(p.role)] == 0) continue;
            const Vec3 d = p.at - foot;
            const Real along = (dot(d, up) / length - roll.begins) / (roll.ends - roll.begins);
            const int a = static_cast<int>(std::floor(along * kAlong));
            if (a < 0 || a >= kAlong) continue;
            const Real x = dot(d, side), z = dot(d, front), far = std::sqrt(x * x + z * z);
            const int r = std::min(static_cast<int>((std::atan2(x, z) / TAU + 0.5) * kRound), kRound - 1);
            const size_t cell = static_cast<size_t>(a * kRound + r);
            if (far <= out_[cell]) continue;
            out_[cell] = far;
            const int joint = roles.joints[static_cast<size_t>(p.role)];
            out.skin[first + cell] = {joint, bones[static_cast<size_t>(joint)].inverse().transformPoint(p.at)};
        }
    }
    return out;
}

void land(const BodyShape& from, const Skeleton& fromSkeleton, const Pose& theirs, const BodyShape& to, const Skeleton& skeleton, Pose& pose) {
    if (from.limbs.limbs.size() != to.limbs.limbs.size() || from.limbs.leg <= 0 || to.limbs.leg <= 0 || to.limbs.hips < 0) return;
    const size_t limbs = to.limbs.limbs.size();
    const Real size = to.limbs.leg / from.limbs.leg;
    const std::vector<Mat4> their = worldJointMatrices(fromSkeleton, theirs);
    std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);

    // The feet. The hips go by the one nearer the floor; when both are as near, by both, so that a step has no jolt in it.
    constexpr Real kNear = 0.03, kStretched = 0.998;   // (of the leg)
    Real nearest = 1e9;
    for (size_t l = 0; l < limbs; ++l)
        if (to.limbs.limbs[l].leg) nearest = std::min(nearest, soleHeight(from.limbs.limbs[l], their) * size);
    Real shift = 0, whole = 0;
    std::vector<Real> lacks(limbs, 0);
    for (size_t l = 0; l < limbs; ++l) {
        const Limb& limb = to.limbs.limbs[l];
        if (!limb.leg) continue;
        const Real want = soleHeight(from.limbs.limbs[l], their) * size, share = std::exp(-(want - nearest) / (kNear * to.limbs.leg));
        lacks[l] = want - soleHeight(limb, bones);
        shift += lacks[l] * share;
        whole += share;
    }
    if (whole > 0) shift /= whole;
    for (size_t l = 0; l < limbs; ++l) {
        const Limb& limb = to.limbs.limbs[l];
        if (!limb.leg) continue;
        const Vec3 hip = placeOf(bones, limb.upper), knee = placeOf(bones, limb.lower), ankle = placeOf(bones, limb.end);
        const Real reach = std::max(kStretched * ((knee - hip).length() + (ankle - knee).length()), (ankle - hip).length());
        const Real aside = Vec3(ankle.x - hip.x, 0, ankle.z - hip.z).lengthSquared();
        shift = std::min(shift, ankle.y + lacks[l] + std::sqrt(std::max(reach * reach - aside, Real(0))) - hip.y);
    }
    const int over = skeleton.joint(to.limbs.hips).parent;
    const Quat above = over < 0 ? Quat() : jointTurns(skeleton, pose)[static_cast<size_t>(over)];
    Vec3& hips = pose.locals[static_cast<size_t>(to.limbs.hips)].position;
    hips = hips + above.inverse().rotate(Vec3(0, shift, 0));
    for (size_t l = 0; l < limbs; ++l)
        if (to.limbs.limbs[l].leg)
            bringEnd(to.limbs, to.limbs.limbs[l], skeleton, placeOf(bones, to.limbs.limbs[l].end) + Vec3(0, lacks[l], 0), pose);

    // The hands. The nearer a palm is to the body the more it goes by the body, and the less by the arm's own turns.
    constexpr Real kTouches = 0.07, kFree = 0.25, kRoundIt = 0.045;   // (of their leg)
    bones = worldJointMatrices(skeleton, pose);
    for (size_t l = 0; l < limbs; ++l) {
        const Limb& limb = to.limbs.limbs[l];
        if (limb.leg) continue;
        const Vec3 palm = from.limbs.limbs[l].palm.in(their);
        std::vector<Vec3> off, there;
        Real close = 1e9;
        for (size_t n = 0; n < from.skin.size() && n < to.skin.size(); ++n) {
            if (from.skin[n].joint < 0 || to.skin[n].joint < 0) continue;
            off.push_back(palm - from.skin[n].in(their));
            there.push_back(to.skin[n].in(bones));
            close = std::min(close, off.back().length());
        }
        const Real by = 1 - smoothstep(kTouches * from.limbs.leg, kFree * from.limbs.leg, close);
        if (off.empty() || by <= 0) continue;
        Vec3 sum;
        Real all = 0;
        const Real round = kRoundIt * from.limbs.leg;
        for (size_t n = 0; n < off.size(); ++n) {
            const Real w = std::exp((close * close - off[n].lengthSquared()) / (2 * round * round));
            sum = sum + (there[n] + off[n] * size) * w;
            all += w;
        }
        bringEnd(to.limbs, limb, skeleton, placeOf(bones, limb.end) + (sum / all - limb.palm.in(bones)) * by, pose);
    }
}

Real widestStride(const LimbRig& rig, const Skeleton& skeleton, const Clip& clip) {
    constexpr Real kEvery = 1.0 / 30;   // (s)
    Real widest = 0;
    for (Real t = 0; t <= clip.duration; t += kEvery) {
        const std::vector<Mat4> bones = worldJointMatrices(skeleton, sampleClip(skeleton, clip, t, false));
        std::vector<Vec3> thighs;
        for (const Limb& limb : rig.limbs)
            if (limb.leg) thighs.push_back(placeOf(bones, limb.lower) - placeOf(bones, limb.upper));
        if (thighs.size() == 2) widest = std::max(widest, std::atan2(cross(thighs[0], thighs[1]).length(), dot(thighs[0], thighs[1])));
    }
    return widest;
}

void shortenStride(const LimbRig& rig, const Skeleton& skeleton, Real by, Pose& pose) {
    if (rig.hips < 0) return;
    const std::vector<Mat4> rest = skeleton.bindWorld(), was = worldJointMatrices(skeleton, pose);
    const size_t hips = static_cast<size_t>(rig.hips);
    const Quat turned = jointTurns(skeleton, pose)[hips] * rig.rest[hips].inverse();
    for (const Limb& limb : rig.limbs) {
        if (!limb.leg) continue;
        const size_t j = static_cast<size_t>(limb.upper);
        pose.locals[j].orientation = Quat::slerp(skeleton.joint(limb.upper).bindLocal.orientation, pose.locals[j].orientation, by);
        // (the thigh alone is not enough: the shin still reaches as far back, and setting the foot down swings the thigh out again)
        const Vec3 under = turned.rotate(placeOf(rest, limb.end) - placeOf(rest, limb.upper));
        const Vec3 out = placeOf(was, limb.end) - placeOf(was, limb.upper) - under;
        const std::vector<Mat4> now = worldJointMatrices(skeleton, pose);
        Vec3 ankle = placeOf(now, limb.upper) + under + out * by;
        ankle.y = placeOf(now, limb.end).y;
        bringEnd(rig, limb, skeleton, ankle, pose);
    }
}

}  // namespace anim
}  // namespace engine
