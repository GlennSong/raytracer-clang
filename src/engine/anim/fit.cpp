#include "fit.h"

#include <algorithm>

namespace engine {
namespace anim {

namespace {

Vec3 placeOf(const Mat4& joint) { return joint.transformPoint(Vec3(0, 0, 0)); }

// How far it is along the roles of `chain`, joint to joint; 0 when it lacks one
Real lengthOf(const RigTable& table, const std::vector<std::string>& chain, const std::vector<Mat4>& rest, const RoleMap& roles) {
    Real length = 0;
    for (size_t i = 0; i < chain.size(); ++i) {
        const int joint = roles.joint(table, chain[i]);
        if (joint < 0) return 0;
        if (i > 0) length += (placeOf(rest[static_cast<size_t>(joint)]) - placeOf(rest[static_cast<size_t>(roles.joint(table, chain[i - 1]))])).length();
    }
    return length;
}

}  // namespace

Fit fitBetween(const RigTable& table, const Skeleton& from, const RoleMap& fromRoles, const Skeleton& to, const RoleMap& toRoles) {
    Fit fit;
    if (!table.valid() || !fromRoles.ok() || !toRoles.ok()) return fit;
    const size_t roles = table.roles.size();
    const std::vector<Mat4> fromRest = from.bindWorld(), toRest = to.bindWorld();
    const std::vector<Quat> fromTurns = jointTurns(from, Pose::bind(from)), toTurns = jointTurns(to, Pose::bind(to));
    const bool same = from.standard != 0 && from.standard == to.standard;   // (their rest poses are one and the same)

    // Whose turn each role takes: its own on the other body, or that of a bone in between that the new body lacks
    std::vector<int> turnsAs(roles);
    std::vector<int> under(roles, 0);   // how many ways lead from it to something the new body has
    for (size_t r = roles; r-- > 0;) {
        turnsAs[r] = static_cast<int>(r);
        const int parent = table.roles[r].parent;
        if (parent >= 0 && (toRoles.joints[r] >= 0 || under[r] > 0)) under[static_cast<size_t>(parent)]++;
    }
    for (size_t r = 0; r < roles; ++r) {
        if (toRoles.joints[r] >= 0 || under[r] == 0 || fromRoles.joints[r] < 0) continue;
        // (only the one way up from what it hangs from: a chest does not turn as one of two shoulders)
        int above = table.roles[r].parent;
        while (above >= 0 && under[static_cast<size_t>(above)] == 1 && toRoles.joints[static_cast<size_t>(above)] < 0)
            above = table.roles[static_cast<size_t>(above)].parent;
        if (above >= 0 && under[static_cast<size_t>(above)] == 1) turnsAs[static_cast<size_t>(above)] = static_cast<int>(r);
    }

    fit.bones.resize(static_cast<size_t>(to.jointCount()));
    std::vector<Quat> lined(roles);      // how far each role's bone is turned to point as the other body's does
    for (size_t r = 0; r < roles; ++r) {
        const RigTable::Role& role = table.roles[r];
        if (role.parent >= 0) lined[r] = lined[static_cast<size_t>(role.parent)];
        const int joint = toRoles.joints[r];
        if (joint < 0) continue;
        Fit::Bone& bone = fit.bones[static_cast<size_t>(joint)];

        const std::map<std::string, std::string>::const_iterator next = table.lineUp.find(role.name);
        if (next != table.lineUp.end() && !same) {
            const int fromJoint = fromRoles.joints[r], fromNext = fromRoles.joint(table, next->second), toNext = toRoles.joint(table, next->second);
            if (fromJoint >= 0 && fromNext >= 0 && toNext >= 0)
                lined[r] = Quat::between(placeOf(toRest[static_cast<size_t>(toNext)]) - placeOf(toRest[static_cast<size_t>(joint)]),
                                         placeOf(fromRest[static_cast<size_t>(fromNext)]) - placeOf(fromRest[static_cast<size_t>(fromJoint)]));
        }
        bone.turnsWith = fromRoles.joints[static_cast<size_t>(turnsAs[r])];
        if (bone.turnsWith >= 0)
            bone.rest = (fromTurns[static_cast<size_t>(bone.turnsWith)].inverse() * lined[r] * toTurns[static_cast<size_t>(joint)]).normalized();

        const std::map<std::string, std::vector<std::string>>::const_iterator size = table.sizes.find(role.set);
        if (size == table.sizes.end() || fromRoles.joints[r] < 0) continue;
        const Real theirs = lengthOf(table, size->second, fromRest, fromRoles), its = lengthOf(table, size->second, toRest, toRoles);
        if (theirs <= 0 || its <= 0) continue;
        bone.slidesWith = fromRoles.joints[r];
        bone.size = its / theirs;
    }
    return fit;
}

Pose fitPose(const Fit& fit, const Skeleton& from, const Pose& pose, const Skeleton& to, const Pose& base) {
    const std::vector<Quat> theirs = jointTurns(from, pose);
    std::vector<Quat> turns(static_cast<size_t>(to.jointCount()));
    Pose out = base;
    for (int j = 0; j < to.jointCount(); ++j) {   // (what a bone hangs from is settled before it)
        const size_t at = static_cast<size_t>(j);
        const Fit::Bone& bone = fit.bones[at];
        const int parent = to.joint(j).parent;
        const Quat above = parent < 0 ? Quat() : turns[static_cast<size_t>(parent)];
        Transform& local = out.locals[at];
        if (bone.turnsWith >= 0) local.orientation = (above.inverse() * theirs[static_cast<size_t>(bone.turnsWith)] * bone.rest).normalized();
        turns[at] = above * local.orientation;
        if (bone.slidesWith < 0) continue;
        const Joint& other = from.joint(bone.slidesWith);
        const Vec3 slid = pose.locals[static_cast<size_t>(bone.slidesWith)].position - other.bindLocal.position;
        const Quat over = other.parent < 0 ? Quat() : theirs[static_cast<size_t>(other.parent)];
        local.position = to.joint(j).bindLocal.position + above.inverse().rotate(over.rotate(slid)) * bone.size;
    }
    return out;
}

Clip fitClip(const Fit& fit, const Skeleton& from, const Clip& clip, const Skeleton& to, const Pose& base) {
    Clip out;
    if (!fit.valid() || !clip.valid()) return out;
    out.name = clip.name;
    out.start = clip.start;
    out.duration = clip.duration;
    out.hold = clip.hold;
    std::vector<Real> times;
    for (const ClipChannel& c : clip.channels) {
        times.insert(times.end(), c.tT.begin(), c.tT.end());
        times.insert(times.end(), c.tR.begin(), c.tR.end());
    }
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());

    for (int j = 0; j < to.jointCount(); ++j) {
        const Fit::Bone& bone = fit.bones[static_cast<size_t>(j)];
        const Transform& still = base.locals[static_cast<size_t>(j)];
        ClipChannel c;
        c.joint = j;
        if (bone.turnsWith >= 0) c.tR = times;
        else {
            c.tR = {clip.start};
            c.R = {still.orientation};
        }
        if (bone.slidesWith >= 0) c.tT = times;
        else {
            c.tT = {clip.start};
            c.T = {still.position};
        }
        out.channels.push_back(std::move(c));
    }
    for (const Real t : times) {
        const Pose pose = fitPose(fit, from, sampleClip(from, clip, t - clip.start, false), to, base);
        for (ClipChannel& c : out.channels) {
            const Fit::Bone& bone = fit.bones[static_cast<size_t>(c.joint)];
            const Transform& local = pose.locals[static_cast<size_t>(c.joint)];
            if (bone.turnsWith >= 0) c.R.push_back(local.orientation);
            if (bone.slidesWith >= 0) c.T.push_back(local.position);
        }
    }
    return out;
}

}  // namespace anim
}  // namespace engine
