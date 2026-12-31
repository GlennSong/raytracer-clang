#include "loose.h"

#include "../../log.h"
#include "skinned_mesh.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace engine {
namespace anim {

namespace {

// The skin a round net lies on, as modelled
std::vector<SoftNet::Under> skinUnder(const SoftNet& net, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    const std::vector<Mat4> bones = skeleton.bindWorld(), skin = skinningMatrices(skeleton, bones);
    std::vector<char> its(static_cast<size_t>(skeleton.jointCount()), 0);
    for (const SoftNet::Strand& s : net.strands)
        for (const int j : s.joints) its[static_cast<size_t>(j)] = 1;
    // Its patches, two to a square, from the top to the tip. What lies past the first and the last joint is theirs.
    const std::vector<Vec3> knots = netKnots(net, bones);
    const size_t strands = net.strands.size(), down = knots.size() / strands, rows = net.strands.front().joints.size();
    struct Patch {
        size_t knot[3];
    };
    std::vector<Patch> patches;
    for (size_t s = 0; s < strands; ++s)
        for (size_t k = 0; k + 1 < down; ++k) {
            const size_t a = s * down + k, b = (s + 1) % strands * down + k;
            patches.push_back({{a, a + 1, b + 1}});
            patches.push_back({{a, b + 1, b}});
        }
    // Half the way from one strand to the next: skin further in than that, between her legs, lies on nothing
    const Real within = (knots[down + 1] - knots[1]).length() / 2;
    Vec3 low = knots.front(), high = knots.front();   // (nothing outside this is under it)
    for (const Vec3& k : knots) {
        low = Vec3(std::min(low.x, k.x), std::min(low.y, k.y), std::min(low.z, k.z));
        high = Vec3(std::max(high.x, k.x), std::max(high.y, k.y), std::max(high.z, k.z));
    }
    std::vector<SoftNet::Under> out;
    for (const SkinnedMesh& mesh : meshes) {
        const RenderMesh stood = skinMesh(mesh, skin);
        for (size_t v = 0; v < stood.vertices.size(); ++v) {
            const VertexWeights& w = mesh.influences[v];
            bool body = true;
            for (int k = 0; k < 4; ++k) body = body && (w.weights[k] <= 0 || its[w.joints[k]] == 0);
            if (!body) continue;
            const Vec3 p(stood.vertices[v].position), faces = normalize(Vec3(stood.vertices[v].normal));
            if (p.x < low.x - within || p.y < low.y - within || p.z < low.z - within || p.x > high.x + within || p.y > high.y + within || p.z > high.z + within) continue;
            const Patch* over = nullptr;
            Real nearest = within;
            for (const Patch& patch : patches) {
                Real t = 0;
                if (!rayTriangle(p, faces, knots[patch.knot[0]], knots[patch.knot[1]], knots[patch.knot[2]], t) || t < 0 || t > nearest) continue;
                nearest = t;
                over = &patch;
            }
            if (over == nullptr) continue;
            SoftNet::Under under;
            const Vec3 hit = p + faces * nearest;
            Real all = 0;
            for (int c = 0; c < 3; ++c) {
                const size_t knot = over->knot[c];
                const Real share = cross(knots[over->knot[(c + 1) % 3]] - hit, knots[over->knot[(c + 2) % 3]] - hit).length();
                const size_t row = std::min(std::max<size_t>(knot % down, 1) - 1, rows - 1);
                under.over[c] = {static_cast<int>(knot / down), static_cast<int>(row), share};
                all += share;
            }
            for (SoftNet::Under::Corner& c : under.over) {
                c.share /= all;
                under.off += dot(placeOf(bones, net.strands[static_cast<size_t>(c.strand)].joints[static_cast<size_t>(c.row)]) - p, faces) * c.share;
            }
            for (int k = 0; k < 4; ++k) {
                if (w.weights[k] <= 0) continue;
                const Mat4 toJoint = bones[w.joints[k]].inverse();
                under.pulls.push_back({static_cast<int>(w.joints[k]), w.weights[k], toJoint.transformPoint(p), toJoint.transformDirection(faces)});
            }
            out.push_back(std::move(under));
        }
    }
    return out;
}

// The skin at rest that goes with `joint` most, in its space
std::vector<Vec3> skinOf(int joint, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    const std::vector<Mat4> bones = skeleton.bindWorld(), skin = skinningMatrices(skeleton, bones);
    const Mat4 toJoint = bones[static_cast<size_t>(joint)].inverse();
    std::vector<Vec3> points;
    const auto ours = [&](const VertexWeights& w) { return heaviest(w) == joint; };
    for (const SkinnedMesh& mesh : meshes) {
        if (std::none_of(mesh.influences.begin(), mesh.influences.end(), ours)) continue;
        const RenderMesh stood = skinMesh(mesh, skin);
        for (size_t v = 0; v < stood.vertices.size(); ++v)
            if (ours(mesh.influences[v])) points.push_back(toJoint.transformPoint(Vec3(stood.vertices[v].position)));
    }
    return points;
}

// From `joint` to the far end of its own skin at rest, in its space; nothing when it has none
Vec3 skinTip(int joint, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    const std::vector<Vec3> points = skinOf(joint, skeleton, meshes);
    Real longest = 0;
    for (const Vec3& p : points) longest = std::max(longest, p.length());
    if (longest <= 0) return Vec3(0, 0, 0);
    constexpr Real kTip = 0.93;   // (of its length: the points past this are its tip)
    Vec3 tip;
    for (const Vec3& p : points)
        if (p.length() >= kTip * longest) tip = tip + p;
    return normalize(tip) * longest;
}

}  // namespace

HangingBone hangingBone(const HangRule& rule, int joint, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    HangingBone out;
    out.joint = joint;
    const Vec3 tip = skinTip(joint, skeleton, meshes);
    out.length = tip.length();
    if (out.length <= 0) return out;
    out.along = tip / out.length;
    const Vec3 away = skeleton.bindWorld()[static_cast<size_t>(joint)].inverse().transformDirection(rule.away);
    out.away = normalize(away - out.along * dot(away, out.along));
    out.behind = rule.behind * DEG_TO_RAD;
    out.lift = rule.lift * DEG_TO_RAD;
    out.side = rule.side * DEG_TO_RAD;
    out.damping = rule.damping;
    return out;
}

SoftNet softNet(const SoftRule& rule, const std::vector<int>& joints, const Skeleton& skeleton, const std::vector<SkinnedMesh>& meshes) {
    SoftNet net;
    net.rule = rule;
    net.round = !rule.rows.empty();
    const auto ours = [&](int j) { return std::find(joints.begin(), joints.end(), j) != joints.end(); };
    if (!net.round) {
        for (const int root : joints) {
            if (ours(skeleton.joint(root).parent)) continue;
            SoftNet::Strand strand;
            for (int j = root; j >= 0;) {
                strand.joints.push_back(j);
                int next = -1;
                for (const int k : joints)
                    if (skeleton.joint(k).parent == j) next = k;
                j = next;
            }
            strand.tip = skinTip(strand.joints.back(), skeleton, meshes);
            if (strand.tip.length() > 0) net.strands.push_back(strand);
            else LOG_WARN << "[characters] the strand of '" << skeleton.joint(root).name << "' ends in a bone with no skin: it does not move";
        }
        return net;
    }
    for (const std::string& row : rule.rows) {
        std::vector<std::pair<int, int>> numbered;
        for (const int j : joints) {
            const size_t at = skeleton.joint(j).name.find(row);
            if (at != std::string::npos) numbered.emplace_back(std::atoi(skeleton.joint(j).name.c_str() + at + row.size()), j);
        }
        std::sort(numbered.begin(), numbered.end());
        if (net.strands.empty()) net.strands.resize(numbered.size());
        if (numbered.size() < 3 || numbered.size() != net.strands.size()) {
            LOG_WARN << "[characters] the row of '" << row << "' has " << numbered.size() << " bones, not as many as the first: the net does not move";
            net.strands.clear();
            return net;
        }
        for (size_t s = 0; s < numbered.size(); ++s) net.strands[s].joints.push_back(numbered[s].second);
    }
    const std::vector<Mat4> bones = skeleton.bindWorld();
    for (SoftNet::Strand& strand : net.strands) {
        // It goes on past both ends as it comes to them
        constexpr Real kPast = 0.6;   // (of the way between two rows)
        const std::vector<int>& j = strand.joints;
        const Vec3 first = placeOf(bones, j.front()), last = placeOf(bones, j.back());
        const Vec3 above = j.size() > 1 ? first - placeOf(bones, j[1]) : Vec3(0, 0, 0), below = j.size() > 1 ? last - placeOf(bones, j[j.size() - 2]) : Vec3(0, 0, 0);
        strand.top = bones[static_cast<size_t>(j.front())].inverse().transformPoint(first + above);
        strand.tip = bones[static_cast<size_t>(j.back())].inverse().transformPoint(last + below * kPast);
    }
    net.skin = skinUnder(net, skeleton, meshes);
    return net;
}

void clearSkin(const SoftNet& net, const Skeleton& skeleton, Pose& pose) {
    if (net.skin.empty()) return;
    const std::vector<Mat4> bones = worldJointMatrices(skeleton, pose);
    const size_t rows = net.strands.front().joints.size();
    std::vector<Vec3> at;
    for (const SoftNet::Strand& s : net.strands)
        for (const int j : s.joints) at.push_back(placeOf(bones, j));
    std::vector<char> moved(at.size(), 0);
    struct Now {
        Vec3 at, faces;
    };
    std::vector<Now> skin;
    for (const SoftNet::Under& u : net.skin) {
        Now now;
        for (const SoftNet::Under::Pull& p : u.pulls) {
            const Mat4& bone = bones[static_cast<size_t>(p.joint)];
            now.at = now.at + bone.transformPoint(p.at) * p.share;
            now.faces = now.faces + bone.transformDirection(p.out) * p.share;
        }
        now.faces = normalize(now.faces);
        skin.push_back(now);
    }
    constexpr Real kIn = 1e-4;     // (the file's metres: closer than this it is there)
    constexpr int kSweeps = 8;     // (what lifts one patch lifts those beside it: after these there is little left)
    std::vector<Vec3> lifts(at.size());
    std::vector<Real> asked(at.size());
    for (int sweep = 0; sweep < kSweeps; ++sweep) {
        // Each joint goes by the mean of what all the skin under its patches asks of it: one after the other, they add up
        bool any = false;
        std::fill(lifts.begin(), lifts.end(), Vec3(0, 0, 0));
        std::fill(asked.begin(), asked.end(), Real(0));
        for (size_t i = 0; i < skin.size(); ++i) {
            const SoftNet::Under& u = net.skin[i];
            Real in = u.off, squares = 0;
            for (const SoftNet::Under::Corner& c : u.over) {
                in -= dot(at[static_cast<size_t>(c.strand) * rows + static_cast<size_t>(c.row)] - skin[i].at, skin[i].faces) * c.share;
                squares += c.share * c.share;
            }
            if (in <= kIn) continue;
            any = true;
            for (const SoftNet::Under::Corner& c : u.over) {
                const size_t k = static_cast<size_t>(c.strand) * rows + static_cast<size_t>(c.row);
                lifts[k] = lifts[k] + skin[i].faces * (in * std::min(c.share / squares, Real(1)) * c.share);
                asked[k] += c.share;
                moved[k] = 1;
            }
        }
        if (!any) break;
        for (size_t k = 0; k < at.size(); ++k)
            if (asked[k] > 0) at[k] = at[k] + lifts[k] / asked[k];
    }
    for (size_t k = 0; k < at.size(); ++k) {
        if (!moved[k]) continue;
        const int j = net.strands[k / rows].joints[k % rows], over = skeleton.joint(j).parent;
        pose.locals[static_cast<size_t>(j)].position = over < 0 ? at[k] : bones[static_cast<size_t>(over)].inverse().transformPoint(at[k]);
    }
}

void tighten(const SoftNet& net, const Skeleton& skeleton, Pose& pose) {
    if (!net.round || net.rule.sinks < 0) return;
    const size_t n = net.strands.size();
    // Down each strand: a thigh that comes up carries the rows on it past those that stay with the hips
    for (const SoftNet::Strand& strand : net.strands)
        for (size_t k = 1; k < strand.joints.size(); ++k) {
            const int above = strand.joints[k - 1], j = strand.joints[k];
            if (skeleton.joint(j).parent != skeleton.joint(above).parent) continue;
            const Transform &madeAbove = skeleton.joint(above).bindLocal, &made = skeleton.joint(j).bindLocal;
            const Transform& over = pose.locals[static_cast<size_t>(above)];
            Transform& its = pose.locals[static_cast<size_t>(j)];
            const Vec3 down = made.position - madeAbove.position;
            const auto turned = [&](const Transform& now, const Transform& was) { return (now.orientation * was.orientation.inverse()).rotate(down); };
            const Vec3 way = normalize(turned(over, madeAbove) + turned(its, made));   // (halfway between how the two are turned)
            constexpr Real kCrumpled = 0.6;   // (of its length: as short as a piece of it gets)
            const Real shy = kCrumpled * down.length() - dot(its.position - over.position, way);
            if (shy > 0) its.position = its.position + way * shy;
        }
    for (size_t row = 0; row < net.strands.front().joints.size(); ++row) {
        std::vector<Vec3> made, now;   // in the space of what they all hang from
        const int over = skeleton.joint(net.strands.front().joints[row]).parent;
        for (const SoftNet::Strand& strand : net.strands) {
            const int j = strand.joints[row];
            if (skeleton.joint(j).parent != over) break;
            made.push_back(skeleton.joint(j).bindLocal.position);
            now.push_back(pose.locals[static_cast<size_t>(j)].position);
        }
        if (now.size() != n) continue;
        // How far in the one at `i` lies from the line between those beside it, and which way out is
        const auto in = [&](const std::vector<Vec3>& ring, const Vec3& round, size_t i, Vec3& out) {
            const Vec3 a = ring[(i + n - 1) % n], line = ring[(i + 1) % n] - a;
            out = normalize(cross(line, round));
            return dot(a - ring[i], out);
        };
        // What the row goes round, so that `out` is out whichever way it is numbered
        const auto axis = [&](const std::vector<Vec3>& ring) {
            Vec3 sum;
            for (size_t i = 0; i < n; ++i) sum = sum + cross(ring[i] - ring[0], ring[(i + 1) % n] - ring[0]);
            return normalize(sum);
        };
        const Vec3 madeRound = axis(made), round = axis(now);
        Vec3 out;
        std::vector<Real> had;
        for (size_t i = 0; i < n; ++i) had.push_back(std::max(in(made, madeRound, i, out), Real(0)));
        constexpr int kSweeps = 24;        // (each takes the pull one further along the row: enough for any gap in one)
        constexpr Real kStraight = 1e-4;   // (the file's metres)
        for (int sweep = 0; sweep < kSweeps; ++sweep) {
            bool moved = false;
            for (size_t i = 0; i < n; ++i) {
                const Real past = in(now, round, i, out) - had[i];
                if (past <= kStraight) continue;
                now[i] = now[i] + out * past;
                moved = true;
            }
            if (!moved) break;
        }
        for (size_t i = 0; i < n; ++i) pose.locals[static_cast<size_t>(net.strands[i].joints[row])].position = now[i];
    }
}

std::vector<Vec3> netKnots(const SoftNet& net, const std::vector<Mat4>& bones) {
    std::vector<Vec3> out;
    for (const SoftNet::Strand& s : net.strands) {
        if (net.round) out.push_back(bones[static_cast<size_t>(s.joints.front())].transformPoint(s.top));
        for (const int j : s.joints) out.push_back(placeOf(bones, j));
        out.push_back(bones[static_cast<size_t>(s.joints.back())].transformPoint(s.tip));
    }
    return out;
}

std::vector<Quat> netTurns(const SoftNet& net, const std::vector<Vec3>& held, const std::vector<Vec3>& now) {
    std::vector<Quat> out;
    const size_t strands = net.strands.size();
    size_t start = 0;
    for (size_t s = 0; s < strands; ++s) {
        const size_t knots = net.knots(net.strands[s]);
        for (size_t k = net.first(); k + 1 < knots; ++k) {
            const auto down = [&](const std::vector<Vec3>& at) { return at[start + k + 1] - at[start + (net.round ? k - 1 : k)]; };
            const Vec3 way = normalize(down(now));
            Quat turn = Quat::between(down(held), way);
            if (net.round) {
                // and about that, as the row goes round
                const auto side = [&](const std::vector<Vec3>& at) { return at[((s + 1) % strands) * knots + k] - at[((s + strands - 1) % strands) * knots + k]; };
                const Vec3 was = turn.rotate(side(held)), is = side(now);
                const Vec3 a = was - way * dot(was, way), b = is - way * dot(is, way);
                turn = Quat::fromAxisAngle(way, std::atan2(dot(cross(a, b), way), dot(a, b))) * turn;
            }
            out.push_back(turn);
        }
        start += knots;
    }
    return out;
}

std::vector<char> LooseParts::joints(const Skeleton& skeleton) const {
    std::vector<char> out(static_cast<size_t>(skeleton.jointCount()), 0);
    for (const HangingBone& bone : hanging) out[static_cast<size_t>(bone.joint)] = 1;
    for (const SoftNet& net : nets)
        for (const SoftNet::Strand& strand : net.strands)
            for (const int j : strand.joints) out[static_cast<size_t>(j)] = 1;
    return out;
}

}  // namespace anim
}  // namespace engine
