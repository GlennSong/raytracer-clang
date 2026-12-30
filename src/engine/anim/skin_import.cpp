#include "skin_import.h"

#include "../../log.h"
#include "../gltf_read.h"

#include <algorithm>
#include <cstring>
#include <functional>
#include <unordered_map>
#include <vector>

namespace engine {
namespace anim {

namespace {

// A glTF node's local transform as the engine Transform (TRS; an explicit
// matrix decomposes through transformFromMatrix).
Transform nodeTransform(const tinygltf::Node& node) {
    if (node.matrix.size() == 16) {
        Mat4 m;
        for (int c = 0; c < 4; ++c)
            for (int r = 0; r < 4; ++r)
                m.m[r][c] = static_cast<Real>(node.matrix[c * 4 + r]);
        return transformFromMatrix(m);
    }
    Transform t;
    if (node.translation.size() == 3)
        t.position = Vec3(node.translation[0], node.translation[1],
                          node.translation[2]);
    if (node.rotation.size() == 4)
        t.orientation = Quat(node.rotation[0], node.rotation[1],
                             node.rotation[2], node.rotation[3]);
    if (node.scale.size() == 3)
        t.scale = Vec3(node.scale[0], node.scale[1], node.scale[2]);
    return t;
}

bool openGltf(const std::string& path, tinygltf::Model& model) {
    tinygltf::TinyGLTF loader;
    std::string err, warn;
    bool binary = path.size() > 4 && path.substr(path.size() - 4) == ".glb";
    bool ok = binary ? loader.LoadBinaryFromFile(&model, &err, &warn, path)
                     : loader.LoadASCIIFromFile(&model, &err, &warn, path);
    if (!warn.empty()) LOG_WARN << "glTF skin: " << warn;
    if (!ok) LOG_ERROR << "glTF skin: failed to load '" << path << "': " << err;
    return ok;
}

// Which version of the shared bones the file says it has (Skeleton::standard): a note Blender leaves on the skeleton's node
int standardOf(const tinygltf::Model& model) {
    for (const tinygltf::Node& node : model.nodes)
        if (node.extras.IsObject() && node.extras.Has("skeleton_standard") && node.extras.Get("skeleton_standard").IsNumber())
            return node.extras.Get("skeleton_standard").GetNumberAsInt();
    return 0;
}

// The file's animations, each channel keying the T / R / S of the joint its node is (`jointOf`; -1: none, and it is dropped)
std::vector<Clip> readClips(const tinygltf::Model& model, const std::function<int(int node)>& jointOf);

}  // namespace

SkinnedModel loadSkinnedModel(const std::string& path) {
    tinygltf::Model model;
    if (!openGltf(path, model)) return {};
    if (model.skins.empty()) {
        LOG_ERROR << "glTF skin: '" << path << "' has no skin";
        return {};
    }
    const tinygltf::Skin& skin = model.skins[0];
    if (skin.joints.empty()) return {};

    // Parent of every node (glTF stores children only).
    std::vector<int> nodeParent(model.nodes.size(), -1);
    for (size_t n = 0; n < model.nodes.size(); n++)
        for (int child : model.nodes[n].children)
            if (child >= 0 && child < static_cast<int>(nodeParent.size()))
                nodeParent[child] = static_cast<int>(n);

    // The skin's joint set, and each joint's nearest ANCESTOR that is also a
    // joint (interior non-joint nodes would be unusual in a character rig;
    // their transforms compose into the child joint's bind local).
    std::unordered_map<int, int> jointSet;   // gltf node -> skin.joints index
    for (size_t j = 0; j < skin.joints.size(); j++)
        jointSet[skin.joints[j]] = static_cast<int>(j);

    auto jointAncestor = [&](int node) {
        int p = nodeParent[node];
        while (p >= 0 && !jointSet.count(p)) p = nodeParent[p];
        return p;   // -1 = a root joint
    };
    auto composedBindLocal = [&](int node) {
        // Compose node matrices from just below the joint ancestor down to
        // `node` (usually a single hop). Transforms ABOVE the root joints
        // (armature/scene nodes) are deliberately ignored — ADR-0073.
        int stop = jointAncestor(node);
        Mat4 local = nodeTransform(model.nodes[node]).matrix();
        for (int p = nodeParent[node]; p >= 0 && p != stop; p = nodeParent[p])
            local = nodeTransform(model.nodes[p]).matrix() * local;
        return transformFromMatrix(local);
    };

    // Build the skeleton parent-before-child: DFS from the root joints
    // through node children, adding the nodes that are joints.
    SkinnedModel result;
    result.skeleton.standard = standardOf(model);
    std::vector<int> jointToSkeleton(skin.joints.size(), -1);
    std::vector<std::pair<int, int>> stack;   // (gltf node, skeleton parent)
    for (int j : skin.joints)
        if (jointAncestor(j) < 0) stack.push_back({j, -1});
    // Reverse so the first root is processed first (stack pops from the back).
    std::reverse(stack.begin(), stack.end());
    while (!stack.empty()) {
        auto [node, parent] = stack.back();
        stack.pop_back();
        int self = parent;
        auto it = jointSet.find(node);
        if (it != jointSet.end()) {
            std::string name = model.nodes[node].name.empty()
                                   ? "joint" + std::to_string(it->second)
                                   : model.nodes[node].name;
            self = result.skeleton.addJoint(name, parent,
                                            composedBindLocal(node));
            jointToSkeleton[it->second] = self;
        }
        for (int child : model.nodes[node].children)
            stack.push_back({child, self});
    }
    if (result.skeleton.jointCount() !=
        static_cast<int>(skin.joints.size())) {
        LOG_ERROR << "glTF skin: '" << path
                  << "' joint hierarchy didn't resolve (cyclic or detached)";
        return {};
    }

    // Inverse binds: the accessor is authoritative for imported rigs
    // (column-major mat4 floats), reordered into skeleton order.
    if (skin.inverseBindMatrices >= 0) {
        const auto& acc = model.accessors[skin.inverseBindMatrices];
        const uint8_t* data = accessorData(model, acc);
        size_t stride = accessorStride(model, acc);
        std::vector<Mat4> inverseBinds(result.skeleton.jointCount());
        for (size_t j = 0; j < skin.joints.size() && j < acc.count; j++) {
            const float* f = reinterpret_cast<const float*>(data + j * stride);
            Mat4 m;
            for (int c = 0; c < 4; ++c)
                for (int r = 0; r < 4; ++r)
                    m.m[r][c] = static_cast<Real>(f[c * 4 + r]);
            inverseBinds[jointToSkeleton[j]] = m;
        }
        result.skeleton.setInverseBinds(std::move(inverseBinds));
    } else {
        result.skeleton.finalize();   // spec default: identity-ish; compute ours
    }

    // Every skinned primitive (JOINTS_0 + WEIGHTS_0) becomes a SkinnedMesh.
    GltfImages images;
    for (const auto& mesh : model.meshes) {
        for (const auto& prim : mesh.primitives) {
            const std::string meshName = mesh.name;
            if (prim.mode != -1 && prim.mode != TINYGLTF_MODE_TRIANGLES)
                continue;
            auto jointsIt = prim.attributes.find("JOINTS_0");
            auto weightsIt = prim.attributes.find("WEIGHTS_0");
            if (jointsIt == prim.attributes.end() ||
                weightsIt == prim.attributes.end())
                continue;

            // Its geometry, material and pictures as any model's; what is read here is what ties it to the bones.
            SkinnedMesh out;
            if (!readGltfPrimitive(model, prim, out.bind, out.material, false, images)) continue;
            const size_t vertexCount = out.bind.vertices.size();
            out.influences.resize(vertexCount);

            // JOINTS_0: ubyte or ushort vec4, values index skin.joints —
            // remapped here to skeleton indices, so downstream never sees
            // glTF numbering.
            {
                const auto& acc = model.accessors[jointsIt->second];
                const uint8_t* data = accessorData(model, acc);
                size_t stride = accessorStride(model, acc);
                for (size_t i = 0; i < vertexCount; i++) {
                    const uint8_t* p = data + i * stride;
                    for (int k = 0; k < 4; k++) {
                        int raw =
                            acc.componentType ==
                                    TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT
                                ? reinterpret_cast<const uint16_t*>(p)[k]
                                : p[k];
                        int mapped =
                            raw >= 0 &&
                                    raw < static_cast<int>(jointToSkeleton.size())
                                ? jointToSkeleton[raw]
                                : 0;
                        out.influences[i].joints[k] =
                            static_cast<uint16_t>(std::max(mapped, 0));
                    }
                }
            }

            // WEIGHTS_0: float, or normalized ubyte/ushort. Renormalized so
            // the four weights sum to one (guards sloppy exports).
            {
                const auto& acc = model.accessors[weightsIt->second];
                const uint8_t* data = accessorData(model, acc);
                size_t stride = accessorStride(model, acc);
                for (size_t i = 0; i < vertexCount; i++) {
                    const uint8_t* p = data + i * stride;
                    float w[4];
                    for (int k = 0; k < 4; k++) {
                        switch (acc.componentType) {
                            case TINYGLTF_COMPONENT_TYPE_FLOAT:
                                w[k] = reinterpret_cast<const float*>(p)[k];
                                break;
                            case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT:
                                w[k] = reinterpret_cast<const uint16_t*>(p)[k] /
                                       65535.0f;
                                break;
                            default:
                                w[k] = p[k] / 255.0f;
                                break;
                        }
                    }
                    float total = w[0] + w[1] + w[2] + w[3];
                    if (total > 1e-6f)
                        for (int k = 0; k < 4; k++) w[k] /= total;
                    for (int k = 0; k < 4; k++)
                        out.influences[i].weights[k] = w[k];
                }
            }

            out.name = meshName;
            result.meshes.push_back(std::move(out));
        }
    }

    result.clips = readClips(model, [&](int node) {
        const std::unordered_map<int, int>::const_iterator js = jointSet.find(node);
        return js == jointSet.end() ? -1 : jointToSkeleton[js->second];
    });

    if (result.meshes.empty()) {
        LOG_ERROR << "glTF skin: '" << path << "' has no skinned primitives";
        return {};
    }
    LOG_INFO << "glTF skin: '" << path << "' -> "
             << result.skeleton.jointCount() << " joints, "
             << result.meshes.size() << " skinned mesh(es), "
             << result.clips.size() << " clip(s)";
    return result;
}

std::vector<Clip> loadClips(const std::string& path, const Skeleton& skeleton) {
    tinygltf::Model model;
    if (!openGltf(path, model)) return {};
    const int standard = standardOf(model);
    if (standard != skeleton.standard) {
        const auto says = [](int version) { return version == 0 ? std::string("do not say which version they are") : "are version " + std::to_string(version); };
        LOG_ERROR << "glTF skin: '" << path << "' is not played: its bones " << says(standard) << " and the character's "
                  << says(skeleton.standard) << ", so they may point other ways at rest. Export both from the same skeleton";
        return {};
    }
    std::vector<Clip> clips = readClips(model, [&](int node) {
        return node >= 0 && node < static_cast<int>(model.nodes.size()) ? skeleton.find(model.nodes[node].name) : -1;
    });
    if (clips.empty()) LOG_ERROR << "glTF skin: '" << path << "' has no animation of these bones";
    for (const Clip& c : clips)
        LOG_INFO << "glTF skin: '" << path << "' -> clip '" << c.name << "', " << c.duration << " s, " << c.channels.size()
                 << " of " << skeleton.jointCount() << " joints";
    return clips;
}

namespace {

std::vector<Clip> readClips(const tinygltf::Model& model, const std::function<int(int node)>& jointOf) {
    std::vector<Clip> clips;
    for (const tinygltf::Animation& anim : model.animations) {
        Clip clip;
        clip.name = anim.name;
        Real first = 1e30, last = -1e30;
        std::unordered_map<int, size_t> byJoint;   // skeleton joint -> channel index
        for (const tinygltf::AnimationChannel& ch : anim.channels) {
            const int joint = jointOf(ch.target_node);
            if (joint < 0 || ch.sampler < 0 ||
                ch.sampler >= static_cast<int>(anim.samplers.size()))
                continue;
            const tinygltf::AnimationSampler& smp = anim.samplers[ch.sampler];
            const tinygltf::Accessor& inAcc = model.accessors[smp.input];
            const tinygltf::Accessor& outAcc = model.accessors[smp.output];
            if (inAcc.componentType != TINYGLTF_COMPONENT_TYPE_FLOAT ||
                outAcc.componentType != TINYGLTF_COMPONENT_TYPE_FLOAT)
                continue;   // (quantised keys: not written by Blender's exporter; refuse rather than misread)
            const bool cubic = smp.interpolation == "CUBICSPLINE";
            const size_t keys = inAcc.count;
            std::vector<Real> times(keys);
            {
                const uint8_t* d = accessorData(model, inAcc);
                const size_t st = accessorStride(model, inAcc);
                for (size_t k = 0; k < keys; k++)
                    times[k] = *reinterpret_cast<const float*>(d + k * st);
            }
            if (keys == 0) continue;
            first = std::min(first, times.front());
            last = std::max(last, times.back());
            std::pair<std::unordered_map<int, size_t>::iterator, bool> slot =
                byJoint.try_emplace(joint, clip.channels.size());
            if (slot.second) {
                clip.channels.emplace_back();
                clip.channels.back().joint = joint;
            }
            ClipChannel& c = clip.channels[slot.first->second];
            const uint8_t* d = accessorData(model, outAcc);
            const size_t st = accessorStride(model, outAcc);
            // CUBICSPLINE stores (in-tangent, value, out-tangent) per key: take the value.
            auto element = [&](size_t k) {
                return reinterpret_cast<const float*>(d + (cubic ? 3 * k + 1 : k) * st);
            };
            if (ch.target_path == "translation" || ch.target_path == "scale") {
                std::vector<Vec3> v(keys);
                for (size_t k = 0; k < keys; k++) v[k] = readVec3(reinterpret_cast<const uint8_t*>(element(k)));
                if (ch.target_path == "translation") { c.tT = times; c.T = std::move(v); }
                else { c.tS = times; c.S = std::move(v); }
            } else if (ch.target_path == "rotation") {
                c.tR = times;
                c.R.resize(keys);
                for (size_t k = 0; k < keys; k++) {
                    const float* f = element(k);
                    c.R[k] = Quat(f[0], f[1], f[2], f[3]);
                }
            }
        }
        if (clip.channels.empty() || last <= first) continue;
        clip.start = first;
        clip.duration = last - first;
        clips.push_back(std::move(clip));
    }
    return clips;
}

}  // namespace

}  // namespace anim
}  // namespace engine
