#ifndef RAYTRACER_ENGINE_ANIM_SKIN_IMPORT_H
#define RAYTRACER_ENGINE_ANIM_SKIN_IMPORT_H

#include "clip.h"
#include "skeleton.h"
#include "skinned_mesh.h"

#include <string>
#include <vector>

namespace engine {
namespace anim {

// A rigged character imported from glTF (character-posing-plan P2, ADR-0073):
// the file's skin becomes an anim::Skeleton (joints reordered parent-before-
// child, the accessor's inverse binds adopted verbatim) and every skinned
// primitive becomes a SkinnedMesh with influences remapped to skeleton
// indices. Blender / Mixamo-converted rigs flow through here; the same
// Skeleton the mannequin fills, filled from a file instead.
struct SkinnedModel {
    Skeleton skeleton;
    std::vector<SkinnedMesh> meshes;
    std::vector<Clip> clips;   // the file's animations on this skeleton (ADR-0684); channels on non-joints dropped

    const Clip* clip(const std::string& name) const {
        for (const Clip& c : clips)
            if (c.name == name) return &c;
        return nullptr;
    }

    bool valid() const { return skeleton.jointCount() > 0 && !meshes.empty(); }
};

// Load the FIRST skin of a .gltf/.glb (multi-skin files: one character per
// file is the supported shape for now). Returns an invalid model on any
// failure (missing file, no skin, no skinned primitives), with the reason
// logged. Animations come in as clips (ADR-0684: LINEAR and STEP keys as
// keyed, CUBICSPLINE by its key values). P2 scope, documented in ADR-0073: node transforms above the
// skeleton's root joint and on the mesh node are ignored (exporters bake
// these for character rigs); a mesh's geometry and
// material are read as any model's are (gltf_read.h), pictures included.
SkinnedModel loadSkinnedModel(const std::string& path);

// The animations alone of a .gltf/.glb, for a skeleton that came from another file (a dance recorded on the same bones):
// a node's keys go to the joint of its name, and a joint the file does not know keeps its place at rest. Empty, with the
// reason logged, when the file is missing, moves none of them, or has another version of them (Skeleton::standard).
std::vector<Clip> loadClips(const std::string& path, const Skeleton& skeleton);


}  // namespace anim
}  // namespace engine

#endif
