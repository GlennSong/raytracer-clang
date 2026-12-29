#include "character_spawn.h"

#include "anim/character_kit.h"
#include "asset_manager.h"
#include "model_importer.h"

#include <algorithm>
#include <vector>

namespace engine {

bool spawnCharacter(World& world, Renderer& renderer, AssetManager& assets, const CharacterSpec& spec, Transform at,
                    std::string& why) {
    const bool path = !spec.kit.empty() && spec.kit.front() == '/';
    const anim::CharacterKit kit = path ? anim::loadCharacterKitFrom(spec.kit) : anim::loadCharacterKit(spec.kit);
    const std::map<std::string, anim::CharacterKit::Body>::const_iterator body = kit.bodies.find(spec.body);
    if (body == kit.bodies.end()) {
        why = "no body '" + spec.body + "' in the character kit '" + spec.kit + "'";
        return false;
    }
    const anim::Skeleton& skeleton = body->second.model.skeleton;
    anim::Pose pose = anim::Pose::bind(skeleton);
    if (!spec.clip.empty()) {
        const anim::Clip* clip = kit.clip(spec.body, spec.clip);
        if (clip == nullptr) {
            why = "no clip '" + spec.clip + "' in the character kit '" + spec.kit + "'";
            return false;
        }
        pose = anim::sampleClip(skeleton, *clip, spec.time);
    }

    // Life size goes into the points, so the entity's own scale stays the level's to set.
    const Real tall = anim::standingHeight(kit, spec.body);
    const Real size = kit.height > 0 ? kit.height / tall : Real(1);
    std::vector<Mat4> skin = anim::skinningMatrices(skeleton, anim::worldJointMatrices(skeleton, pose));
    for (Mat4& m : skin) m = Mat4::scale(size, size, size) * m;

    UploadedImages uploaded;
    for (const anim::SkinnedMesh& mesh : anim::kitPersonMeshes(kit, anim::dealKitPerson(kit, spec.body, 0))) {
        Renderable drawn;
        drawn.mesh = assets.acquireMesh(anim::skinMesh(mesh, skin));
        // (a dealt person's colour is painted on its points already)
        CpuMaterial look = mesh.material;
        if (!kit.asMade) look.baseColor = Vec3(1, 1, 1);
        drawn.material = ModelImporter::uploadMaterial(look, renderer, uploaded);
        drawn.drawClass = DrawClass::SimBody;   // a person: seen in ray-traced reflections, as the city's are
        drawn.renderLayer = LayerSim;
        const Entity e = world.create();
        world.add<Transform>(e, at);
        world.add<PrevTransform>(e, PrevTransform{at});
        world.add<Renderable>(e, drawn);
    }

    if (spec.solid) {
        constexpr Real kBodyRadius = 0.25;   // a person's, arms down (m)
        const Real standing = tall * size * at.scale.y;
        Collider capsule;
        capsule.shape = ColliderShape::Capsule;
        capsule.radius = std::min(kBodyRadius, standing / 2);
        capsule.halfHeight = standing / 2 - capsule.radius;
        Transform middle = at;
        middle.position = at.position + at.orientation.rotate(Vec3(0, standing / 2, 0));
        middle.scale = Vec3(1, 1, 1);
        RigidBody still;
        still.motion = BodyMotion::Static;
        const Entity e = world.create();
        world.add<Transform>(e, middle);
        world.add<PrevTransform>(e, PrevTransform{middle});
        world.add<Collider>(e, capsule);
        world.add<RigidBody>(e, still);
    }
    return true;
}

}  // namespace engine
