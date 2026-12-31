#include "character_spawn.h"

#include "../hash.h"
#include "../log.h"
#include "anim/character_kit.h"
#include "asset_manager.h"
#include "model_importer.h"
#include "posed_character.h"

#include <algorithm>
#include <memory>
#include <vector>

namespace engine {

bool spawnCharacter(World& world, Renderer& renderer, AssetManager& assets, const CharacterSpec& spec, Transform at,
                    std::string& why) {
    const anim::CharacterKit kit = anim::loadCharacterKit(spec.kit);
    const std::map<std::string, anim::CharacterKit::Body>::const_iterator body = kit.bodies.find(spec.body);
    if (body == kit.bodies.end()) {
        why = "no body '" + spec.body + "' in the character kit '" + spec.kit + "'";
        return false;
    }
    const anim::Skeleton& skeleton = body->second.model.skeleton;
    anim::Pose pose = anim::Pose::bind(skeleton);
    const anim::Clip* clip = nullptr;
    anim::BorrowedClip borrowed;
    std::map<std::string, anim::CharacterKit> lenders;
    if (anim::isBorrowed(spec.clip)) {
        if (!anim::borrowClip(kit, spec.body, spec.clip, lenders, borrowed, why)) return false;
        clip = &borrowed.clip;
        pose = anim::sampleClip(skeleton, *clip, spec.time);
    } else if (!spec.clip.empty()) {
        clip = kit.clip(spec.body, spec.clip);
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

    const bool moves = clip != nullptr && clip->valid() && renderer.supportsPosedMeshes();
    if (clip != nullptr && !moves) LOG_INFO << "[characters] '" << spec.kit << "' stands still in '" << spec.clip << "': this renderer does not move a character";
    PosedCharacter who;
    if (moves) {
        who.skeleton = std::make_shared<const anim::Skeleton>(skeleton);
        who.name = spec.kit;
        who.sets = std::make_shared<const anim::BoneSets>(body->second.sets);
        std::map<std::string, Movement> movements;
        for (const std::pair<const std::string, anim::CharacterKit::ClipSource>& from : kit.clips) {
            const anim::Clip* c = kit.clip(spec.body, from.first);
            if (c == nullptr || !c->valid()) continue;
            movements[from.first] = {std::make_shared<const anim::Clip>(*c), from.second.fade, from.second.blinks};
        }
        if (!movements.count(spec.clip))
            movements[spec.clip] = {std::make_shared<const anim::Clip>(*clip), borrowed.source.fade, borrowed.source.blinks};
        for (const std::string& name : spec.borrows) {
            anim::BorrowedClip more;
            std::string reason;
            if (movements.count(name)) continue;
            if (anim::borrowClip(kit, spec.body, name, lenders, more, reason))
                movements[name] = {std::make_shared<const anim::Clip>(std::move(more.clip)), more.source.fade, more.source.blinks};
            else
                LOG_WARN << "[characters] '" << spec.kit << "' goes without '" << name << "': " << reason;
        }
        who.movements = std::make_shared<const std::map<std::string, Movement>>(std::move(movements));
        who.gazeRig = std::make_shared<const anim::GazeRig>(
            anim::gazeRig(anim::gazeRules(), anim::humanoidRig(), body->second.roles, skeleton));
        for (const char letter : spec.kit) who.seed = hashPair(who.seed, static_cast<uint8_t>(letter));
        who.watchesCamera = spec.look == "camera";
        if (!spec.look.empty() && !who.watchesCamera) LOG_WARN << "[characters] '" << spec.kit << "' cannot look at '" << spec.look << "': only at the \"camera\"";
        who.limbs = std::make_shared<const anim::LimbRig>(anim::kitShape(kit, spec.body).limbs);
        for (const std::pair<const std::string, CharacterSpec::Hold>& hold : spec.holds) {
            const int hand = body->second.roles.joint(anim::humanoidRig(), hold.first);
            size_t arm = 0;
            while (arm < who.limbs->limbs.size() && (who.limbs->limbs[arm].leg || who.limbs->limbs[arm].end != hand)) ++arm;
            if (arm < who.limbs->limbs.size()) who.holds.push_back({arm, hold.second.at, hold.second.out});
            else LOG_WARN << "[characters] '" << spec.kit << "' has no '" << hold.first << "' to hold anything with";
        }
        who.parts = std::make_shared<const anim::LooseParts>(anim::kitLoose(kit, spec.body));
        who.solid = std::make_shared<const anim::SolidBody>(anim::kitSolid(kit, spec.body, *who.parts));
        who.loose = !spec.recorded;
        who.muscled = spec.muscles;
        who.at = at;
        who.size = size;
        who.hips = body->second.roles.joint(anim::humanoidRig(), "hips");
        playMovement(who, spec.clip, {}, 0);
        who.plays.front().time = spec.time;
    }

    UploadedImages uploaded;
    for (const anim::SkinnedMesh& mesh : anim::kitPersonMeshes(kit, anim::dealKitPerson(kit, spec.body, 0))) {
        Renderable drawn;
        drawn.mesh = moves ? assets.acquirePosedMesh(mesh.bind, mesh.influences) : assets.acquireMesh(anim::skinMesh(mesh, skin));
        if (moves) who.meshes.push_back(drawn.mesh);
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
        who.capsuleMiddle = standing / 2;
        Transform middle = at;
        middle.position = moves ? capsulePlace(who, 0) : at.position + at.orientation.rotate(Vec3(0, standing / 2, 0));
        middle.scale = Vec3(1, 1, 1);
        RigidBody solid;
        solid.motion = moves ? BodyMotion::Kinematic : BodyMotion::Static;
        const Entity e = world.create();
        world.add<Transform>(e, middle);
        world.add<PrevTransform>(e, PrevTransform{middle});
        world.add<Collider>(e, capsule);
        world.add<RigidBody>(e, solid);
        who.capsule = e;
    }
    if (moves) world.add<PosedCharacter>(world.create(), std::move(who));
    return true;
}

}  // namespace engine
