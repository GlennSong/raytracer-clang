// The low-poly people as an engine asset (ADR-0684, #407 step 1): the kit loads from assets/characters/lowpoly,
// every body type's rig maps onto the standard roles in rigs.lua, the walk clip comes in and loops, a dealt
// person is made of the right pieces, and the skinned walk moves the feet.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/clip.h"
#include "../src/engine/anim/rig_roles.h"
#include "../src/engine/anim/skinned_mesh.h"
#include "../src/engine/asset_manager.h"
#include "../src/engine/character_spawn.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

const anim::CharacterKit& lowpoly() {
    static const anim::CharacterKit kit = anim::loadCharacterKit("lowpoly");
    return kit;
}

// Highest point of the person's meshes posed by `pose`.
Real topOf(const anim::CharacterKit& kit, const anim::KitPerson& person, const anim::Pose& pose) {
    const anim::Skeleton& sk = kit.bodies.at(person.body).model.skeleton;
    std::vector<Mat4> skin = anim::skinningMatrices(sk, anim::worldJointMatrices(sk, pose));
    Real top = -1e9;
    for (const anim::SkinnedMesh& m : anim::kitPersonMeshes(kit, person)) {
        RenderMesh posed = anim::skinMesh(m, skin);
        for (const Vertex& v : posed.vertices) top = std::max(top, v.position.y);
    }
    return top;
}

// Uploads nothing; keeps the highest point it was given.
struct MeasuringUploader : MeshUploader {
    Real top = -1e9;
    uint32_t next = 1;
    MeshHandle uploadMesh(const RenderMesh& mesh) override {
        for (const Vertex& v : mesh.vertices) top = std::max(top, v.position.y);
        MeshHandle h;
        h.index = next++;
        h.generation = 1;
        return h;
    }
    void removeMesh(MeshHandle) override {}
    BoundingSphere getMeshBounds(MeshHandle) const override { return BoundingSphere{}; }
};

}  // namespace

TEST_CASE(rigs_lua_maps_every_family_onto_the_roles) {
    const anim::RigTable& table = anim::humanoidRig();
    CHECK(table.valid());
    CHECK(table.roleIndex("hips") == 0);
    CHECK(table.families.count("ours") == 1);
    CHECK(table.families.count("rigify") == 1);
    CHECK(table.families.count("mixamo") == 1);
    // Every needed role has a name in every family that names roles at all.
    for (const std::pair<const std::string, anim::RigTable::Family>& entry : table.families) {
        const anim::RigTable::Family& family = entry.second;
        if (family.names.empty()) continue;
        for (const anim::RigTable::Role& r : table.roles)
            if (r.need) CHECK(family.names.count(r.name) == 1);
    }
}

// ADR-0822: the 109 bones that Catherine and Natsumi share, each named once and each in a set
TEST_CASE(rigs_lua_names_every_shared_bone_and_its_set) {
    const anim::RigTable& table = anim::humanoidRig();
    std::map<std::string, int> inSet;
    std::set<std::string> roles, theirs;
    const anim::RigTable::Family& mixamo = table.families.at("mixamo");
    for (const anim::RigTable::Role& r : table.roles) {
        inSet[r.set]++;
        roles.insert(r.name);
        CHECK(mixamo.names.count(r.name) == 1);
        if (mixamo.names.count(r.name) == 1) theirs.insert(mixamo.names.at(r.name));
    }
    CHECK(roles.size() == table.roles.size());
    CHECK(theirs.size() == table.roles.size());
    CHECK(inSet.size() == 3);
    CHECK(inSet["body"] == 27);
    CHECK(inSet["hands"] == 40);
    CHECK(inSet["face"] == 42);
    // what `rigs.fits` names is there (ADR-0824), and only the hips hang from nothing
    CHECK(table.lineUp.size() == 4 && table.sizes.size() == 2);
    for (const std::pair<const std::string, std::string>& bone : table.lineUp) CHECK(roles.count(bone.first) == 1 && roles.count(bone.second) == 1);
    for (const std::pair<const std::string, std::vector<std::string>>& size : table.sizes) {
        CHECK(inSet.count(size.first) == 1 && size.second.size() >= 2);
        for (const std::string& role : size.second) CHECK(roles.count(role) == 1);
    }
    for (size_t r = 0; r < table.roles.size(); ++r) CHECK((table.roles[r].parent < 0) == (r == 0));
}

TEST_CASE(every_bone_is_in_exactly_one_set) {
    anim::Skeleton bones;
    const Transform at;
    const int hips = bones.addJoint("mixamorig:Hips", -1, at);
    const int head = bones.addJoint("mixamorig:Head", hips, at);
    const int eye = bones.addJoint("mixamorig:LeftEye", head, at);
    const int lock = bones.addJoint("mixamorig:HairSide_1", head, at);
    const int clasp = bones.addJoint("clasp", lock, at);              // (nobody's: it goes with what it hangs from)
    const int bow = bones.addJoint("mixamorig:BowLeft", hips, at);
    const int cord = bones.addJoint("mixamorig:Cord_1", bow, at);
    const anim::RigTable& table = anim::humanoidRig();
    // (`crown` begins as a bone with a role does, and a role comes first; so the set has no bone and is left out)
    const anim::BoneSets sets = anim::sortBones(table, anim::mapRoles(table, bones, "mixamo"), bones, "mixamo",
                                                {{"hair", {"Hair"}}, {"ties", {"Bow", "Cord"}}, {"crown", {"Head"}}});
    CHECK(sets.of.size() == static_cast<size_t>(bones.jointCount()));
    CHECK(sets.of[hips] == sets.find("body") && sets.of[head] == sets.find("body"));
    CHECK(sets.of[eye] == sets.find("face"));
    CHECK(sets.of[lock] == sets.find("hair") && sets.of[clasp] == sets.find("hair"));
    CHECK(sets.of[bow] == sets.find("ties") && sets.of[cord] == sets.find("ties"));
    CHECK(sets.find("crown") == -1 && sets.find("hands") == -1);
    CHECK(sets.count(sets.find("hair")) == 2);
    CHECK(sets.names.size() == 4);
}

TEST_CASE(lowpoly_kit_loads_three_body_types_with_every_needed_role) {
    const anim::CharacterKit& kit = lowpoly();
    CHECK(kit.valid());
    CHECK(kit.bodies.size() == 3);
    for (const char* body : {"adult", "child", "elder"}) {
        CHECK(kit.bodies.count(body) == 1);
        if (!kit.bodies.count(body)) continue;
        const anim::CharacterKit::Body& b = kit.bodies.at(body);
        CHECK(b.roles.ok());
        CHECK(b.model.skeleton.jointCount() == 21);
        CHECK(b.roles.joint(anim::humanoidRig(), "thigh.L") == b.model.skeleton.find("thigh.L"));
        // every vertex's weights sum to one, over at most four joints
        for (const anim::SkinnedMesh& m : b.model.meshes)
            for (const anim::VertexWeights& w : m.influences)
                CHECK_APPROX(w.weights[0] + w.weights[1] + w.weights[2] + w.weights[3], 1.0, 1e-4);
    }
    CHECK(kit.tops.count("tee") == 1);
    CHECK(kit.bottoms.at("skirt").hides.size() == 2);
}

TEST_CASE(lowpoly_walk_clip_loops_and_moves_the_feet) {
    const anim::CharacterKit& kit = lowpoly();
    CHECK(kit.valid());
    if (!kit.valid()) return;
    for (const char* body : {"adult", "child", "elder"}) {
        const anim::Clip* walk = kit.clip(body, "walk");
        CHECK(walk != nullptr);
        if (!walk) continue;
        CHECK(walk->duration > 0.5);     // one stride: 19..34 frames at 30 fps
        CHECK(walk->duration < 1.2);
        const anim::Skeleton& sk = kit.bodies.at(body).model.skeleton;
        const int foot = sk.find("foot.L");
        auto footAt = [&](Real t) {
            std::vector<Mat4> w = anim::worldJointMatrices(sk, anim::sampleClip(sk, *walk, t));
            return w[foot].transformPoint(Vec3(0, 0, 0));
        };
        // the loop closes: the stride's end is its start
        CHECK_APPROX((footAt(0) - footAt(walk->duration - 1e-6)).length(), 0.0, 0.01);
        // the foot travels front to back over the stride (forward is +Z in the file)
        Real lo = 1e9, hi = -1e9;
        for (int i = 0; i < 24; i++) {
            const Real z = footAt(walk->duration * i / 24).z;
            lo = std::min(lo, z);
            hi = std::max(hi, z);
        }
        CHECK(hi - lo > 0.25);
    }
}

TEST_CASE(lowpoly_people_stand_their_height) {
    const anim::CharacterKit& kit = lowpoly();
    if (!kit.valid()) { CHECK(false); return; }
    // The kit's body types: adult 1.80 m, child about 1.23, elder about 1.72 (to the hair top)
    const std::pair<const char*, Real> heights[] = {{"adult", 1.80}, {"child", 1.23}, {"elder", 1.72}};
    for (const std::pair<const char*, Real>& h : heights) {
        const char* body = h.first;
        const Real height = h.second;
        anim::KitPerson p = anim::dealKitPerson(kit, body, 7);
        const anim::Skeleton& sk = kit.bodies.at(body).model.skeleton;
        CHECK_APPROX(topOf(kit, p, anim::Pose::bind(sk)), height, 0.06);
    }
}

TEST_CASE(lowpoly_deal_is_repeatable_and_outfits_follow_the_manifest) {
    const anim::CharacterKit& kit = lowpoly();
    if (!kit.valid()) { CHECK(false); return; }
    anim::KitPerson a = anim::dealKitPerson(kit, "adult", 42), b = anim::dealKitPerson(kit, "adult", 42);
    CHECK(a.top == b.top && a.bottom == b.bottom && a.hair == b.hair && a.shoe == b.shoe);
    CHECK((a.colour["top"] - b.colour["top"]).length() < 1e-9);
    // Over many seeds every top, bottom, hair and shoe is dealt.
    std::set<std::string> tops, bottoms, hairs, shoes;
    for (uint64_t s = 0; s < 200; s++) {
        anim::KitPerson p = anim::dealKitPerson(kit, "adult", s);
        tops.insert(p.top);
        bottoms.insert(p.bottom);
        hairs.insert(p.hair);
        shoes.insert(p.shoe);
    }
    CHECK(tops.size() == kit.tops.size());
    CHECK(bottoms.size() == kit.bottoms.size());
    CHECK(hairs.size() == kit.hairs.size());
    CHECK(shoes.size() == kit.shoes.size());
    // A skirt hides the pelvis and upper thighs and adds the skirt piece; trousers do neither.
    anim::KitPerson p = a;
    p.bottom = "skirt";
    std::vector<anim::SkinnedMesh> skirted = anim::kitPersonMeshes(kit, p);
    p.bottom = "trousers";
    std::vector<anim::SkinnedMesh> trousered = anim::kitPersonMeshes(kit, p);
    auto count = [](const std::vector<anim::SkinnedMesh>& v, const std::string& name, const std::string& mat) {
        return std::count_if(v.begin(), v.end(), [&](const anim::SkinnedMesh& m) {
            return m.name == name && (mat.empty() || m.material.name == mat);
        });
    };
    CHECK(count(skirted, "skirt", "") == 1);
    CHECK(count(skirted, "body", "region.pelvis") == 0);
    CHECK(count(skirted, "body", "region.thigh_hi") == 0);
    CHECK(count(trousered, "skirt", "") == 0);
    CHECK(count(trousered, "body", "region.pelvis") == 1);
    // exactly one hair and one shoe piece
    CHECK(count(trousered, a.hair, "") == 1);
    CHECK(count(trousered, "head", "") == 1);
}

// One particular person (`as_made`): the same file read as a kit of its own is drawn whole, in its own materials, and
// stands in the world at the height its manifest gives, on its feet, with a capsule round it.
TEST_CASE(a_kit_drawn_as_made_stands_whole_at_its_own_height) {
    CHECK(lowpoly().valid());
    if (!lowpoly().valid()) return;
    const std::string dir = "test_as_made_kit";
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(lowpoly().dir + "/adult.glb", dir + "/one.glb", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(dir + "/character.lua")
        << "character = { rig = 'ours', bodies = { adult = 'one.glb' }, as_made = true, height = 2.5 }";
    const anim::CharacterKit kit = anim::loadCharacterKitFrom(dir);
    CHECK(kit.valid());
    CHECK(kit.asMade);
    if (!kit.valid()) return;
    const std::vector<anim::SkinnedMesh>& made = kit.bodies.at("adult").model.meshes;
    const std::vector<anim::SkinnedMesh> drawn = anim::kitPersonMeshes(kit, anim::dealKitPerson(kit, "adult", 0));
    CHECK(drawn.size() == made.size());
    for (size_t i = 0; i < drawn.size() && i < made.size(); i++) CHECK(drawn[i].material.name == made[i].material.name);

    const std::unique_ptr<Renderer> renderer = Renderer::create();
    MeasuringUploader meshes;
    AssetManager assets(meshes);
    World world;
    CharacterSpec spec;
    spec.kit = std::filesystem::absolute(dir).string();
    Transform at;
    at.position = Vec3(3, 1, -2);
    std::string why;
    // placed by another entity's own component, as the level loader does: the store moves while the parts are added
    const Entity doc = world.create();
    world.add<Transform>(doc, at);
    CHECK(spawnCharacter(world, *renderer, assets, spec, *world.get<Transform>(doc), why));
    CHECK(why.empty());
    CHECK_APPROX(meshes.top, 2.5, 1e-4);
    size_t parts = 0, bodies = 0;
    world.each<Transform, Renderable>([&](Entity, Transform& t, Renderable&) {
        ++parts;
        CHECK_APPROX((t.position - at.position).length(), 0.0, 1e-9);
        CHECK_APPROX((t.scale - Vec3(1, 1, 1)).length(), 0.0, 1e-9);
    });
    world.each<Transform, Collider>([&](Entity, Transform& t, Collider& c) {
        ++bodies;
        CHECK_APPROX(t.position.y - c.halfHeight - c.radius, 1.0, 1e-4);   // its foot, on the ground it was put on
        CHECK_APPROX(t.position.y + c.halfHeight + c.radius, 3.5, 1e-4);
    });
    CHECK(parts == made.size());
    CHECK(bodies == 1);

    // the manifest's own amounts take the place of the file's, on the material they name and no other, and are drawn
    const std::string coated = made.front().material.name;
    const float wasRough = made.front().material.roughness;
    std::ofstream(dir + "/character.lua")
        << "character = { rig = 'ours', bodies = { adult = 'one.glb' }, as_made = true,\n"
        << "  materials = { ['" << coated << "'] = { coat = 0.5, coat_roughness = 0.25, strand_stretch = 0.75,\n"
        << "    scatter_red = 3, scatter_green = 2, scatter_blue = 1, not_one = 3 }, ['no such'] = { coat = 1 } } }";
    const anim::CharacterKit lacquered = anim::loadCharacterKitFrom(dir);
    CHECK(lacquered.valid());
    if (!lacquered.valid()) return;
    for (const anim::SkinnedMesh& m : lacquered.bodies.at("adult").model.meshes) {
        CHECK_APPROX(m.material.clearCoat, m.material.name == coated ? 0.5 : 0.0, 1e-6);
        CHECK_APPROX(m.material.clearCoatRoughness, m.material.name == coated ? 0.25 : 0.0, 1e-6);
    }
    CHECK_APPROX(lacquered.bodies.at("adult").model.meshes.front().material.roughness, wasRough, 1e-6);
    World shown;
    CHECK(spawnCharacter(shown, *renderer, assets, spec, at, why));
    size_t coats = 0;
    shown.each<Renderable>([&](Entity, Renderable& r) {
        const RenderMaterial& m = r.material;
        coats += m.clearCoat == 0.5f && m.clearCoatRoughness == 0.25f && m.strandStretch == 0.75f &&
                 m.scatterRed == 3.0f && m.scatterGreen == 2.0f && m.scatterBlue == 1.0f;
    });
    CHECK(coats > 0);

    // what is not there says so, and leaves nothing behind
    World empty;
    spec.clip = "no_such_clip";
    CHECK(!spawnCharacter(empty, *renderer, assets, spec, at, why));
    CHECK(why.find("no_such_clip") != std::string::npos);
    size_t left = 0;
    empty.each<Transform>([&](Entity, Transform&) { ++left; });
    CHECK(left == 0);
    std::filesystem::remove(dir + "/one.glb");
    std::filesystem::remove(dir + "/character.lua");
    std::filesystem::remove(dir);
}
