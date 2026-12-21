// The low-poly people as an engine asset (ADR-0684, #407 step 1): the kit loads from assets/characters/lowpoly,
// every body type's rig maps onto the standard roles in rigs.lua, the walk clip comes in and loops, a dealt
// person is made of the right pieces, and the skinned walk moves the feet.
#include "test_framework.h"
#include "../src/engine/anim/character_kit.h"
#include "../src/engine/anim/clip.h"
#include "../src/engine/anim/rig_roles.h"
#include "../src/engine/anim/skinned_mesh.h"

#include <algorithm>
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
            return m.name == name && (mat.empty() || m.material == mat);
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
