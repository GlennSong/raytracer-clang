#include "test_framework.h"
#include "../src/engine/anim/skin_import.h"
#include "../src/engine/anim/skinned_mesh.h"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

const char* const kMovesPath = "test_skin_moves.gltf";

// A minimal rigged glTF written from scratch: two joints (root at the origin,
// tip one unit up), a 6-vertex vertical ribbon whose bottom row is welded to
// root, top row to tip, middle row blended 50/50 — the smallest mesh that
// exercises hierarchy import, inverse binds, influence remapping, and blends.
struct TempSkinGltf {
    std::string gltfPath = "test_skin_model.gltf";
    std::string binPath = "test_skin_model.bin";

    // `strand`: which way painted strands run, the same at every vertex (null: the file does not say)
    explicit TempSkinGltf(const Vec3* strand = nullptr) {
        std::vector<uint8_t> bin;
        auto putF = [&](float f) {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(&f);
            bin.insert(bin.end(), p, p + 4);
        };
        auto putU16 = [&](uint16_t v) {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(&v);
            bin.insert(bin.end(), p, p + 2);
        };

        // positions @0 (72 B): rows y = 0, 1, 2, x = ±0.5
        const float px[6] = {-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f};
        const float py[6] = {0, 0, 1, 1, 2, 2};
        for (int i = 0; i < 6; i++) { putF(px[i]); putF(py[i]); putF(0); }
        // normals @72 (72 B): +Z
        for (int i = 0; i < 6; i++) { putF(0); putF(0); putF(1); }
        // joints @144 (24 B): ubyte4 — row0 -> joint 0, row1 -> 0+1, row2 -> 1
        const uint8_t joints[6][4] = {{0, 0, 0, 0}, {0, 0, 0, 0},
                                      {0, 1, 0, 0}, {0, 1, 0, 0},
                                      {1, 0, 0, 0}, {1, 0, 0, 0}};
        for (auto& j : joints) bin.insert(bin.end(), j, j + 4);
        // weights @168 (96 B): float4
        const float weights[6][4] = {{1, 0, 0, 0},       {1, 0, 0, 0},
                                     {0.5f, 0.5f, 0, 0}, {0.5f, 0.5f, 0, 0},
                                     {1, 0, 0, 0},       {1, 0, 0, 0}};
        for (auto& w : weights) for (float f : w) putF(f);
        // indices @264 (24 B): ushort, CCW from +Z
        const uint16_t idx[12] = {0, 1, 3, 0, 3, 2, 2, 3, 5, 2, 5, 4};
        for (uint16_t i : idx) putU16(i);
        // inverse binds @288 (128 B): joint0 identity; joint1 translate(0,-1,0)
        const float identity[16] = {1, 0, 0, 0, 0, 1, 0, 0,
                                    0, 0, 1, 0, 0, 0, 0, 1};
        const float invTip[16] = {1, 0, 0, 0, 0, 1, 0, 0,
                                  0, 0, 1, 0, 0, -1, 0, 1};
        for (float f : identity) putF(f);
        for (float f : invTip) putF(f);
        // uvs @416 (48 B): u across, v down, so the picture's own +u runs along +X
        for (int i = 0; i < 6; i++) { putF(px[i] + 0.5f); putF(1.0f - py[i] / 2.0f); }
        // strands @464 (72 B)
        for (int i = 0; strand && i < 6; i++)
            for (double d : {strand->x, strand->y, strand->z}) putF(static_cast<float>(d));

        std::ofstream(binPath, std::ios::binary)
            .write(reinterpret_cast<const char*>(bin.data()), bin.size());

        std::string gltf = R"({
  "asset": {"version": "2.0"},
  "scene": 0,
  "scenes": [{"nodes": [0, 2]}],
  "nodes": [
    {"name": "root", "children": [1]},
    {"name": "tip", "translation": [0, 1, 0]},
    {"name": "body", "mesh": 0, "skin": 0}
  ],
  "skins": [{"joints": [0, 1], "inverseBindMatrices": 5}],
  "meshes": [{"primitives": [{
    "attributes": {"POSITION": 0, "NORMAL": 1, "JOINTS_0": 2, "WEIGHTS_0": 3, "TEXCOORD_0": 6},
    "indices": 4, "material": 0
  }]}],
  "extensionsUsed": ["KHR_materials_clearcoat"],
  "materials": [{"name": "patent", "doubleSided": true, "normalTexture": {"index": 1},
    "extensions": {"KHR_materials_clearcoat": {"clearcoatFactor": 1, "clearcoatRoughnessFactor": 0.0625}},
    "pbrMetallicRoughness": {"baseColorFactor": [0.5, 0.25, 1, 1], "metallicFactor": 0.75, "roughnessFactor": 0.125,
                             "baseColorTexture": {"index": 0}}}],
  "textures": [{"source": 0}, {"source": 0}],
  "images": [{"uri": "data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAIAAAACCAIAAAD91JpzAAAAEklEQVR42mP4z8DAAMIM/4EAAB/uBfvxq7p3AAAAAElFTkSuQmCC"}],
  "buffers": [{"uri": "test_skin_model.bin", "byteLength": 464}],
  "bufferViews": [
    {"buffer": 0, "byteOffset": 0, "byteLength": 72},
    {"buffer": 0, "byteOffset": 72, "byteLength": 72},
    {"buffer": 0, "byteOffset": 144, "byteLength": 24},
    {"buffer": 0, "byteOffset": 168, "byteLength": 96},
    {"buffer": 0, "byteOffset": 264, "byteLength": 24},
    {"buffer": 0, "byteOffset": 288, "byteLength": 128},
    {"buffer": 0, "byteOffset": 416, "byteLength": 48}
  ],
  "accessors": [
    {"bufferView": 0, "componentType": 5126, "count": 6, "type": "VEC3",
     "min": [-0.5, 0, 0], "max": [0.5, 2, 0]},
    {"bufferView": 1, "componentType": 5126, "count": 6, "type": "VEC3"},
    {"bufferView": 2, "componentType": 5121, "count": 6, "type": "VEC4"},
    {"bufferView": 3, "componentType": 5126, "count": 6, "type": "VEC4"},
    {"bufferView": 4, "componentType": 5123, "count": 12, "type": "SCALAR"},
    {"bufferView": 5, "componentType": 5126, "count": 2, "type": "MAT4"},
    {"bufferView": 6, "componentType": 5126, "count": 6, "type": "VEC2"}
  ]
})";
        const auto put = [&](const std::string& was, const std::string& now) { gltf.replace(gltf.find(was), was.size(), now); };
        if (strand) {
            put(R"("TEXCOORD_0": 6)", R"("TEXCOORD_0": 6, "_STRAND": 7)");
            put(R"("byteLength": 464)", R"("byteLength": 536)");
            put(R"("byteOffset": 416, "byteLength": 48})", R"("byteOffset": 416, "byteLength": 48},
    {"buffer": 0, "byteOffset": 464, "byteLength": 72})");
            put(R"("type": "VEC2"})", R"("type": "VEC2"},
    {"bufferView": 7, "componentType": 5126, "count": 6, "type": "VEC3"})");
        }
        std::ofstream(gltfPath) << gltf;
    }
    ~TempSkinGltf() {
        std::remove(gltfPath.c_str());
        std::remove(binPath.c_str());
    }
};

}  // namespace

TEST_CASE(skin_import_builds_skeleton_and_influences) {
    TempSkinGltf file;
    anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
    CHECK(model.valid());
    CHECK(model.skeleton.jointCount() == 2);
    int root = model.skeleton.find("root");
    int tip = model.skeleton.find("tip");
    CHECK(root == 0);                                 // parent-before-child
    CHECK(tip == 1);
    CHECK(model.skeleton.joint(tip).parent == root);
    CHECK_APPROX(model.skeleton.joint(tip).bindLocal.position.y, 1.0, 1e-6);

    CHECK(model.meshes.size() == 1);
    const anim::SkinnedMesh& mesh = model.meshes[0];
    CHECK(mesh.bind.vertices.size() == 6);
    CHECK(mesh.influences.size() == 6);
    CHECK(mesh.bind.indices.size() == 12);
    // The middle row blends both joints equally.
    CHECK_APPROX(mesh.influences[2].weights[0], 0.5, 1e-6);
    CHECK_APPROX(mesh.influences[2].weights[1], 0.5, 1e-6);
    CHECK(mesh.influences[2].joints[0] == 0);
    CHECK(mesh.influences[2].joints[1] == 1);
    // The top row is welded to the tip joint.
    CHECK(mesh.influences[4].joints[0] == 1);
    CHECK_APPROX(mesh.influences[4].weights[0], 1.0, 1e-6);
}

TEST_CASE(skin_import_bind_pose_deforms_nothing) {
    TempSkinGltf file;
    anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
    CHECK(model.valid());

    anim::Pose bind = anim::Pose::bind(model.skeleton);
    auto skin = anim::skinningMatrices(
        model.skeleton, anim::worldJointMatrices(model.skeleton, bind));
    RenderMesh posed = anim::skinMesh(model.meshes[0], skin);
    for (size_t i = 0; i < posed.vertices.size(); i++) {
        Vec3 delta = posed.vertices[i].position -
                     model.meshes[0].bind.vertices[i].position;
        CHECK_APPROX(delta.length(), 0.0, 1e-6);
    }
}

TEST_CASE(skin_import_bent_joint_blends_vertices) {
    TempSkinGltf file;
    anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
    CHECK(model.valid());

    // Bend the tip 90 degrees about +Z; the pivot is (0,1,0).
    anim::Pose pose = anim::Pose::bind(model.skeleton);
    pose.locals[model.skeleton.find("tip")].orientation =
        Quat::fromAxisAngle(Vec3(0, 0, 1), M_PI / 2.0);
    auto skin = anim::skinningMatrices(
        model.skeleton, anim::worldJointMatrices(model.skeleton, pose));
    RenderMesh posed = anim::skinMesh(model.meshes[0], skin);

    // Bottom row (root-welded): untouched.
    CHECK_APPROX((posed.vertices[0].position - Vec3(-0.5, 0, 0)).length(),
                 0.0, 1e-6);
    // Top-left vertex (-0.5, 2, 0): offset from pivot (-0.5, 1, 0) rotates
    // to (-1, -0.5, 0), landing at (-1, 0.5, 0).
    CHECK_APPROX((posed.vertices[4].position - Vec3(-1.0, 0.5, 0)).length(),
                 0.0, 1e-6);
    // Middle-left (-0.5, 1, 0), blended 50/50: halfway between staying put
    // and rotating to (0, 0.5, 0) -> (-0.25, 0.75, 0).
    CHECK_APPROX((posed.vertices[2].position - Vec3(-0.25, 0.75, 0)).length(),
                 0.0, 1e-6);
}

// A rigged model's pictures come in as any model's do: the uv map, the material, each picture held once, and the tangent
// a normal map needs, which turns with the bone like the normal does.
TEST_CASE(skin_import_keeps_the_uv_map_the_material_and_its_pictures) {
    TempSkinGltf file;
    const anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
    CHECK(model.valid());
    if (!model.valid()) return;
    const anim::SkinnedMesh& mesh = model.meshes[0];
    CHECK_APPROX(mesh.bind.vertices[1].u, 1.0, 1e-6);
    CHECK_APPROX(mesh.bind.vertices[1].v, 1.0, 1e-6);
    CHECK_APPROX(mesh.bind.vertices[4].u, 0.0, 1e-6);
    CHECK_APPROX(mesh.bind.vertices[4].v, 0.0, 1e-6);
    CHECK(mesh.material.name == "patent");
    CHECK(mesh.material.doubleSided);
    CHECK_APPROX(mesh.material.baseColor.y, 0.25, 1e-6);
    CHECK_APPROX(mesh.material.metallic, 0.75, 1e-6);
    CHECK_APPROX(mesh.material.roughness, 0.125, 1e-6);
    CHECK_APPROX(mesh.material.clearCoat, 1.0, 1e-6);   // (a whole number in the file: read all the same)
    CHECK_APPROX(mesh.material.clearCoatRoughness, 0.0625, 1e-6);
    // the colour is the material's alone: painted on the points too, the renderer would multiply it in twice
    CHECK_APPROX(mesh.bind.vertices[0].color.y, 1.0, 1e-6);
    CHECK(mesh.material.baseColorTex.valid());
    CHECK(mesh.material.baseColorTex.width == 2);
    CHECK(mesh.material.normalTex.pixels == mesh.material.baseColorTex.pixels);
    CHECK(!mesh.material.aoTex.valid());

    CHECK_APPROX((mesh.bind.vertices[4].tangent - Vec3(1, 0, 0)).length(), 0.0, 1e-6);
    anim::Pose pose = anim::Pose::bind(model.skeleton);
    pose.locals[model.skeleton.find("tip")].orientation = Quat::fromAxisAngle(Vec3(0, 0, 1), M_PI / 2.0);
    const RenderMesh posed = anim::skinMesh(
        mesh, anim::skinningMatrices(model.skeleton, anim::worldJointMatrices(model.skeleton, pose)));
    CHECK_APPROX((posed.vertices[4].tangent - Vec3(0, 1, 0)).length(), 0.0, 1e-6);
    CHECK_APPROX(posed.vertices[4].v, 0.0, 1e-6);
}

// Which way painted strands run takes the tangent's place and turns with the bone. The exporter writes it for a whole
// mesh, zero where there are none, so a part of nothing but zeros keeps the tangent its normal map needs.
TEST_CASE(skin_import_reads_which_way_strands_run) {
    const Vec3 up(0, 1, 0), none(0, 0, 0);
    {
        TempSkinGltf file(&up);
        const anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
        CHECK(model.valid());
        if (!model.valid()) return;
        const anim::SkinnedMesh& mesh = model.meshes[0];
        CHECK(mesh.material.tangentIsStrand);
        CHECK_APPROX((mesh.bind.vertices[4].tangent - up).length(), 0.0, 1e-6);
        anim::Pose pose = anim::Pose::bind(model.skeleton);
        pose.locals[model.skeleton.find("tip")].orientation = Quat::fromAxisAngle(Vec3(0, 0, 1), M_PI / 2.0);
        const RenderMesh posed = anim::skinMesh(
            mesh, anim::skinningMatrices(model.skeleton, anim::worldJointMatrices(model.skeleton, pose)));
        CHECK_APPROX((posed.vertices[4].tangent - Vec3(-1, 0, 0)).length(), 0.0, 1e-6);
    }
    for (const Vec3* strand : {&none, static_cast<const Vec3*>(nullptr)}) {
        TempSkinGltf file(strand);
        const anim::SkinnedModel model = anim::loadSkinnedModel(file.gltfPath);
        CHECK(model.valid());
        if (!model.valid()) return;
        CHECK(!model.meshes[0].material.tangentIsStrand);
        CHECK_APPROX((model.meshes[0].bind.vertices[4].tangent - Vec3(1, 0, 0)).length(), 0.0, 1e-6);
    }
}

TEST_CASE(skin_import_rejects_missing_or_unskinned_files) {
    CHECK(!anim::loadSkinnedModel("no_such_model.gltf").valid());

    // A valid glTF with no skin is not a skinned model.
    const char* path = "test_unskinned.gltf";
    std::ofstream(path) << R"({"asset": {"version": "2.0"}, "scenes": [{"nodes": []}]})";
    CHECK(!anim::loadSkinnedModel(path).valid());
    std::remove(path);
}

// A clip knows its bones only by name. Which way they point at rest goes by the version its file states (ADR-0822), and
// one made for another version is refused: it would play, bent.
TEST_CASE(a_clip_of_another_version_of_the_bones_is_refused) {
    const auto movement = [](const char* extras) {
        std::ofstream(kMovesPath) << R"({"asset": {"version": "2.0"}, "scenes": [{"nodes": [0]}],
  "nodes": [{"name": "rig", "children": [1])" << extras << R"(}, {"name": "tip"}],
  "animations": [{"name": "rise", "channels": [{"sampler": 0, "target": {"node": 1, "path": "translation"}}],
                  "samplers": [{"input": 0, "output": 1}]}],
  "buffers": [{"uri": "data:application/octet-stream;base64,AAAAAAAAgD8AAAAAAACAPwAAAAAAAAAAAAAAQAAAAAA=", "byteLength": 32}],
  "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 8}, {"buffer": 0, "byteOffset": 8, "byteLength": 24}],
  "accessors": [{"bufferView": 0, "componentType": 5126, "count": 2, "type": "SCALAR", "min": [0], "max": [1]},
                {"bufferView": 1, "componentType": 5126, "count": 2, "type": "VEC3"}]})";
        return std::string(kMovesPath);
    };
    TempSkinGltf file;
    anim::Skeleton bones = anim::loadSkinnedModel(file.gltfPath).skeleton;
    CHECK(bones.standard == 0);   // (its file does not say)
    CHECK(anim::loadClips(movement(""), bones).size() == 1);
    CHECK(anim::loadClips(movement(R"(, "extras": {"skeleton_standard": 1})"), bones).empty());
    bones.standard = 1;
    CHECK(anim::loadClips(movement(R"(, "extras": {"skeleton_standard": 1})"), bones).size() == 1);
    CHECK(anim::loadClips(movement(R"(, "extras": {"skeleton_standard": 2})"), bones).empty());
    CHECK(anim::loadClips(movement(""), bones).empty());
    std::remove(kMovesPath);
}
