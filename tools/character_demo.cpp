// The low-poly people walking, through the engine (ADR-0684, #407 step 1d), headless: the kit loaded from
// assets/characters/lowpoly, people dealt from character.lua, each posed by the walk clip and skinned on the CPU
// (anim::skinMesh), path-traced frame by frame. Writes <out>/frame_0001.png ...; make a video with
//   ffmpeg -framerate 30 -i <out>/frame_%04d.png -pix_fmt yuv420p character_demo.mp4
//
//   character_demo [out dir = character_demo] [frames = 60] [samples = 24]
#include "camera.h"
#include "engine/anim/character_kit.h"
#include "engine/anim/clip.h"
#include "engine/anim/skinned_mesh.h"
#include "image.h"
#include "job_system.h"
#include "material.h"
#include "path_tracer.h"
#include "scene.h"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

using namespace engine;
namespace anim = engine::anim;

namespace {

void addMesh(Scene& scene, const RenderMesh& mesh, const Mat4& model, int mat) {
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3)
        scene.addTriangle(model.transformPoint(mesh.vertices[mesh.indices[i]].position),
                          model.transformPoint(mesh.vertices[mesh.indices[i + 1]].position),
                          model.transformPoint(mesh.vertices[mesh.indices[i + 2]].position), mat);
}

struct Walker {
    anim::KitPerson person;
    std::vector<anim::SkinnedMesh> meshes;
    Vec3 at;
    Real phase;   // seconds into the stride at frame 0
};

}  // namespace

int main(int argc, char** argv) {
    const std::string outDir = argc > 1 ? argv[1] : "character_demo";
    const int frames = argc > 2 ? std::atoi(argv[2]) : 60;
    const int samples = argc > 3 ? std::atoi(argv[3]) : 24;
    std::filesystem::create_directories(outDir);

    anim::CharacterKit kit = anim::loadCharacterKit("lowpoly");
    if (!kit.valid()) {
        std::fprintf(stderr, "no lowpoly kit\n");
        return 1;
    }
    // A family in a row, like the Blender family video: adults, children, elders.
    const char* bodies[] = {"adult", "child", "elder", "adult", "child", "adult", "elder", "adult", "child", "adult"};
    std::vector<Walker> walkers;
    for (int i = 0; i < 10; i++) {
        Walker w;
        w.person = anim::dealKitPerson(kit, bodies[i], 100 + static_cast<uint64_t>(i));
        w.meshes = anim::kitPersonMeshes(kit, w.person);
        w.at = Vec3((i - 4.5) * 0.56, 0.0, (i % 2) * -0.35);
        w.phase = 0.37 * i;
        walkers.push_back(std::move(w));
    }

    JobSystem jobs;
    RenderConfig cfg;
    cfg.imageSize = 720;
    cfg.samplesPerPixel = samples;
    cfg.maxBounces = 4;
    Camera camera(Vec3(0.9, 1.25, 5.4), Vec3(0, 0.8, 0), Vec3(0, 1, 0), 50.0, 1.0);
    for (int f = 0; f < frames; f++) {
        Scene scene;
        int ground = scene.addMaterial(Material::diffuse(Vec3(0.40, 0.40, 0.40)));
        scene.addQuad(Vec3(-40, 0, -40), Vec3(80, 0, 0), Vec3(0, 0, 80), ground);
        int wall = scene.addMaterial(Material::diffuse(Vec3(0.55, 0.55, 0.58)));
        scene.addQuad(Vec3(-40, 0, -1.2), Vec3(80, 0, 0), Vec3(0, 8, 0), wall);
        int sky = scene.addMaterial(Material::emissive(Vec3(0.75, 0.82, 0.95), 0.9));
        scene.addQuad(Vec3(-40, 10, -40), Vec3(80, 0, 0), Vec3(0, 0, 80), sky);
        int lamp = scene.addMaterial(Material::emissive(Vec3(1.0, 0.92, 0.8), 7.0));
        scene.addQuad(Vec3(2, 6, 6), Vec3(2.5, 0, 0), Vec3(0, 0, -2.5), lamp);
        std::map<std::string, int> mats;   // one material per colour
        for (const Walker& w : walkers) {
            const anim::CharacterKit::Body& body = kit.bodies.at(w.person.body);
            const anim::Clip* walk = kit.clip(w.person.body, "walk");
            const Real t = w.phase + f / 30.0;
            anim::Pose pose = walk ? anim::sampleClip(body.model.skeleton, *walk, t)
                                   : anim::Pose::bind(body.model.skeleton);
            std::vector<Mat4> skin =
                anim::skinningMatrices(body.model.skeleton, anim::worldJointMatrices(body.model.skeleton, pose));
            for (const anim::SkinnedMesh& m : w.meshes) {
                char key[64];
                std::snprintf(key, sizeof key, "%.4f %.4f %.4f", m.material.baseColor.x, m.material.baseColor.y,
                              m.material.baseColor.z);
                std::map<std::string, int>::iterator it = mats.find(key);
                if (it == mats.end())
                    it = mats.emplace(key, scene.addMaterial(Material::diffuse(m.material.baseColor))).first;
                addMesh(scene, anim::skinMesh(m, skin), Mat4::translate(w.at.x, w.at.y, w.at.z), it->second);
            }
        }
        scene.buildAccelerator();
        Image img = renderImage(scene, camera, cfg, jobs);
        char path[512];
        std::snprintf(path, sizeof path, "%s/frame_%04d.png", outDir.c_str(), f + 1);
        img.writePng(path);
        std::printf("frame %d/%d\n", f + 1, frames);
        std::fflush(stdout);
    }
    return 0;
}
