#ifndef RAYTRACER_MODEL_IMPORTER_H
#define RAYTRACER_MODEL_IMPORTER_H

#include "../renderer/renderer.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

namespace engine {

struct ImportedMesh {
    MeshHandle meshHandle;
    RenderMaterial material;
};

struct ImportedModel {
    std::vector<ImportedMesh> meshes;
};

// CPU-side import result (no GPU upload): geometry + decoded texture images, the
// single source of truth both the realtime upload and the offline path tracer
// consume, so a glTF model uses the same material/texture system regardless of
// renderer (ADR-0039).
struct CpuImage {
    int width = 0, height = 0, channels = 0;
    // row-major, `channels` bytes per texel; held once however many materials show the picture
    std::shared_ptr<const std::vector<uint8_t>> pixels;
    bool valid() const { return width > 0 && height > 0 && pixels != nullptr && !pixels->empty(); }
};
struct CpuMaterial {
    Vec3 baseColor{1, 1, 1};
    float metallic = 1.0f, roughness = 1.0f, opacity = 1.0f;
    Vec3 emission{0, 0, 0};
    float clearCoat = 0.0f, clearCoatRoughness = 0.0f;   // (glTF's KHR_materials_clearcoat; its pictures are not read)
    bool tangentIsStrand = false;   // its mesh says which way its strands run (_STRAND, tools/export_character.py)
    float strandStretch = 0.0f;     // how far a highlight is drawn out across them, 0 .. 1 (no file says; a kit may)
    float scatterRed = 0.0f, scatterGreen = 0.0f, scatterBlue = 0.0f;   // mm light travels inside, as in skin (the same)
    CpuImage baseColorTex, normalTex, metallicRoughnessTex, aoTex, emissiveTex;
    // What the file says about the material itself, for a reader that keeps materials apart (a model's table):
    std::string name;
    bool doubleSided = false;
    std::string extrasJson;      // its extras as JSON text ("" when none), from loadCpuTree only
    int sourceIndex = -1;        // which of the file's materials it is (-1: the primitive named none)
};
struct CpuMesh {
    RenderMesh geometry;   // positions/normals/uvs/tangents in object space
    CpuMaterial material;
};
struct CpuModel {
    std::vector<CpuMesh> meshes;
};

// A glTF FILE WITH ITS TREE KEPT (#191: a model read from a file). `loadCpu` bakes every mesh into the file's world
// space and drops the nodes; a model needs them: the parenting is its rig, an object with no mesh is a marker, and
// names say the rest. Geometry here is in each mesh's OWN space (nothing baked), with the vertex colours.
struct CpuTreeNode {
    std::string name;
    int parent = -1;             // an index into CpuTree::nodes; -1: a top object of the scene
    std::vector<int> children;
    Mat4 local;                  // its transform under its parent (translation, rotation and scale as one matrix)
    int mesh = -1;               // an index into CpuTree::meshes; -1: an empty
    std::string extrasJson;      // its extras as JSON text ("" when none): custom properties from Blender
};
struct CpuTree {
    bool ok = false;
    std::string error;
    std::vector<CpuTreeNode> nodes;
    std::vector<int> roots;                        // the scene's top objects
    std::vector<std::vector<CpuMesh>> meshes;      // each mesh's primitives, one per material
    std::string sceneExtrasJson;
};

// The pictures already on the graphics card, by their pixels: a picture several materials share goes up once. Colours
// (stored on a curve) and plain numbers (normals, roughness) are read differently, so each kind has its own.
struct UploadedImages {
    using ByPixels = std::unordered_map<std::shared_ptr<const std::vector<uint8_t>>, TextureHandle>;
    ByPixels colors, numbers;
};

class ModelImporter {
public:
    static ImportedModel load(const std::string& path, Renderer& renderer);

    // A file's material as the renderer draws it, its pictures uploaded (those not in `uploaded` yet).
    static RenderMaterial uploadMaterial(const CpuMaterial& from, Renderer& renderer, UploadedImages& uploaded);

    // Parse to CPU geometry + decoded images (no GPU). The offline tracer uses
    // this directly; load() uploads it. Empty model on failure.
    static CpuModel loadCpu(const std::string& path);

    // Parse to CPU geometry keeping the file's node tree (see CpuTree). `ok` false with `error` on failure.
    static CpuTree loadCpuTree(const std::string& path);

    // Parse-only check (no GPU upload) — the editor's asset import validates
    // files before copying them into the project. False fills `error`.
    static bool validate(const std::string& path, std::string& error);

    static ImportedModel* getCached(const std::string& path);

    static void clearCache();

private:
    static std::unordered_map<std::string, ImportedModel> cache;
};

// Decoded equirectangular HDR environment map: linear RGB, row-major (ADR-0016).
struct HdrImage {
    int width = 0;
    int height = 0;
    std::vector<float> pixels;  // width*height*3, linear RGB
    float avgLuminance = 0.0f;  // log-average luminance, for auto-exposure

    // Dominant light ("sun") extracted from the brightest region of the map
    // (ADR-0017 Phase 2), so a shadow-casting directional light can match the
    // sun baked into the image. hasSun stays false when no clear peak exists
    // (e.g. an overcast capture).
    bool hasSun = false;
    Vec3 sunDirection;          // toward the sun, world space
    Vec3 sunColor{1, 1, 1};     // chromaticity, normalized to luminance 1
    float sunIntensity = 0.0f;  // illuminance from the sun region (lighting units)

    bool valid() const { return width > 0 && height > 0 && !pixels.empty(); }
};

// Loads/uploads HDR environment maps. Decoding reuses the vendored stb_image
// (already built into the glTF importer TU) — `stbi_loadf` handles Radiance
// .hdr (RGBE) plus other float-decodable formats. See ADR-0016.
class EnvironmentLoader {
public:
    // Decode an equirectangular .hdr to linear RGB. Empty image on failure.
    static HdrImage loadHdr(const std::string& path);

    // Decode + upload as a float environment texture. Invalid handle on failure.
    // If outSun is given and the map has a clear dominant light, the extracted
    // direction/color/intensity overwrite it (castsShadow is left as-is).
    static TextureHandle loadEnvironmentMap(const std::string& path,
                                            Renderer& renderer,
                                            DirectionalLight* outSun = nullptr);
};

}  // namespace engine

#endif
