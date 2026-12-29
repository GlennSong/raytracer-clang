#ifndef RAYTRACER_ENGINE_GLTF_READ_H
#define RAYTRACER_ENGINE_GLTF_READ_H

// READING A PARSED glTF: the parts every reader of the format shares, so a still model (model_importer.cpp) and a
// rigged one (anim/skin_import.cpp) take their geometry, materials and pictures through the same code. Only for those
// two files: it needs tinygltf. The definitions are in model_importer.cpp, beside tinygltf's own.

#include "model_importer.h"

#include <nlohmann/json.hpp>
#define TINYGLTF_NO_INCLUDE_JSON
#include <tinygltf/tiny_gltf.h>

#include <cstddef>
#include <cstdint>
#include <unordered_map>

namespace engine {

const uint8_t* accessorData(const tinygltf::Model& model, const tinygltf::Accessor& accessor);
size_t accessorStride(const tinygltf::Model& model, const tinygltf::Accessor& accessor);
Vec3 readVec3(const uint8_t* ptr);

// The file's pictures read so far, by their number in it: one several materials use is held once.
using GltfImages = std::unordered_map<int, CpuImage>;

// One glTF primitive as engine geometry and its material: indices turned to the engine's clockwise winding,
// positions, normals, tangents (made when the file has none) and uvs, in the mesh's own space. `colours`: also the
// vertex colours (COLOR_0). False when the primitive has no positions.
bool readGltfPrimitive(const tinygltf::Model& model, const tinygltf::Primitive& prim, RenderMesh& renderMesh,
                       CpuMaterial& mat, bool colours, GltfImages& images);

}  // namespace engine

#endif
