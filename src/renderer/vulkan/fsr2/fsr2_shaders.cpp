// FSR 2'S SHADERS, BUILT BY OUR OWN SHADER BUILD (ADR-0664).
//
// The FidelityFX-FSR2 Vulkan backend (third_party/FidelityFX-FSR2, pinned v2.2.1) asks for each of its passes through
// one function, fsr2GetPermutationBlobByIndexVK: the pass's SPIR-V and the names and bindings of the images and
// constant buffers it uses. Upstream answers from headers made by AMD's Windows shader tool. This file answers instead:
// the SPIR-V is what CMake compiled from the submodule's own GLSL with glslc (rt_build_vulkan_shaders: one permutation,
// the one this engine needs -- HDR colour, motion at render size, not jittered, reverse-Z depth, the reference Lanczos
// (the lookup-table one came out soft on a still camera, cause not tracked down);
// optimised, so its interface lists only what the pass uses, with -g keeping the names), and
// the names and bindings are read straight out of that SPIR-V: every variable in the entry point's interface (SPIR-V 1.4
// and later lists every global a shader uses there) in descriptor set 1, sorted into sampled images, storage images and
// uniform buffers. Nothing is hand-copied, so a different submodule tag cannot silently disagree with a table here.
//
// Permutation bits the backend may ask for and this build does not make: FP16 and wave64 (the fp32, wave32 blob is a
// correct answer for both), and the lookup-table Lanczos (the reference one is used). Sharpening selects the accumulate pass's
// sharpened variant, which is compiled.
#include "vk/shaders/ffx_fsr2_shaders_vk.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "log.h"

namespace {

struct Reflected {
    std::vector<uint8_t> spirv;
    std::vector<std::string> storageNames, sampledNames, uniformNames;
    std::vector<const char*> storageNamePtrs, sampledNamePtrs, uniformNamePtrs;
    std::vector<uint32_t> storageBindings, sampledBindings, uniformBindings;
    bool loaded = false;
};

const char* passFile(FfxFsr2Pass pass) {
    switch (pass) {
        case FFX_FSR2_PASS_DEPTH_CLIP: return "depth_clip";
        case FFX_FSR2_PASS_RECONSTRUCT_PREVIOUS_DEPTH: return "reconstruct_previous_depth";
        case FFX_FSR2_PASS_LOCK: return "lock";
        case FFX_FSR2_PASS_ACCUMULATE: return "accumulate";
        case FFX_FSR2_PASS_ACCUMULATE_SHARPEN: return "accumulate_sharpen";
        case FFX_FSR2_PASS_RCAS: return "rcas";
        case FFX_FSR2_PASS_COMPUTE_LUMINANCE_PYRAMID: return "compute_luminance_pyramid";
        case FFX_FSR2_PASS_GENERATE_REACTIVE: return "autogen_reactive";
        case FFX_FSR2_PASS_TCR_AUTOGENERATE: return "tcr_autogen";
        default: return nullptr;
    }
}

std::string literalString(const uint32_t* words, uint32_t count, uint32_t* used) {
    std::string s;
    for (uint32_t i = 0; i < count; ++i) {
        for (int b = 0; b < 4; ++b) {
            const char c = static_cast<char>((words[i] >> (8 * b)) & 0xffu);
            if (c == '\0') {
                if (used) *used = i + 1;
                return s;
            }
            s.push_back(c);
        }
    }
    if (used) *used = count;
    return s;
}

// The resources of one SPIR-V module: see the file's head
bool reflect(Reflected& r) {
    if (r.spirv.size() < 20 || r.spirv.size() % 4 != 0) return false;
    const uint32_t* w = reinterpret_cast<const uint32_t*>(r.spirv.data());
    const uint32_t n = static_cast<uint32_t>(r.spirv.size() / 4);
    if (w[0] != 0x07230203u) return false;
    std::map<uint32_t, std::string> names;
    std::map<uint32_t, uint32_t> binding, set, varType, varClass, ptrType, imageSampled;
    std::map<uint32_t, bool> isStruct;
    std::vector<uint32_t> interfaceIds;
    for (uint32_t i = 5; i < n;) {
        const uint32_t count = w[i] >> 16, op = w[i] & 0xffffu;
        if (count == 0 || i + count > n) return false;
        const uint32_t* a = w + i + 1;
        const uint32_t operands = count - 1;
        switch (op) {
            case 5:   // OpName
                if (operands >= 2) names[a[0]] = literalString(a + 1, operands - 1, nullptr);
                break;
            case 15: {   // OpEntryPoint: model, id, name, interface...
                uint32_t used = 0;
                literalString(a + 2, operands - 2, &used);
                for (uint32_t k = 2 + used; k < operands; ++k) interfaceIds.push_back(a[k]);
                break;
            }
            case 71:   // OpDecorate
                if (operands >= 3 && a[1] == 33u) binding[a[0]] = a[2];
                if (operands >= 3 && a[1] == 34u) set[a[0]] = a[2];
                break;
            case 59:   // OpVariable: type, id, storage class
                if (operands >= 3) { varType[a[1]] = a[0]; varClass[a[1]] = a[2]; }
                break;
            case 32:   // OpTypePointer: id, storage class, type
                if (operands >= 3) ptrType[a[0]] = a[2];
                break;
            case 25:   // OpTypeImage: id, sampled type, dim, depth, arrayed, ms, sampled (1 sampled, 2 storage), format
                if (operands >= 7) imageSampled[a[0]] = a[6];
                break;
            case 30:   // OpTypeStruct
                if (operands >= 1) isStruct[a[0]] = true;
                break;
            default: break;
        }
        i += count;
    }
    for (uint32_t id : interfaceIds) {
        if (!varType.count(id) || !binding.count(id) || set[id] != 1u) continue;   // (set 0: the static samplers)
        const uint32_t pointee = ptrType.count(varType[id]) ? ptrType[varType[id]] : 0u;
        const std::string& name = names[id];
        if (imageSampled.count(pointee)) {
            (imageSampled[pointee] == 2u ? r.storageNames : r.sampledNames).push_back(name);
            (imageSampled[pointee] == 2u ? r.storageBindings : r.sampledBindings).push_back(binding[id]);
        } else if (varClass[id] == 2u && isStruct.count(pointee)) {   // Uniform: a constant buffer
            r.uniformNames.push_back(name);
            r.uniformBindings.push_back(binding[id]);
        }
    }
    for (const std::string& s : r.storageNames) r.storageNamePtrs.push_back(s.c_str());
    for (const std::string& s : r.sampledNames) r.sampledNamePtrs.push_back(s.c_str());
    for (const std::string& s : r.uniformNames) r.uniformNamePtrs.push_back(s.c_str());
    return true;
}

}  // namespace

extern "C" Fsr2ShaderBlobVK fsr2GetPermutationBlobByIndexVK(FfxFsr2Pass passId, uint32_t /*permutationOptions*/) {
    static std::mutex mutex;
    static std::array<Reflected, FFX_FSR2_PASS_COUNT> cache;
    Fsr2ShaderBlobVK blob{};
    const char* file = passFile(passId);
    if (!file) return blob;
    std::lock_guard<std::mutex> lock(mutex);
    Reflected& r = cache[static_cast<std::size_t>(passId)];
    if (!r.loaded) {
        r.loaded = true;
        const std::string path = std::string(RT_VULKAN_SHADER_DIR) + "/fsr2/" + file + ".spv";
        if (FILE* f = std::fopen(path.c_str(), "rb")) {
            std::fseek(f, 0, SEEK_END);
            const long size = std::ftell(f);
            std::fseek(f, 0, SEEK_SET);
            r.spirv.resize(size > 0 ? static_cast<std::size_t>(size) : 0u);
            if (std::fread(r.spirv.data(), 1, r.spirv.size(), f) != r.spirv.size()) r.spirv.clear();
            std::fclose(f);
        }
        if (!reflect(r)) {
            LOG_ERROR("[fsr2] %s: missing or unreadable SPIR-V", path.c_str());
            r.spirv.clear();
        }
    }
    if (r.spirv.empty()) return blob;
    blob.data = r.spirv.data();
    blob.size = static_cast<uint32_t>(r.spirv.size());
    blob.storageImageCount = static_cast<uint32_t>(r.storageNames.size());
    blob.sampledImageCount = static_cast<uint32_t>(r.sampledNames.size());
    blob.uniformBufferCount = static_cast<uint32_t>(r.uniformNames.size());
    blob.boundStorageImageNames = r.storageNamePtrs.data();
    blob.boundStorageImageBindings = r.storageBindings.data();
    blob.boundSampledImageNames = r.sampledNamePtrs.data();
    blob.boundSampledImageBindings = r.sampledBindings.data();
    blob.boundUniformBufferNames = r.uniformNamePtrs.data();
    blob.boundUniformBufferBindings = r.uniformBindings.data();
    return blob;
}
