// DLSS through NGX (ADR-0665): see dlss_ngx.h. Compiled only when the SDK was fetched (tools/fetch_dlss.sh).
#include "renderer/vulkan/dlss/dlss_ngx.h"

#include <nvsdk_ngx_helpers_vk.h>

#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>

#include "log.h"

namespace rt::dlss {

namespace {

// The engine's own project id for NGX (a GUID it made up for itself: NVIDIA hands out application ids only to
// registered titles; the SDK takes a GUID-like project id with engine type CUSTOM otherwise)
constexpr const char* kProjectId = "32ff7c35-7f04-4935-872c-a94b200d9866";

std::vector<std::string> copyList(unsigned int count, const char** names) {
    std::vector<std::string> out;
    for (unsigned int i = 0; i < count && names; ++i)
        if (names[i]) out.emplace_back(names[i]);
    return out;
}

std::wstring widen(const std::string& s) { return std::wstring(s.begin(), s.end()); }

// the folder the viewer runs from: the build copies the DLSS runtime there
std::string exeDir() {
    std::error_code ec;
    const std::filesystem::path exe = std::filesystem::read_symlink("/proc/self/exe", ec);
    return ec ? std::string(".") : exe.parent_path().string();
}

// where NGX may write its logs and caches
std::string dataDir() {
    const char* xdg = std::getenv("XDG_CACHE_HOME");
    const char* home = std::getenv("HOME");
    const std::filesystem::path base =
        xdg && xdg[0] ? std::filesystem::path(xdg) : std::filesystem::path(home ? home : "/tmp") / ".cache";
    const std::filesystem::path dir = base / "raytracer" / "ngx";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    return dir.string();
}

void NVSDK_CONV ngxLog(const char* message, NVSDK_NGX_Logging_Level, NVSDK_NGX_Feature) {
    LOG_INFO("[dlss] ngx: %s", message);
}

NVSDK_NGX_PerfQuality_Value perfQuality(Quality q) {
    switch (q) {
        case Quality::Quality: return NVSDK_NGX_PerfQuality_Value_MaxQuality;
        case Quality::Balanced: return NVSDK_NGX_PerfQuality_Value_Balanced;
        case Quality::Performance: return NVSDK_NGX_PerfQuality_Value_MaxPerf;
        case Quality::Dlaa: return NVSDK_NGX_PerfQuality_Value_DLAA;
    }
    return NVSDK_NGX_PerfQuality_Value_MaxQuality;
}

// THE NETWORK EACH MODE RUNS (ADR-0666). NVIDIA's defaults in 310.9 are preset K (the transformer) for DLAA, quality
// and balanced, M for performance and L for ultra performance. M costs the 3080 2.1 ms at performance against K's 1.2
// (and 3.4 ms at quality): it outweighs the smaller render, so performance ran slower than balanced. The engine hints K
// for performance; the other modes keep NVIDIA's default (0). RT_DLSS_PRESET=<J|K|L|M> puts every mode on that one
// network; RT_DLSS_PRESET=default gives NVIDIA's default everywhere (the A/B).
unsigned int presetFor(const char* hint) {
    static const int forced = [] {   // -1: unset; 0: NVIDIA's default everywhere; else that preset everywhere
        const char* e = std::getenv("RT_DLSS_PRESET");
        if (!e || !e[0]) return -1;
        switch (e[0] | 0x20) {
            case 'j': return static_cast<int>(NVSDK_NGX_DLSS_Hint_Render_Preset_J);
            case 'k': return static_cast<int>(NVSDK_NGX_DLSS_Hint_Render_Preset_K);
            case 'l': return static_cast<int>(NVSDK_NGX_DLSS_Hint_Render_Preset_L);
            case 'm': return static_cast<int>(NVSDK_NGX_DLSS_Hint_Render_Preset_M);
            default: return 0;
        }
    }();
    if (forced >= 0) return static_cast<unsigned int>(forced);
    const bool performance = std::string(hint) == NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Performance;
    return performance ? static_cast<unsigned int>(NVSDK_NGX_DLSS_Hint_Render_Preset_K) : 0u;
}

NVSDK_NGX_Resource_VK resource(const Image& i) {
    return NVSDK_NGX_Create_ImageView_Resource_VK(i.view, i.image, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}, i.format,
                                                  i.width, i.height, i.written);
}

}  // namespace

std::vector<std::string> requiredInstanceExtensions() {
    unsigned int ni = 0, nd = 0;
    const char** inst = nullptr;
    const char** dev = nullptr;
    if (NVSDK_NGX_FAILED(NVSDK_NGX_VULKAN_RequiredExtensions(&ni, &inst, &nd, &dev))) return {};
    return copyList(ni, inst);
}

std::vector<std::string> requiredDeviceExtensions() {
    unsigned int ni = 0, nd = 0;
    const char** inst = nullptr;
    const char** dev = nullptr;
    if (NVSDK_NGX_FAILED(NVSDK_NGX_VULKAN_RequiredExtensions(&ni, &inst, &nd, &dev))) return {};
    return copyList(nd, dev);
}

bool Upscaler::start(VkInstance instance, VkPhysicalDevice physical, VkDevice device, std::string& why) {
    if (started_) return true;
    const std::wstring data = widen(dataDir());
    const std::wstring here = widen(exeDir());
    const wchar_t* paths[1] = {here.c_str()};
    NVSDK_NGX_FeatureCommonInfo info{};
    info.PathListInfo.Path = paths;
    info.PathListInfo.Length = 1;
    static const bool verbose = std::getenv("RT_DLSS_LOG") != nullptr;   // (NGX's own log lines, for a failure)
    info.LoggingInfo.LoggingCallback = verbose ? ngxLog : nullptr;
    info.LoggingInfo.MinimumLoggingLevel = verbose ? NVSDK_NGX_LOGGING_LEVEL_ON : NVSDK_NGX_LOGGING_LEVEL_OFF;
    NVSDK_NGX_Result r = NVSDK_NGX_VULKAN_Init_with_ProjectID(kProjectId, NVSDK_NGX_ENGINE_TYPE_CUSTOM, "1.0",
                                                              data.c_str(), instance, physical, device,
                                                              vkGetInstanceProcAddr, vkGetDeviceProcAddr, &info);
    if (NVSDK_NGX_FAILED(r)) {
        why = "NGX did not start (result 0x" + std::to_string(static_cast<unsigned>(r)) +
              "): not an NVIDIA RTX GPU, or the driver is too old";
        return false;
    }
    NVSDK_NGX_Parameter* p = nullptr;
    if (NVSDK_NGX_FAILED(NVSDK_NGX_VULKAN_GetCapabilityParameters(&p)) || !p) {
        why = "NGX gave no capability parameters";
        NVSDK_NGX_VULKAN_Shutdown1(device);
        return false;
    }
    int available = 0, needsDriver = 0;
    NVSDK_NGX_Parameter_GetI(p, NVSDK_NGX_Parameter_SuperSampling_Available, &available);
    NVSDK_NGX_Parameter_GetI(p, NVSDK_NGX_Parameter_SuperSampling_NeedsUpdatedDriver, &needsDriver);
    if (!available) {
        why = needsDriver ? "DLSS needs a newer NVIDIA driver" : "DLSS is not available on this GPU (or its runtime is missing)";
        NVSDK_NGX_VULKAN_DestroyParameters(p);
        NVSDK_NGX_VULKAN_Shutdown1(device);
        return false;
    }
    params_ = p;
    device_ = device;
    started_ = true;
    return true;
}

bool Upscaler::create(VkCommandBuffer cmd, uint32_t renderW, uint32_t renderH, uint32_t displayW, uint32_t displayH,
                      Quality quality, std::string& why) {
    if (!started_) return false;
    release();
    NVSDK_NGX_Parameter* p = static_cast<NVSDK_NGX_Parameter*>(params_);
    NVSDK_NGX_DLSS_Create_Params c{};
    c.Feature.InWidth = renderW;
    c.Feature.InHeight = renderH;
    c.Feature.InTargetWidth = displayW;
    c.Feature.InTargetHeight = displayH;
    c.Feature.InPerfQualityValue = perfQuality(quality);
    for (const char* hint : {NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_DLAA, NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Quality,
                             NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Balanced,
                             NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_Performance,
                             NVSDK_NGX_Parameter_DLSS_Hint_Render_Preset_UltraPerformance})
        NVSDK_NGX_Parameter_SetUI(p, hint, presetFor(hint));   // (0: NVIDIA's default for that mode)
    // HDR colour (already exposed: ADR-0366), motion at render size, not jittered, reverse-Z depth
    c.InFeatureCreateFlags = NVSDK_NGX_DLSS_Feature_Flags_IsHDR | NVSDK_NGX_DLSS_Feature_Flags_MVLowRes |
                             NVSDK_NGX_DLSS_Feature_Flags_DepthInverted;
    NVSDK_NGX_Handle* h = nullptr;
    const NVSDK_NGX_Result r = NGX_VULKAN_CREATE_DLSS_EXT1(device_, cmd, 1, 1, &h, p, &c);
    if (NVSDK_NGX_FAILED(r) || !h) {
        why = "the DLSS feature was not made (result 0x" + std::to_string(static_cast<unsigned>(r)) + ")";
        return false;
    }
    feature_ = h;
    return true;
}

bool Upscaler::evaluate(VkCommandBuffer cmd, const Frame& f) {
    if (!feature_) return false;
    NVSDK_NGX_Resource_VK color = resource(f.color), depth = resource(f.depth), motion = resource(f.motion),
                          bias = resource(f.bias), output = resource(f.output);
    NVSDK_NGX_VK_DLSS_Eval_Params e{};
    e.Feature.pInColor = &color;
    e.Feature.pInOutput = &output;
    e.pInDepth = &depth;
    e.pInMotionVectors = &motion;
    e.pInBiasCurrentColorMask = f.bias.view ? &bias : nullptr;
    e.InJitterOffsetX = f.jitterX;
    e.InJitterOffsetY = f.jitterY;
    e.InRenderSubrectDimensions = {f.color.width, f.color.height};
    e.InReset = f.reset ? 1 : 0;
    e.InMVScaleX = f.motionScaleX;
    e.InMVScaleY = f.motionScaleY;
    e.InPreExposure = 1.0f;
    e.InExposureScale = 1.0f;
    e.InFrameTimeDeltaInMsec = f.frameMs;
    const NVSDK_NGX_Result r = NGX_VULKAN_EVALUATE_DLSS_EXT(cmd, static_cast<NVSDK_NGX_Handle*>(feature_),
                                                            static_cast<NVSDK_NGX_Parameter*>(params_), &e);
    return NVSDK_NGX_SUCCEED(r);
}

void Upscaler::release() {
    if (!feature_) return;
    vkDeviceWaitIdle(device_);
    NVSDK_NGX_VULKAN_ReleaseFeature(static_cast<NVSDK_NGX_Handle*>(feature_));
    feature_ = nullptr;
}

void Upscaler::shutdown() {
    release();
    if (params_) NVSDK_NGX_VULKAN_DestroyParameters(static_cast<NVSDK_NGX_Parameter*>(params_));
    params_ = nullptr;
    if (started_) NVSDK_NGX_VULKAN_Shutdown1(device_);
    started_ = false;
}

}  // namespace rt::dlss
