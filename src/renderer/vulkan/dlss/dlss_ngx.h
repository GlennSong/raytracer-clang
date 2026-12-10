// DLSS, NVIDIA'S UPSCALER, BEHIND A SMALL INTERFACE (ADR-0665).
//
// What it does: the scene drawn smaller (or, as DLAA, at the window's size) is rebuilt at the window's size by NVIDIA's
// trained network on the RTX GPU's tensor cores, from the same inputs FSR 2 takes (ADR-0664): the jittered colour, the
// depth, each pixel's motion, the jitter, and a mask of pixels whose history must not be trusted.
//
// NGX is NVIDIA's runtime that loads DLSS (libnvidia-ngx-dlss.so beside the viewer). Its SDK is fetched by
// tools/fetch_dlss.sh into third_party/dlss/ and never committed (its licence); this header names none of its types,
// so the renderer compiles the same with or without it. Built only when RT_HAVE_DLSS is defined (dlss_ngx.cpp).
#pragma once

#include <vulkan/vulkan.h>

#include <cstdint>
#include <string>
#include <vector>

namespace rt::dlss {

// The Vulkan instance and device extensions NGX needs, to be enabled at creation where the system has them.
std::vector<std::string> requiredInstanceExtensions();
std::vector<std::string> requiredDeviceExtensions();

// One image handed to DLSS.
struct Image {
    VkImage image = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    uint32_t width = 0, height = 0;
    bool written = false;   // DLSS writes it (the output)
};

// Quality modes: the network's tuning for each render share
enum class Quality { Quality, Balanced, Performance, Dlaa };

// The once-per-device NGX runtime and one DLSS feature (remade on a resize or a change of mode).
class Upscaler {
public:
    // Starts NGX on this device. False (and `why` says it) on a non-NVIDIA GPU, an old driver, a missing runtime.
    bool start(VkInstance instance, VkPhysicalDevice physical, VkDevice device, std::string& why);
    bool started() const { return started_; }
    // (Re)makes the DLSS feature for these sizes, recorded into `cmd` (submit it before evaluating)
    bool create(VkCommandBuffer cmd, uint32_t renderW, uint32_t renderH, uint32_t displayW, uint32_t displayH,
                Quality quality, std::string& why);
    bool ready() const { return feature_ != nullptr; }
    struct Frame {
        Image color, depth, motion, bias, output;
        float jitterX = 0.0f, jitterY = 0.0f;   // render pixels, as the camera was moved
        float motionScaleX = 1.0f, motionScaleY = 1.0f;   // to pixels, last frame less this one
        float frameMs = 16.7f;
        bool reset = false;
    };
    // Records the evaluation; the images in the layouts DLSS expects (inputs read-only, output GENERAL)
    bool evaluate(VkCommandBuffer cmd, const Frame& frame);
    void release();    // the feature (device idle first)
    void shutdown();   // the feature and NGX
    ~Upscaler() = default;

private:
    bool started_ = false;
    void* params_ = nullptr;    // NVSDK_NGX_Parameter*
    void* feature_ = nullptr;   // NVSDK_NGX_Handle*
    VkDevice device_ = VK_NULL_HANDLE;
};

}  // namespace rt::dlss
