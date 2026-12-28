#ifndef RAYTRACER_VULKAN_RENDERER_H
#define RAYTRACER_VULKAN_RENDERER_H

#include "../renderer.h"
#include <memory>

namespace engine {

// The Vulkan backend (Linux + Windows) — the second implementation of the
// Renderer seam (ADR-0057). All Vulkan state lives behind a pimpl so this header
// pulls in no Vulkan headers; engine code sees only the backend-neutral Renderer
// interface. See src/renderer/vulkan/AGENTS.md for the design and phase plan.
//
// Phase 0 (current): instance/device/swapchain bring-up and a cleared frame.
// Resource upload and the draw/post pipeline land in later phases; the upload
// and draw entry points here are valid no-ops/stubs until then.
class VulkanRenderer final : public Renderer {
public:
    VulkanRenderer();
    ~VulkanRenderer() override;

    void setWindow(Window* window) override;
    bool initialize(void* windowHandle, int width, int height) override;
    void shutdown() override;
    void resize(int width, int height) override;

    MeshHandle uploadMesh(const RenderMesh& mesh) override;
    PreparedMesh prepareMesh(RenderMesh&& mesh) const override;
    MeshHandle uploadPrepared(PreparedMesh&& mesh) override;
    void removeMesh(MeshHandle handle) override;
    BoundingSphere getMeshBounds(MeshHandle handle) const override;
    TextureHandle uploadTexture(int width, int height, int channels,
                                const uint8_t* data) override;
    TextureHandle uploadTextureSharp(int width, int height, const uint8_t* rgba) override;
    TextureHandle uploadTextureHDR(int width, int height, int channels,
                                   const float* data) override;
    void setEnvironmentMap(TextureHandle equirect) override;
    bool supportsProbeCapture() const override { return true; }
    void setReflectionProbes(const std::vector<ReflectionProbe>& probes) override;
    bool supportsRayQuery() const override;
    void setGlobalIllumination(const GiSettings& settings) override;
    bool giGroundColumns(int box, const Vec3& camera, double& x0, double& z0, double& spacing, int& nx, int& nz) const override;
    void requestGiDump() override;
    void setRoomProbes(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed,
                       const std::vector<RoomProbeGrid>& grids, uint64_t key) override;
    bool giDump(GiProbeDump& out) const override;
    void setGiGround(int box, double x0, double z0, double spacing, int nx, int nz, const std::vector<float>& heights) override;
    void setRayScene(const RayNear& staticNearestFirst, uint64_t staticRevision, const RayNear& moversNearestFirst, float memoryShare,
                     const float rules[7]) override;
    void beginProbeFace(uint32_t probe, int face, const Vec3& eye) override;
    void endProbeFace() override;
    bool measuredSceneLuminance(float& log2Units) const override;
    bool measuredSceneHighlight(float& log2Units) const override;
    bool measuredSceneLights(std::array<float, LuminanceMeter::LIGHT_SHARES.size()>& log2Units) const override;
    void setSkyTables(const float* transmittance, int tw, int th, const float* multiScatter, int mw, int mh) override;
    void setTerrainHorizon(TextureHandle map, float originX, float originZ, float extent,
                           float encodeLo, float encodeHi) override;
    void setCloudMap(TextureHandle map, double originX, double originZ, float extent) override;
    void setTerrainNormalMap(TextureHandle map, float originX, float originZ, float extent, float fadeStart,
                             float fadeEnd) override;
    void setTerrainSurfaceMaps(TextureHandle cover, TextureHandle macro, float originX, float originZ, float extent,
                               float fadeStart, float fadeEnd) override;
    void removeTexture(TextureHandle handle) override;
    void submitUi(const std::vector<UiQuad>& quads) override;
    RenderStats getRenderStats() const override;
    const OcclusionDepth* occlusionDepth() const override;
    int shadowCascades(CascadeFit* out) const override;
    bool rainReach(CascadeFit& out) const override;

    void beginFrame() override;
    void setCamera(const CameraState& camera) override;
    void resetTemporalHistory() override;   // (ADR-0661)
    int upscaleModeRunning() const override;   // (ADR-0665)
    void setLights(const SceneLighting& lighting) override;
    void drawMesh(MeshHandle handle, const Mat4& transform,
                  const RenderMaterial& material) override;
    void drawMeshMoving(MeshHandle handle, const Mat4& transform, const Mat4& prevTransform,
                        const RenderMaterial& material) override;   // (ADR-0662)
    void drawMeshInstancedMoving(MeshHandle handle, const std::vector<Mat4>& transforms,
                                 const std::vector<Mat4>& prevTransforms, const RenderMaterial& material) override;
    bool setPresentSync(bool enabled) override;
    void drawMeshInstanced(MeshHandle handle, const std::vector<Mat4>& transforms,
                           const RenderMaterial& material) override;
    void drawTerrain(MeshHandle handle, const RenderMaterial& material,
                     float morphStart, float morphEnd) override;
    void endFrame() override;
    // the GPU crowd (crowd.comp)
    bool supportsGpuCrowd() const override;
    bool supportsLodBand() const override { return true; }
    bool supportsImpostorViews() const override { return true; }
    bool supportsPhysicalSky() const override { return true; }
    int lightCapacity() const override;
    void setCrowdKinds(const std::vector<CrowdKind>& kinds) override;
    void setCrowdLinks(const std::vector<float>& sixPerLink) override;
    void setCrowdRoutes(const std::vector<uint32_t>& pairs, std::size_t firstChanged) override;
    void setCrowdAgents(const std::vector<CrowdAgent>& agents, const std::vector<uint32_t>& dirty, bool all) override;
    void setCrowdClock(float simSeconds) override;
    void setCrowdPosed(const std::vector<CrowdPosed>& posed, bool newTick) override;
    void setCrowdPosedClock(float tickFraction, float stepFraction, float stepPrevFraction) override;
    void setCrowdClips(const std::vector<float>& frames, const std::vector<CrowdClip>& clips) override;
    void queryRainCover(const std::vector<RainQuery>& nearestFirst) override;   // (ADR-0616)
    std::vector<RainAnswer> rainCoverAnswers() override;
    uint32_t crowdTravellers() const override;
    uint32_t crowdDrawn() const override;

    // Headless frame capture: arm a one-shot PNG of the next composited frame
    // (the control channel's `shot`). Same seam as the Metal backend.
    bool requestFrameDump(const std::string& path) override;
    bool requestSceneCapture(const Vec3& lo, const Vec3& hi, int frames, std::function<void(SceneCapture&&)> done) override;
    std::string memoryReport() const override;

    // Dear ImGui (ADR-0011). No-ops unless RT_ENABLE_IMGUI is defined.
    void initDebugUi(void* windowHandle) override;
    void shutdownDebugUi() override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

}  // namespace engine

#endif
