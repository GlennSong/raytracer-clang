#ifndef RAYTRACER_METAL_RENDERER_H
#define RAYTRACER_METAL_RENDERER_H

#include "../renderer.h"

#ifdef __APPLE__

#ifdef __OBJC__
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>
#endif

namespace engine {

class MetalRenderer : public Renderer {
public:
    MetalRenderer();
    ~MetalRenderer() override;

    bool initialize(void* windowHandle, int width, int height) override;
    void shutdown() override;
    void resize(int width, int height) override;

    MeshHandle uploadMesh(const RenderMesh& mesh) override;
    PreparedMesh prepareMesh(RenderMesh&& mesh) const override;
    MeshHandle uploadPrepared(PreparedMesh&& mesh) override;
    void removeMesh(MeshHandle handle) override;
    BoundingSphere getMeshBounds(MeshHandle handle) const override;
    bool supportsPosedMeshes() const override;
    MeshHandle uploadPosedMesh(const RenderMesh& mesh, const std::vector<VertexWeights>& weights) override;
    void poseMeshes(const std::vector<MeshHandle>& meshes, const std::vector<float>& rows, bool cut) override;
    TextureHandle uploadTexture(int width, int height, int channels,
                                const uint8_t* data) override;
    TextureHandle uploadColorTexture(int width, int height, int channels, const uint8_t* data) override;
    TextureHandle uploadTextureSharp(int width, int height, const uint8_t* rgba) override;
    TextureHandle uploadTextureHDR(int width, int height, int channels,
                                   const float* data) override;
    void removeTexture(TextureHandle handle) override;
    void setEnvironmentMap(TextureHandle equirect) override;
    RenderStats getRenderStats() const override;
    void setInstanceCapacities(uint32_t instances, uint32_t shadow,
                               uint32_t foliage) override;
    float lastGpuFrameMs() const override;
    bool supportsLodBand() const override { return true; }
    bool supportsImpostorViews() const override { return true; }
    bool supportsPhysicalSky() const override;   // (once its passes have built: without them, the classic day)
    void setSkyTables(const float* transmittance, int tw, int th, const float* multiScatter, int mw, int mh) override;
    void setCloudMap(TextureHandle map, double originX, double originZ, float extent) override;
    void resetTemporalHistory() override;
    int upscaleModeRunning() const override;
    bool measuredSceneLuminance(float& log2Units) const override;
    bool measuredSceneHighlight(float& log2Units) const override;
    bool measuredSceneLights(std::array<float, LuminanceMeter::LIGHT_SHARES.size()>& log2Units) const override;
    const OcclusionDepth* occlusionDepth() const override;
    int lightCapacity() const override;
    bool supportsGpuCrowd() const override;
    void setCrowdKinds(const std::vector<CrowdKind>& kinds) override;
    void setCrowdLinks(const std::vector<float>& sixPerLink) override;
    void setCrowdRoutes(const std::vector<uint32_t>& pairs, std::size_t firstChanged) override;
    void setCrowdAgents(const std::vector<CrowdAgent>& agents, const std::vector<uint32_t>& dirty, bool all) override;
    void setCrowdClock(float simSeconds) override;
    void setCrowdPosed(const std::vector<CrowdPosed>& posed, bool newTick) override;
    void setCrowdPosedClock(float tickFraction, float stepFraction, float stepPrevFraction) override;
    void setCrowdClips(const std::vector<float>& frames, const std::vector<CrowdClip>& clips) override;
    uint32_t crowdTravellers() const override;
    uint32_t crowdDrawn() const override;
    bool setPresentSync(bool enabled) override;
    bool requestFrameDump(const std::string& path) override;
    bool requestSceneCapture(const Vec3& lo, const Vec3& hi, int frames, std::function<void(SceneCapture&&)> done) override;

    void submitUi(const std::vector<UiQuad>& quads) override;
    std::string memoryReport() const override;
    int shadowCascades(CascadeFit* out) const override;
    bool rainReach(CascadeFit& out) const override;
    void queryRainCover(const std::vector<RainQuery>& nearestFirst) override;
    std::vector<RainAnswer> rainCoverAnswers() override;

    void beginFrame() override;
    void setCamera(const CameraState& camera) override;
    XrBackend* xrBackend() override;   // visionOS: CompositorServices adapter
    void setXrBaseHint(const Vec3& worldPosition) override;
    void setLights(const SceneLighting& lighting) override;
    void drawMesh(MeshHandle handle, const Mat4& transform,
                  const RenderMaterial& material) override;
    void drawMeshInstanced(MeshHandle handle, const std::vector<Mat4>& transforms,
                           const RenderMaterial& material) override;
    void drawMeshMoving(MeshHandle handle, const Mat4& transform, const Mat4& prevTransform,
                        const RenderMaterial& material) override;
    void drawMeshInstancedMoving(MeshHandle handle, const std::vector<Mat4>& transforms,
                                 const std::vector<Mat4>& prevTransforms, const RenderMaterial& material) override;
    bool supportsRayQuery() const override;
    void setRayScene(const RayNear& staticNearestFirst, uint64_t staticRevision, const RayNear& moversNearestFirst, float memoryShare,
                     const float rules[7]) override;
    void setGlobalIllumination(const GiSettings& settings) override;
    bool giGroundColumns(int box, const Vec3& camera, double& x0, double& z0, double& spacing, int& nx, int& nz) const override;
    void setGiGround(int box, double x0, double z0, double spacing, int nx, int nz, const std::vector<float>& heights) override;
    void setRoomProbes(const std::vector<Vec3>& positions, const std::vector<uint8_t>& placed, const std::vector<RoomProbeGrid>& grids,
                       uint64_t key) override;
    void requestGiDump() override;
    bool giDump(GiProbeDump& out) const override;
    void setReflectionProbes(const std::vector<ReflectionProbe>& probes) override;
    bool supportsProbeCapture() const override;
    void beginProbeFace(uint32_t probe, int face, const Vec3& eye) override;
    void endProbeFace() override;
    void setAtmosphere(const AtmosphereRenderParams& atmosphere) override;
    void drawTerrain(MeshHandle handle, const RenderMaterial& material,
                     float morphStart, float morphEnd) override;
    void setTerrainNormalMap(TextureHandle map, float originX, float originZ, float extent,
                             float fadeStart, float fadeEnd) override;
    void setTerrainHorizon(TextureHandle map, float originX, float originZ, float extent, float encodeLo,
                           float encodeHi) override;
    void setTerrainSurfaceMaps(TextureHandle cover, TextureHandle macro, float originX, float originZ, float extent,
                               float fadeStart, float fadeEnd) override;
    void endFrame() override;

    void initDebugUi(void* windowHandle) override;
    void shutdownDebugUi() override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

}  // namespace engine

#endif // __APPLE__
#endif
