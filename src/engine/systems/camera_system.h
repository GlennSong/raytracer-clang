#ifndef RAYTRACER_ENGINE_CAMERA_SYSTEM_H
#define RAYTRACER_ENGINE_CAMERA_SYSTEM_H

#include "../system.h"
#include "../camera/orbit_camera_controller.h"
#include "../camera/fly_camera_controller.h"
#include "../camera/follow_camera_controller.h"
#include "../camera/scene_camera.h"
#include "../properties.h"
#include "../control/control_commands.h"

namespace engine {

// CameraPoseRequest (ADR-0253): put the free camera at a pose and detach it from the player (it then wins even in
// play mode). The socket's `camera` and a teleport with no player publish it.
struct CameraPoseRequest {
    Vec3 eye;
    Real pitch = 0, yaw = 0;   // degrees; yaw 0 looks toward -Z
};
inline void describeProperties(CameraPoseRequest& r, PropertyVisitor& v) {
    v.field(FieldMeta("eye").units("m"), r.eye);
    v.field(FieldMeta("pitch").units("deg"), r.pitch);
    v.field(FieldMeta("yaw").units("deg"), r.yaw);
}
// IS THE VIEW THE PLAYER'S OWN EYE (RenderView::playerEye, #388): only the fly camera pinned to the player, with no
// placed camera and no chase rig over it. A detached free camera -- the F key, the socket's `camera`, a staged shot --
// is not, wherever it stands (it may stand at the player's head).
inline bool viewIsPlayerEye(bool placedCamera, bool chasing, bool flyActive, bool pinnedToPlayer) {
    return !placedCamera && !chasing && flyActive && pinnedToPlayer;
}

// CameraDetachRequest: the F key's toggle, from outside. mode 1 = detach, 0 = re-attach (the player comes to the
// camera), 2 = toggle.
struct CameraDetachRequest {
    int mode = 2;
};
inline void describeProperties(CameraDetachRequest& r, PropertyVisitor& v) {
    v.field(FieldMeta("mode").range(0, 2), r.mode);
}

// Drives the active camera controller from the action layer (keyboard, mouse,
// and gamepad) each frame and publishes the resulting view into the RenderView.
// Holds both an orbit and a fly controller and toggles between them at runtime
// (ROADMAP 2.2). Loads/saves pose and mode via Settings.
//
// Also the view selector for placed SceneCamera entities
// (docs/virtual-camera-plan.md): C spawns a camera at the current editor view,
// V/B cycle editor -> cam1 -> ... -> editor, Backspace (or Tab) returns to the
// editor. While a placed camera is active the controllers receive no input —
// placed cameras are stationary.
class CameraSystem : public System {
public:
    void onStart(FrameContext& ctx) override;
    void update(FrameContext& ctx) override;
    void render(FrameContext& ctx) override;   // the chase rig, after the fixed steps
    void onStop(FrameContext& ctx) override;

    FlyCameraController& flyController() { return fly; }
    // City Planner presets (P7.3): the ORBIT controller is the ortho-capable
    // plan-view camera (its orthoHeight scales with distance; fly-ortho is a
    // fixed ~10 m and unusable for plan views), and setActiveController is
    // the programmatic twin of the Tab toggle so presets can switch between
    // orbit plan views and the free fly camera. Inline, like everything the
    // bridge calls.
    OrbitCameraController& orbitController() { return orbit; }
    void setActiveController(bool flyOn) {
        flyActive = flyOn;
        active = flyOn ? static_cast<CameraController*>(&fly)
                       : static_cast<CameraController*>(&orbit);
    }
    bool flyControllerActive() const { return flyActive; }
    Entity activeSceneCamera() const { return activeCamera; }

    // Chase-camera control (ADR-0059): while a target is set, the view follows it
    // (third-person), overriding the editor controllers and placed cameras. Used
    // by VehicleSystem on vehicle enter/exit.
    void setFollowTarget(Entity target) { followTarget = target; }
    void clearFollowTarget() { followTarget = Entity{}; }
    // How far behind and how high the chase sits: a car's 8 m / 1.2 m, a bike's closer (ADR-0235).
    void setFollowFraming(Real distance, Real aimHeight) {
        follow.distance = distance;
        follow.targetHeight = aimHeight;
    }
    Entity followingEntity() const { return followTarget; }

    // WATCHING SOMEONE ELSE (ADR-0717): the same chase rig as the player's car -- drag or the stick swings round them,
    // scroll zooms, the swing kept relative to their heading -- on a target that is not the player's. It wins over the
    // player's own chase while it is set. A target is an entity (a car: drawn at its interpolated pose, as the player's
    // car is) or, for one with no entity of its own (a person in the crowd), a pose fed every frame. Its rig is its own:
    // watching someone never moves the player's chase arm, and a new target starts behind them.
    void watchEntity(Entity e) {
        if (e != watched_ || watchedPose_) watch_.orbitYaw = 0;
        watched_ = e;
        watchedPose_ = false;
    }
    void watchPose(const Vec3& position, Real headingDegrees) {
        if (!watchedPose_) watch_.orbitYaw = 0;
        watched_ = Entity{};
        watchedPose_ = true;
        watchPos_ = position;
        watchYaw_ = headingDegrees;
    }
    void stopWatching() {
        watched_ = Entity{};
        watchedPose_ = false;
    }
    bool watching() const { return watched_.valid() || watchedPose_; }
    // How the watch frames what it follows: the arm (and its zoom range), the aim's height above the target, the tilt.
    void setWatchFraming(Real distance, Real minDistance, Real maxDistance, Real aimHeight, Real pitch) {
        watch_.distance = distance;
        watch_.minDistance = minDistance;
        watch_.maxDistance = maxDistance;
        watch_.targetHeight = aimHeight;
        watch_.orbitPitch = pitch;
    }

    // For the camera panel (and future pose sources): request a view switch
    // (validity is re-checked next update; an invalid handle means the editor)
    // and place a camera at the current editor framing.
    void setActiveSceneCamera(Entity camera) { activeCamera = camera; }
    Entity placeCameraAtView(FrameContext& ctx);

private:
    EventBus::Subscription onPose_, onDetach_;
    bool posePending_ = false;
    CameraPoseRequest pose_;
    // FRAMING (ADR-0359, camera/camera_frame.h): `frame <x0 y0 z0 x1 y1 z1> [pitch yaw]` and `frame lot <recipe> [n]
    // [pitch yaw]` put the fly camera where the box fills the view; `lots? [recipe]` lists the grown lots to frame
    ControlCommands::Binding frameCmd_;
    ControlAnswers answers_;
    std::vector<std::string> frameStaged_;
    std::string lotsAsked_;
    bool lotsPending_ = false;
    int detachPending_ = -1;   // a CameraDetachRequest's mode, until update takes it
    void registerBindings(InputMap& actions) const;
    CameraInput gatherInput(FrameContext& ctx) const;
    Entity placeCamera(FrameContext& ctx, float aspect);
    void ensureGizmos(FrameContext& ctx);

    OrbitCameraController orbit;
    FlyCameraController fly;
    FollowCameraController follow;
    Entity followTarget;        // valid => chase this entity (vehicle), overrides all
    Entity followSeen_;         // ...as it was last update: a change is a camera switch (the TAA history goes, ADR-0661)
    // the watch (watchEntity / watchPose): its own rig of the same kind
    FollowCameraController watch_;
    Entity watched_;
    bool watchedPose_ = false;
    Vec3 watchPos_;
    Real watchYaw_ = 0;
    bool watchSeen_ = false;    // watching as of last update (a change is a camera switch)
    // the chase: put `rig` on a target at `pos` heading `yawDeg`, with this frame's look and zoom, into the view
    void chase(FrameContext& ctx, FollowCameraController& rig, const Vec3& pos, Real yawDeg);
    CameraController* active = &orbit;
    bool flyActive = false;
    bool freeLook = false;      // detached freecam: mouse looks without a button
    bool detachEnabled = true;  // editor states repurpose F (frame selected)

    Entity activeCamera;        // invalid => the editor controllers drive the view
    MeshHandle gizmoMesh;       // camera-body mesh, uploaded on first placement
    int placedCount = 0;        // for default names ("Camera 1", ...)
    std::string storePath;      // camera persistence sidecar; empty = no store

    Real mouseSensitivity = 0.3;   // degrees per pixel
    Real stickLookSpeed = 120.0;   // degrees/sec at full stick deflection
};


}  // namespace engine

#endif
