#include "camera_system.h"

#include <cstdio>

#include "../camera/view_distance.h"
#include "../camera/camera_frame.h"   // frameBox (ADR-0359)
#include <cstdlib>
#include <map>
#include "../components.h"
#include "../mesh_builder.h"
#include "../camera_store.h"
#include "teleport_pose.h"      // TeleportRequest: fast travel on re-attach
#include "../../log.h"

#include <cmath>

namespace engine {

void CameraSystem::registerBindings(InputMap& actions) const {
    // Movement: keyboard digital + gamepad sticks/triggers. Gamepad axis signs
    // account for GLFW's convention (stick up and look up are negative).
    actions.bindAxis("cam_forward", KeyCode::W, 1.0);
    actions.bindAxis("cam_forward", KeyCode::S, -1.0);
    actions.bindAxis("cam_forward", GamepadAxis::LeftY, -1.0);

    actions.bindAxis("cam_right", KeyCode::D, 1.0);
    actions.bindAxis("cam_right", KeyCode::A, -1.0);
    actions.bindAxis("cam_right", GamepadAxis::LeftX, 1.0);

    actions.bindAxis("cam_up", KeyCode::E, 1.0);
    actions.bindAxis("cam_up", KeyCode::Q, -1.0);
    actions.bindAxis("cam_up", GamepadAxis::RightTrigger, 1.0);
    actions.bindAxis("cam_up", GamepadAxis::LeftTrigger, -1.0);

    // Look: gamepad right stick (mouse look is folded in separately, from the
    // pointer delta, since it is unbounded rather than a normalized axis).
    actions.bindAxis("cam_look_x", GamepadAxis::RightX, 1.0);
    actions.bindAxis("cam_look_y", GamepadAxis::RightY, -1.0);
    // the view's own movement: a layer over the top (the map) takes it away (ADR-0248)
    for (const char* a : {"cam_forward", "cam_right", "cam_up", "cam_look_x", "cam_look_y"})
        actions.setActionContext(a, InputContext::Camera);

    actions.bindButton("cam_boost", KeyCode::LeftShift);
    actions.bindButton("cam_boost", GamepadButton::LeftBumper);
    actions.bindButton("cam_toggle_projection", KeyCode::P);
    actions.bindButton("cam_toggle_projection", GamepadButton::Start);

    // Placed-camera viewports (docs/virtual-camera-plan.md, Phase 1).
    // Pad X, not Y: Y is the conventional get-in/out-of-car button
    // (VehicleSystem's enter_vehicle), and one press was doing both.
    actions.bindButton("cam_cycle_next", KeyCode::V);
    actions.bindButton("cam_cycle_next", GamepadButton::DpadRight);
    actions.bindButton("cam_cycle_prev", KeyCode::B);
    actions.bindButton("cam_cycle_prev", GamepadButton::DpadLeft);
    actions.bindButton("cam_view_editor", KeyCode::X);
    actions.bindButton("cam_view_editor", KeyCode::Backspace);
    actions.bindButton("cam_view_editor", GamepadButton::DpadDown);

    // Detach the fly camera from whatever pins it (the first-person player in
    // game states) to roam freely — e.g. to place a camera up high.
    actions.bindButton("cam_detach", KeyCode::F);
    actions.bindButton("cam_detach", GamepadButton::RightThumb);
    actions.setActionContext("cam_detach", engine::InputContext::OnFoot);
}

void CameraSystem::onStart(FrameContext& ctx) {
    registerBindings(ctx.actions);
    onPose_ = ctx.events.listen<CameraPoseRequest>([this](const CameraPoseRequest& r) {
        pose_ = r;
        posePending_ = true;
    });
    onDetach_ = ctx.events.listen<CameraDetachRequest>([this](const CameraDetachRequest& r) {
        detachPending_ = r.mode;
    });
    if (ctx.commands != nullptr) {
        frameCmd_ = ctx.commands->bind("frame", "CameraSystem", [this](const ControlCommand& cmd) -> std::string {
            if (cmd.args.empty()) return "err frame <x0 y0 z0 x1 y1 z1> [pitch yaw] | frame lot <recipe> [n] [pitch yaw]";
            std::string line;
            for (const std::string& a : cmd.args) line += (line.empty() ? "" : " ") + a;
            frameStaged_.push_back(line);
            return "ok staged (read frame?)";
        });
        answers_.bind(ctx.commands, "CameraSystem", "frame?");
        answers_.bind(ctx.commands, "CameraSystem", "lots?");
    }

    orbit.target = Vec3(
        ctx.settings.getDouble("orbitTargetX", 0.0),
        ctx.settings.getDouble("orbitTargetY", 1.0),
        ctx.settings.getDouble("orbitTargetZ", 0.0));
    orbit.distance = ctx.settings.getDouble("orbitDistance", 8.0);
    orbit.yaw = ctx.settings.getDouble("orbitYaw", 0.0);
    orbit.pitch = ctx.settings.getDouble("orbitPitch", 25.0);
    orbit.setOrthographic(ctx.settings.getBool("orbitOrtho", false));

    fly.eye = Vec3(
        ctx.settings.getDouble("flyEyeX", 0.0),
        ctx.settings.getDouble("flyEyeY", 1.5),
        ctx.settings.getDouble("flyEyeZ", 8.0));
    fly.yaw = ctx.settings.getDouble("flyYaw", 0.0);
    fly.pitch = ctx.settings.getDouble("flyPitch", 0.0);
    fly.setOrthographic(ctx.settings.getBool("flyOrtho", false));

    flyActive = ctx.settings.getString("cameraMode", "orbit") == "fly";
    active = flyActive ? static_cast<CameraController*>(&fly)
                       : static_cast<CameraController*>(&orbit);

    // Editor-style states opt into buttonless mouse look (the F detach toggle
    // flips it at runtime either way).
    freeLook = ctx.settings.getBool("cameraFreeLook", false);
    detachEnabled = ctx.settings.getBool("cameraDetachEnabled", true);

    // Saved placed cameras (sidecar JSON next to the level; the game state
    // sets the path before systems start). Loaded entities need gizmos here —
    // the store is renderer-free.
    storePath = ctx.settings.getString("cameraStorePath", "");
    if (!storePath.empty()) {
        CameraStore::load(storePath, ctx.world);
        placedCount = static_cast<int>(collectCameras(ctx.world).size());
        ensureGizmos(ctx);
    }
}

CameraInput CameraSystem::gatherInput(FrameContext& ctx) const {
    CameraInput in;
    in.moveForward = ctx.actions.axis("cam_forward");
    in.moveRight = ctx.actions.axis("cam_right");
    in.moveUp = ctx.actions.axis("cam_up");
    in.boost = ctx.actions.held("cam_boost");

    // Fly looks freely when pinned first-person OR detached (freeLook) — no
    // button to hold — but never while the pointer is over a debug panel, so
    // dragging a slider doesn't spin the view.
    bool mouseLook = !ctx.input.uiWantsMouse && !(flyActive && fly.inputSuspended) &&
        (flyActive ? (fly.positionLocked || freeLook || ctx.input.mouseRightDown)
                   : ctx.input.mouseLeftDown);
    // Yaw sign is per MODE: first-person fly look FOLLOWS the mouse (right =
    // turn right, matching the gamepad stick's un-negated convention below),
    // while the edit orbit keeps its grab-the-world drag (drag right = world
    // right = camera orbits left). They shared the orbit sign, so freecam
    // steered backwards — unnoticed while edit orbit was the daily driver.
    Real yawSign = flyActive ? 1.0 : -1.0;
    Real mouseYaw = mouseLook ? yawSign * ctx.input.mouseDeltaX * mouseSensitivity : 0.0;
    Real mousePitch = mouseLook ? -ctx.input.mouseDeltaY * mouseSensitivity : 0.0;

    Real stick = stickLookSpeed * ctx.frameDelta;
    in.lookYawDelta = mouseYaw + ctx.actions.axis("cam_look_x") * stick;
    in.lookPitchDelta = mousePitch + ctx.actions.axis("cam_look_y") * stick;

    in.zoomDelta = (flyActive && fly.inputSuspended) ? 0.0 : ctx.input.scrollDelta;
    return in;
}

void CameraSystem::update(FrameContext& ctx) {
    float aspect = (ctx.framebufferHeight > 0)
        ? static_cast<float>(ctx.framebufferWidth) / ctx.framebufferHeight
        : 1.0f;

    // Far plane follows the world extent (view_distance.h), not a constant.
    Real viewFar = worldViewFar(ctx.world);
    orbit.farPlane = viewFar;
    fly.farPlane = viewFar;
    follow.farPlane = viewFar;

    // A CameraPoseRequest (the socket's `camera`, a teleport with no player;
    // ADR-0253): seed the fly pose and DETACH — a detached freecam wins over
    // the player pin (PlayerSystem early-outs on !positionLocked), so a staged
    // shot frames correctly in play mode too. Taken before the follow
    // early-return below so a command sent while driving isn't lost.
    // FRAMING (ADR-0359): a box, or a grown lot by its recipe, fitted to this view's field of view and aspect
    for (const std::string& line : frameStaged_) {
        std::vector<std::string> a;
        {
            std::size_t i = 0;
            while (i < line.size()) {
                const std::size_t j = line.find(' ', i);
                a.push_back(line.substr(i, j == std::string::npos ? std::string::npos : j - i));
                if (j == std::string::npos) break;
                i = j + 1;
            }
        }
        Vec3 lo, hi;
        bool found = false;
        std::size_t next = 0;
        std::string what;
        if (a[0] == "lot" && a.size() >= 2) {
            int n = 0;
            next = 2;
            if (a.size() >= 3 && a[2].find_first_not_of("0123456789") == std::string::npos) { n = std::atoi(a[2].c_str()); next = 3; }
            int seen = 0;
            ctx.world.each<LotSites>([&](Entity, LotSites& ls) {
                for (const LotSites::Site& s : ls.sites) {
                    if (s.recipe != a[1]) continue;
                    if (seen++ == n) { lo = s.lo; hi = s.hi; found = true; }
                }
            });
            what = a[1] + " " + std::to_string(n) + " of " + std::to_string(seen);
        } else if (a.size() >= 6) {
            double v[6];
            bool ok = true;
            for (int k = 0; k < 6; ++k) { char* e = nullptr; v[k] = std::strtod(a[k].c_str(), &e); ok = ok && e && *e == 0; }
            if (ok) { lo = Vec3(std::min(v[0], v[3]), std::min(v[1], v[4]), std::min(v[2], v[5]));
                      hi = Vec3(std::max(v[0], v[3]), std::max(v[1], v[4]), std::max(v[2], v[5])); found = true; what = "box"; }
            next = 6;
        }
        if (!found) { answers_.set("frame?", "err no such lot or box: " + line); continue; }
        // the look: given, or a three-quarter view from the south-east, down 30 degrees
        Real pitch = -30, yaw = -45;
        if (a.size() >= next + 2) { pitch = std::atof(a[next].c_str()); yaw = std::atof(a[next + 1].c_str()); }
        const CameraState& cam = ctx.view.camera;
        const Real aspect = ctx.framebufferHeight > 0 ? static_cast<Real>(ctx.framebufferWidth) / ctx.framebufferHeight
                                                      : static_cast<Real>(cam.aspectRatio);
        pose_.eye = frameBox(lo, hi, pitch, yaw, cam.fovDegrees, aspect);
        pose_.pitch = pitch;
        pose_.yaw = yaw;
        posePending_ = true;
        char b[256];
        std::snprintf(b, sizeof b, "ok %s box %.1f %.1f %.1f  %.1f %.1f %.1f eye %.1f %.1f %.1f pitch %.0f yaw %.0f", what.c_str(),
                      lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, pose_.eye.x, pose_.eye.y, pose_.eye.z, pitch, yaw);
        answers_.set("frame?", b);
    }
    frameStaged_.clear();
    // `lots?`: every recipe the city grew, with how many (the names `frame lot` takes) -- counted only while somebody
    // is asking (ADR-0589: it was counted every frame, every lot site into a map, whether asked or not)
    if (answers_.secondsSinceAsked() < 5.0) {
        std::map<std::string, int> count;
        ctx.world.each<LotSites>([&](Entity, LotSites& ls) { for (const LotSites::Site& s : ls.sites) ++count[s.recipe]; });
        std::string out;
        for (const auto& [r, n] : count) out += (out.empty() ? "" : " ") + r + "=" + std::to_string(n);
        if (!out.empty()) answers_.set("lots?", out);
    }

    if (posePending_) {
        posePending_ = false;
        fly.eye = pose_.eye;
        fly.pitch = pose_.pitch;
        fly.yaw = pose_.yaw;
        fly.positionLocked = false;
        setActiveController(true);   // the fly camera, not orbit
        activeCamera = Entity{};     // a placed camera would override the pose
        followTarget = Entity{};     // ...and so would the chase rig: the car drives on, watched from here
        ctx.renderer.resetTemporalHistory();   // (a cut: the anti-aliasing's history is of another view, ADR-0661)
    }

    // Chase camera (ADR-0059): while following a vehicle, the view tracks it and
    // the editor controllers / placed cameras are bypassed. A dead target (the
    // car was destroyed) drops the follow back to the normal view.
    if (followTarget.valid() &&
        (!ctx.world.alive(followTarget) || !ctx.world.has<Transform>(followTarget)))
        followTarget = Entity{};
    if (watched_.valid() && !ctx.world.alive(watched_)) watched_ = Entity{};
    if (followTarget != followSeen_ || watching() != watchSeen_) {   // (into or out of a chase rig: a switch, ADR-0661)
        ctx.renderer.resetTemporalHistory();
        followSeen_ = followTarget;
        watchSeen_ = watching();
    }
    if (followTarget.valid() || watching()) {
        ctx.view.playerEye = false;   // (the chase rig: watched from outside)
        // THE CHASE RIG IS EVALUATED IN render(), after this frame's fixed steps and with this frame's
        // interpolation alpha. Here, in Update, the steps have not run yet: the pose it read was a frame old
        // (v x frameDt behind -- 0.8 m at 170 km/h). The view keeps last frame's camera until then.
        return;
    }

    Entity viewBefore = activeCamera;

    // FPS walk vs. free fly (live toggle; default free). Web defaults to walk.
    fly.grounded = ctx.settings.getBool("cameraGrounded", false);

    // Detach/re-attach the fly camera (game states pin it to the player via
    // positionLocked; see PlayerSystem). Detaching switches to fly so the
    // freecam is immediately steerable.
    // The same toggle F drives, reachable from the control channel as
    // `detach on|off|toggle`. Extracted so the fast-travel path can actually be
    // TESTED -- reasoning about it from the code was wrong twice.
    const int detachReq = detachPending_;
    bool detachFired = detachEnabled && ctx.actions.pressed("cam_detach");
    if (detachReq >= 0) {
        detachPending_ = -1;
        const bool wantDetached = detachReq >= 2 ? fly.positionLocked : (detachReq == 1);
        if (wantDetached != !fly.positionLocked) detachFired = true;   // else already there
    }
    if (detachFired) {
        fly.positionLocked = !fly.positionLocked;
        freeLook = !fly.positionLocked;
        if (!fly.positionLocked) {
            flyActive = true;
            active = &fly;
            LOG_INFO << "Camera detached: free-fly (mouse looks, WASD/QE "
                        "moves, F re-attaches)";
        } else {
            // FAST TRAVEL (Glenn: "if I exit out of that mode F just drops me
            // where I moved to instead of back to where I was"). Re-attaching
            // used to snap the view back to wherever the body was left
            // standing, which made the freecam a look-around tool and nothing
            // else. Now the PLAYER comes to the camera.
            //
            // Staged as an ordinary teleport request rather than by writing the
            // transform: TeleportSystem already does the ground snap, resets the
            // fall baseline so arriving does not read as a long drop, and
            // reports through `teleport?`. Two spellings of "move the player"
            // would drift apart.
            if (ctx.settings.getBool("cameraDetachFastTravel", true)) {
                TeleportRequest go;
                go.pose.position = fly.eye;
                go.pose.groundY = true;
                ctx.events.publish(go);
                LOG_INFO << "Camera attached: player moved to the camera ("
                         << fly.eye.x << " " << fly.eye.z << ")";
            } else {
                LOG_INFO << "Camera attached";
            }
        }
    }

    // A destroyed (or stripped) active camera falls back to the editor view —
    // the generation check makes stale handles detectable rather than silent.
    if (activeCamera.valid() &&
        (!ctx.world.alive(activeCamera) ||
         !ctx.world.has<SceneCamera>(activeCamera) ||
         !ctx.world.has<Transform>(activeCamera)))
        activeCamera = Entity{};

    // Placing only makes sense from the editor view, where you just framed the
    // shot; while looking through a placed camera the editor pose is hidden.
    // NO IN-GAME CAMERA PLACEMENT (Glenn, 2026-09-18: "we should get rid of
    // the toggle cam and even place camera"). Placing a scene camera is an
    // EDITOR operation -- the editor and its camera panel call
    // placeCameraAtView directly, so the function stays; only the play-mode C
    // key that dropped one mid-game is gone.

    if (ctx.actions.pressed("cam_cycle_next"))
        activeCamera = cycleCamera(collectCameras(ctx.world), activeCamera, +1);
    if (ctx.actions.pressed("cam_cycle_prev"))
        activeCamera = cycleCamera(collectCameras(ctx.world), activeCamera, -1);
    if (ctx.actions.pressed("cam_view_editor"))
        activeCamera = Entity{};

    // NO TAB CAMERA TOGGLE. It flipped play mode between the player-pinned fly
    // camera and a free orbit, which in a game state just unhooked the view
    // from the player -- a mode with no use and no way to tell you were in it.
    // F already covers "look around freely" (detach), and lands you where you
    // flew to.
    if (ctx.actions.pressed("cam_toggle_projection"))
        active->setOrthographic(!active->isOrthographic());

    if (viewBefore != activeCamera) {
        ctx.renderer.resetTemporalHistory();   // (another camera: a cut, ADR-0661)
        if (activeCamera.valid())
            LOG_INFO << "Viewport: " << ctx.world.get<SceneCamera>(activeCamera)->name;
        else
            LOG_INFO << "Viewport: editor (" << (flyActive ? "fly" : "orbit") << ")";
    }

    if (activeCamera.valid()) {
        // Stationary by design: the controllers receive no input, the view is
        // rebuilt from the entity each frame so external Transform writes
        // (inspector, future pose sources) show up immediately.
        ctx.view.camera = sceneCameraState(*ctx.world.get<Transform>(activeCamera),
                                           *ctx.world.get<SceneCamera>(activeCamera),
                                           aspect);
        // A placed camera's lens predates the level's world extent; the clip
        // plane is render policy, not optics, so it widens with the world.
        ctx.view.camera.farPlane =
            std::max(ctx.view.camera.farPlane, static_cast<float>(viewFar));
    } else {
        active->update(gatherInput(ctx), ctx.frameDelta);
        ctx.view.camera = active->cameraState(aspect);
    }
    ctx.view.activeCameraEntity = activeCamera;
    ctx.view.playerEye = viewIsPlayerEye(activeCamera.valid(), false, active == &fly, fly.positionLocked);
}

Entity CameraSystem::placeCameraAtView(FrameContext& ctx) {
    float aspect = (ctx.framebufferHeight > 0)
        ? static_cast<float>(ctx.framebufferWidth) / ctx.framebufferHeight
        : 1.0f;
    return placeCamera(ctx, aspect);
}

Entity CameraSystem::placeCamera(FrameContext& ctx, float aspect) {
    // Adopt the exact editor framing: position from the view, orientation from
    // its forward vector (roll-free, like the controllers themselves).
    CameraState view = active->cameraState(aspect);
    Transform transform;
    transform.position = view.position;
    transform.orientation = orientationFromForward(view.target - view.position);

    Entity entity = ctx.world.create();
    ctx.world.add<Transform>(entity, transform);
    ctx.world.add<PrevTransform>(entity, {transform});

    SceneCamera camera;
    camera.name = "Camera " + std::to_string(++placedCount);
    ctx.world.add<SceneCamera>(entity, camera);
    ensureGizmos(ctx);

    LOG_INFO << "Placed " << camera.name << " at (" << transform.position.x
             << ", " << transform.position.y << ", " << transform.position.z
             << ") — V/B cycle viewports, X returns to the editor";
    return entity;
}

// Camera-body gizmo: a box with a cone "lens" on the front face, so which way
// a placed camera points reads at a glance. MeshBuilder's cone points +Y;
// rotate it onto -Z (the camera's forward) and seat its base on the box front.
static RenderMesh cameraGizmoMesh() {
    RenderMesh body = MeshBuilder::box(Vec3(0.22, 0.28, 0.4));
    RenderMesh snout = MeshBuilder::cone(0.1f, 0.18f);

    for (Vertex& v : snout.vertices) {
        // +Y -> -Z is (x, y, z) -> (x, z, -y); base lands at z = -0.2.
        v.position = Vec3(v.position.x, v.position.z, -v.position.y - 0.29);
        v.normal = Vec3(v.normal.x, v.normal.z, -v.normal.y);
        v.tangent = Vec3(v.tangent.x, v.tangent.z, -v.tangent.y);
    }
    MeshBuilder::append(body, snout);
    return body;
}

namespace {
// AN ENTITY's POSE AS IT IS DRAWN this frame: INTERPOLATED, not the raw fixed-step Transform -- renderables draw at
// lerp(prev, t, alpha) (render_system), so a camera targeting the raw pose advances in ~23 cm physics-step quanta at
// speed while the world glides ("the frame seems to stutter a lot"). Its heading about Y in the FlyCamera yaw
// convention (yaw 0 looks down -Z). False: no such entity, or it has no Transform.
bool drawnPose(World& world, Entity e, Real alpha, Vec3& pos, Real& yawDeg) {
    if (!world.alive(e)) return false;
    const Transform* t = world.get<Transform>(e);
    if (!t) return false;
    Transform pose = *t;
    if (const PrevTransform* prev = world.get<PrevTransform>(e)) pose = lerp(prev->value, *t, alpha);
    const Vec3 fwd = pose.orientation.rotate(Vec3(0, 0, 1));
    pos = pose.position;
    yawDeg = radiansToDegrees(std::atan2(fwd.x, -fwd.z));
    return true;
}
}  // namespace

void CameraSystem::chase(FrameContext& ctx, FollowCameraController& rig, const Vec3& pos, Real yawDeg) {
    const float aspect = (ctx.framebufferHeight > 0)
                             ? static_cast<float>(ctx.framebufferWidth) / static_cast<float>(ctx.framebufferHeight)
                             : 16.0f / 9.0f;
    rig.farPlane = follow.farPlane;
    rig.setTarget(pos, yawDeg);
    rig.update(gatherInput(ctx), ctx.frameDelta);
    ctx.view.camera = rig.cameraState(aspect);
    ctx.view.activeCameraEntity = Entity{};
    ctx.view.playerEye = false;
}

void CameraSystem::render(FrameContext& ctx) {
    Vec3 pos;
    Real yawDeg = 0;
    // someone watched wins over the player's own car
    if (watchedPose_) {
        chase(ctx, watch_, watchPos_, watchYaw_);
        return;
    }
    if (watched_.valid()) {
        if (drawnPose(ctx.world, watched_, ctx.interpolation, pos, yawDeg)) {
            chase(ctx, watch_, pos, yawDeg);
            return;
        }
        watched_ = Entity{};
    }
    if (!followTarget.valid()) return;
    if (!drawnPose(ctx.world, followTarget, ctx.interpolation, pos, yawDeg)) {
        followTarget = Entity{};
        return;
    }
    chase(ctx, follow, pos, yawDeg);
}

void CameraSystem::ensureGizmos(FrameContext& ctx) {
    std::vector<Entity> missing;
    ctx.world.each<Transform, SceneCamera>(
        [&](Entity e, Transform&, SceneCamera& cam) {
            if (cam.showGizmo && !ctx.world.has<Renderable>(e))
                missing.push_back(e);
        });
    if (missing.empty()) return;

    if (!gizmoMesh.valid())
        gizmoMesh = ctx.renderer.uploadMesh(cameraGizmoMesh());
    if (!gizmoMesh.valid()) return;

    for (Entity e : missing) {
        Renderable gizmo;
        gizmo.mesh = gizmoMesh;
        gizmo.material.albedo = Vec3(0.35, 0.35, 0.4);
        gizmo.material.metallic = 0.7f;
        gizmo.material.roughness = 0.35f;
        ctx.world.add<Renderable>(e, gizmo);
    }
}

void CameraSystem::onStop(FrameContext& ctx) {
    if (!storePath.empty()) CameraStore::save(storePath, ctx.world);

    ctx.settings.setDouble("orbitTargetX", orbit.target.x);
    ctx.settings.setDouble("orbitTargetY", orbit.target.y);
    ctx.settings.setDouble("orbitTargetZ", orbit.target.z);
    ctx.settings.setDouble("orbitDistance", orbit.distance);
    ctx.settings.setDouble("orbitYaw", orbit.yaw);
    ctx.settings.setDouble("orbitPitch", orbit.pitch);
    ctx.settings.setBool("orbitOrtho", orbit.isOrthographic());

    ctx.settings.setDouble("flyEyeX", fly.eye.x);
    ctx.settings.setDouble("flyEyeY", fly.eye.y);
    ctx.settings.setDouble("flyEyeZ", fly.eye.z);
    ctx.settings.setDouble("flyYaw", fly.yaw);
    ctx.settings.setDouble("flyPitch", fly.pitch);
    ctx.settings.setBool("flyOrtho", fly.isOrthographic());

    ctx.settings.setString("cameraMode", flyActive ? "fly" : "orbit");
}

}  // namespace engine

