#include "player_arms_system.h"

#include "../asset_manager.h"
#include "../components.h"
#include "../../log.h"
#include "../interaction.h"   // Seated
#include "../mesh_builder.h"
#include "../player_pose.h"
#include "../player/tools.h"
#include "../wrist_watch.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace engine {

namespace {

constexpr Real kOut = -100000.0;  // stowed: far below the world, like the gun viewmodel

// local +Z along `dir`, +Y toward `up`
Quat facing(const Vec3& dir, const Vec3& up) {
    const Vec3 f = normalize(dir);
    Vec3 r = cross(up, f);
    r = r.length() < 1e-4 ? Vec3(1, 0, 0) : normalize(r);
    const Vec3 u = cross(f, r);
    Mat4 m;
    m.m[0][0] = r.x; m.m[1][0] = r.y; m.m[2][0] = r.z;
    m.m[0][1] = u.x; m.m[1][1] = u.y; m.m[2][1] = u.z;
    m.m[0][2] = f.x; m.m[1][2] = f.y; m.m[2][2] = f.z;
    return Quat::fromRotationMatrix(m);
}

// THE CANOPY: seven cells on an arc, red and white, 4.2 m span, 1.6 m chord; local +z ahead, +x right, the
// top of the arc at the origin.
RenderMesh buildCanopy() {
    RenderMesh m;
    constexpr int kCells = 7;
    constexpr Real kRadius = 3.0, kSpread = 1.4;   // the arc's radius and the angle (rad) it spans
    for (int i = 0; i < kCells; ++i) {
        const Real a = -kSpread / 2 + kSpread * (i + 0.5) / kCells;
        RenderMesh cell = MeshBuilder::box(Vec3(kRadius * kSpread / kCells * 1.02, 0.22, 1.6));
        MeshBuilder::paint(cell, i % 2 ? Vec3(0.92, 0.92, 0.9) : Vec3(0.85, 0.12, 0.1));
        Transform tf;
        tf.position = Vec3(kRadius * std::sin(a), kRadius * std::cos(a) - kRadius, 0);
        tf.orientation = Quat::fromAxisAngle(Vec3(0, 0, 1), -a);
        MeshBuilder::appendTransformed(m, cell, tf.matrix());
    }
    return m;
}

// One arm's front crawl at phase 0..1, camera space with +x outward: keyframes eased between.
Vec3 crawl(Real phase) {
    struct Key { Real at; Vec3 p; };
    static const Key keys[] = {
        {0.00, Vec3(0.17, -0.04, 0.48)},   // the hand goes in, ahead
        {0.30, Vec3(0.13, -0.08, 0.72)},   // stretched out straight in front
        {0.45, Vec3(0.17, -0.24, 0.58)},   // the catch
        {0.62, Vec3(0.24, -0.55, 0.12)},   // the pull, down and back past the hip: out of sight
        {0.82, Vec3(0.42, 0.02, 0.18)},    // over the top, out to the side
        {1.00, Vec3(0.17, -0.04, 0.48)},
    };
    for (int i = 0; i + 1 < 6; ++i)
        if (phase <= keys[i + 1].at) {
            Real t = (phase - keys[i].at) / (keys[i + 1].at - keys[i].at);
            t = t * t * (3 - 2 * t);
            return keys[i].p + (keys[i + 1].p - keys[i].p) * t;
        }
    return keys[0].p;
}

}  // namespace

void PlayerArmsSystem::update(FrameContext& ctx) {
    World& world = ctx.world;
    Entity player;
    world.each<Transform, CharacterController, ControlledBy>(
        [&](Entity e, Transform&, CharacterController&, ControlledBy&) {
            if (!player.valid()) player = e;
        });
    const PlayerPose* pose = player.valid() ? world.get<PlayerPose>(player) : nullptr;
    // ...and only while the view IS the player's eye (#388): the camera pinned to the player (RenderView::playerEye,
    // CameraSystem) -- a free camera, a `camera` pose, a scripted shot, a spectate view are not, even standing at the
    // player's head (the Cornell reference shots drew the arms over the floor) -- and near the body (a teleport's frame)
    const Transform* body = player.valid() ? world.get<Transform>(player) : nullptr;
    const bool atEye = ctx.view.playerEye && body && (ctx.view.camera.position - body->position).length() < 1.2;
    const bool visible = pose && atEye && pose->mode != PlayerPose::Mode::Hidden && !ctx.xr.active &&
                         !ctx.settings.getBool("playerThirdPerson", false) && !world.has<InVehicle>(player) &&
                         !world.has<Seated>(player) && !ctx.view.activeCameraEntity.valid();

    if (!made_) {
        if (!pose) return;
        const MeshHandle box = ctx.assets.acquireMesh(MeshBuilder::box(Vec3(1, 1, 1)), "player:arm_block");
        const MeshHandle canopy = ctx.assets.acquireMesh(buildCanopy(), "player:canopy");
        if (!kit_.make(anim::peopleKit(), anim::peopleKit().player)) LOG_WARN << "[player] no kit person: no arms in first person";
        for (Entity& arm : arm_) {
            arm = world.create();
            Transform away;
            away.position = Vec3(0, kOut, 0);
            world.add<Transform>(arm, away);
            world.add<PrevTransform>(arm, PrevTransform{away});
            Renderable r;
            r.material.albedo = Vec3(1, 1, 1);   // (the person's colours are in the vertices)
            r.material.roughness = 0.9f;
            r.material.metallic = 0.0f;
            r.material.opacity = 1.0f;
            r.drawClass = DrawClass::SimBody;   // (no cover in the rain map, #377 review 2)
            world.add<Renderable>(arm, r);
        }
        for (int i = 0; i < kParts; ++i) {
            parts_[i] = world.create();
            Transform away;
            away.position = Vec3(0, kOut, 0);
            world.add<Transform>(parts_[i], away);
            world.add<PrevTransform>(parts_[i], PrevTransform{away});
            Renderable r;
            r.mesh = i == kCanopy ? canopy : box;
            r.material.albedo = i < kCanopy ? Vec3(0.95, 0.45, 0.08) : i == kCanopy ? Vec3(1, 1, 1)
                              : i == kHook ? Vec3(0.25, 0.25, 0.27) : i == kWatchCase ? Vec3(0.06, 0.06, 0.07)
                              : i == kWatchStrap ? Vec3(0.03, 0.03, 0.03) : Vec3(0.15, 0.15, 0.17);
            if (i == kWatchCase) {   // the watch's case: a little sheen
                r.material.roughness = 0.35f;
                r.material.metallic = 0.6f;
            }
            if (i != kWatchCase) {
                r.material.roughness = 0.85f;
                r.material.metallic = 0.0f;
            }
            r.material.opacity = 1.0f;
            r.drawClass = DrawClass::SimBody;   // (no cover in the rain map, #377 review 2)
            world.add<Renderable>(parts_[i], r);
        }
        for (Entity& seg : rope_) {
            seg = world.create();
            Transform away;
            away.position = Vec3(0, kOut, 0);
            world.add<Transform>(seg, away);
            world.add<PrevTransform>(seg, PrevTransform{away});
            Renderable r;
            r.mesh = box;
            r.material.albedo = Vec3(0.9, 0.85, 0.7);   // a pale braided line
            r.material.roughness = 0.9f;
            r.material.metallic = 0.0f;
            r.material.opacity = 1.0f;
            r.drawClass = DrawClass::SimBody;   // (no cover in the rain map, #377 review 2)
            world.add<Renderable>(seg, r);
        }
        made_ = true;
    }
    auto place = [&](int i, const Vec3& at, const Quat& q, const Vec3& scale) {
        Transform* t = world.get<Transform>(parts_[i]);
        PrevTransform* p = world.get<PrevTransform>(parts_[i]);
        if (!t) return;
        t->position = at;
        t->orientation = q;
        t->scale = scale;
        if (p) p->value = *t;   // glued to the view: no interpolation smear
    };
    // THE CANOPY and its lines, in either view: over the body along its heading, the lines down to the hands
    // (first person, on the toggles) or the shoulders
    auto drawCanopy = [&](bool armsDrawn) {
        const bool on = pose && body && pose->mode == PlayerPose::Mode::Parachute;
        if (!on) {
            if (canopyShown_)
                for (int i = kCanopy; i < kHook; ++i) place(i, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
            canopyShown_ = false;
            return;
        }
        canopyShown_ = true;
        const Real open = std::clamp(pose->canopyOpen, Real(0), Real(1));
        const Vec3 h = pose->canopyHeading;
        const Vec3 side(-h.z, 0, h.x);   // the canopy's right
        const Vec3 top = body->position + Vec3(0, 1.2 + 2.6 * open, 0);
        const Quat q = facing(h, Vec3(0, 1, 0));
        place(kCanopy, top, q, Vec3(0.15 + 0.85 * open, 0.4 + 0.6 * open, 0.3 + 0.7 * open));
        const Vec3 shoulderL = body->position + Vec3(0, 0.5, 0) - side * 0.2;
        const Vec3 shoulderR = body->position + Vec3(0, 0.5, 0) + side * 0.2;
        const bool hands = pose->handsDrawn;   // (third person: the body's own hands, on the toggles)
        const Vec3 from[2] = {armsDrawn ? handWorld_[0] : hands ? pose->drawnHand[0] : shoulderL,
                              armsDrawn ? handWorld_[1] : hands ? pose->drawnHand[1] : shoulderR};
        const Real span = 2.0 * open + 0.2, droop = -0.75 * open;
        for (int j = 0; j < 4; ++j) {
            const int k = j < 2 ? 0 : 1;
            const Real sx = k == 0 ? -1.0 : 1.0;
            const Vec3 end = top + side * (sx * span) + Vec3(0, droop, 0) + h * ((j % 2 ? -0.6 : 0.6) * open);
            Vec3 d = end - from[k];
            const Real len = std::max(d.length(), Real(0.01));
            d = d * (1.0 / len);
            place(kLine + j, from[k] + d * (len * 0.5), facing(d, Vec3(0, 1, 0)), Vec3(0.012, 0.012, len));
        }
    };
    // THE ROPE, in either view: the chain PlayerSystem steps (engine/rope_line.h), its hand end moved onto the hand as
    // drawn -- the right hand in first person, the body's own in third (PlayerPose::drawnHand) -- the move fading out along
    // it so the far end stays where the hook is. The hook itself is a dark block on the end.
    auto drawRope = [&](bool armsDrawn) {
        const int n = pose ? pose->ropePoints : 0;
        const bool on = pose && body && n >= 2 && !world.has<InVehicle>(player);
        if (!on) {
            if (ropeShown_) {
                place(kHook, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
                for (Entity seg : rope_)
                    if (Transform* st = world.get<Transform>(seg)) {
                        st->position = Vec3(0, kOut, 0);
                        if (PrevTransform* sp = world.get<PrevTransform>(seg)) sp->value = *st;
                    }
            }
            ropeShown_ = false;
            return;
        }
        ropeShown_ = true;
        const Vec3 from = armsDrawn ? handWorld_[1] : pose->handsDrawn ? pose->drawnHand[1] : pose->rope[0];
        const Vec3 shift = from - pose->rope[0];
        Vec3 pts[PlayerPose::kRopePoints];
        for (int i = 0; i < n; ++i) {
            const Real w = 1.0 - static_cast<Real>(i) / (n - 1);
            pts[i] = pose->rope[i] + shift * (w * w);
        }
        for (int i = 0; i + 1 < PlayerPose::kRopePoints; ++i) {
            Transform* st = world.get<Transform>(rope_[i]);
            PrevTransform* sp = world.get<PrevTransform>(rope_[i]);
            if (!st) continue;
            if (i + 1 >= n) {
                st->position = Vec3(0, kOut, 0);
            } else {
                Vec3 d = pts[i + 1] - pts[i];
                const Real len = d.length();
                d = len > 1e-5 ? d * (1.0 / len) : Vec3(0, 1, 0);
                st->position = (pts[i] + pts[i + 1]) * 0.5;
                st->orientation = facing(d, std::fabs(d.y) > 0.95 ? Vec3(1, 0, 0) : Vec3(0, 1, 0));
                st->scale = Vec3(0.02, 0.02, len + 0.01);   // a hair long, so the joints don't gap
            }
            if (sp) sp->value = *st;
        }
        const Vec3 tip = pts[n - 1], before = pts[n - 2];
        const Vec3 td = tip - before;
        place(kHook, tip, facing(td.length() > 1e-5 ? td : Vec3(0, 0, 1), Vec3(0, 1, 0)), Vec3(0.07, 0.07, 0.12));
    };
    WristWatch* watch = player.valid() ? world.get<WristWatch>(player) : nullptr;
    if (watch) watch->faceShown = false;
    auto hideWatch = [&]() {
        if (!watchShown_) return;
        place(kWatchCase, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
        place(kWatchStrap, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
        watchShown_ = false;
    };
    if (!visible) {
        hideWatch();
        if (shown_) {
            for (int i = kWing; i < kCanopy; ++i) place(i, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
            for (Entity arm : arm_)
                if (Transform* t = world.get<Transform>(arm)) {
                    t->position = Vec3(0, kOut, 0);
                    if (PrevTransform* pt = world.get<PrevTransform>(arm)) pt->value = *t;
                }
        }
        shown_ = false;
        haveLocal_ = false;
        drawCanopy(false);
        drawRope(false);
        return;
    }
    shown_ = true;


    const CameraState& cam = ctx.view.camera;
    const Vec3 eye = cam.position;
    const Vec3 fwd = normalize(cam.target - cam.position);
    Vec3 right = cross(fwd, Vec3(0, 1, 0));
    right = right.length() < 1e-4 ? Vec3(1, 0, 0) : normalize(right);
    const Vec3 up = cross(right, fwd);
    auto toLocal = [&](const Vec3& w) {
        const Vec3 d = w - eye;
        return Vec3(dot(d, right), dot(d, up), dot(d, fwd));
    };
    auto toWorld = [&](const Vec3& l) { return eye + right * l.x + up * l.y + fwd * l.z; };

    const Real dt = std::clamp(static_cast<Real>(ctx.frameDelta), Real(0), Real(0.1));
    const CharacterController* cc = world.get<CharacterController>(player);
    const Real bodyScale = cc ? (cc->halfHeight + cc->radius) / BlockBody::kHalfHeight : 1.0;
    const bool held = pose->mode == PlayerPose::Mode::Mantle || pose->mode == PlayerPose::Mode::Climb ||
                      pose->mode == PlayerPose::Mode::Ladder || pose->mode == PlayerPose::Mode::Grapple ||
                      pose->mode == PlayerPose::Mode::PlaySwing || pose->mode == PlayerPose::Mode::Bars ||
                      (pose->mode == PlayerPose::Mode::Board && pose->board == 1);
    // THE GUN, where gun.lua's viewmodel puts it: 0.35 ahead of the eye, 0.18 right, 0.18 down, barrel along
    // the view. The hands go on it: the right on the grip, the left under the barrel.
    const bool gun = pose->tool == slotOf(Tool::Gun) && pose->handsFree >= 2;
    // THE WATCH RAISED: the left wrist brought up in front of the face, the back of it toward the eye (the gun's
    // support hand comes off the barrel to look)
    const Real raise = watch ? std::clamp(watch->raise, Real(0), Real(1)) : 0;
    const Real lift = raise * raise * (3.0 - 2.0 * raise);
    Vec3 gunGrip[2];
    if (gun) {
        const Vec3 at = eye + fwd * 0.35 + right * 0.18 + Vec3(0, -0.18, 0);
        const Vec3 gf = fwd;
        Vec3 gr = cross(Vec3(0, 1, 0), gf);
        gr = gr.length() < 1e-4 ? Vec3(1, 0, 0) : normalize(gr);
        const Vec3 gu = cross(gf, gr);
        gunGrip[0] = toLocal(at + gu * -0.03 + gf * 0.3 + gr * -0.02);    // left: cupping the barrel, past the receiver
        gunGrip[1] = toLocal(at + gu * -0.15 + gf * -0.11);                 // right: on the grip
    }
    for (int k = 0; k < 2; ++k) {
        const Real s = k == 0 ? -1.0 : 1.0;   // left, right
        Vec3 want;
        switch (pose->mode) {
            case PlayerPose::Mode::Mantle:
            case PlayerPose::Mode::Climb:
            case PlayerPose::Mode::PlaySwing:
            case PlayerPose::Mode::Bars:
            case PlayerPose::Mode::Ladder: {
                Vec3 grip = toLocal(k == 0 ? pose->handL : pose->handR);
                if (pose->mode == PlayerPose::Mode::Mantle && pose->progress > 0.75) {
                    // over the top: the hands push down and come away
                    const Real e = (pose->progress - 0.75) / 0.25;
                    grip = grip + (Vec3(s * 0.22, -0.5, 0.35) - grip) * e;
                }
                want = grip;
                break;
            }
            case PlayerPose::Mode::Swim: {
                // THE CRAWL, half a stroke apart (Glenn: "those arms make it look like you're going backwards ...
                // the arm should extend out"): what you see is the arm coming over from the side, going in ahead
                // and stretching out straight in front; the pull that drives you happens below the view.
                // Treading water (still), the hands scull low in front instead, sweeping out and in.
                const Real p = pose->swimPhase + (k == 0 ? 0.0 : 0.5);
                Vec3 stroke = crawl(p - std::floor(p));
                stroke.x *= s;
                const Real sc = std::sin(pose->swimClock * 6.2831853 * 1.1 + (k ? 3.14159 : 0.0));
                const Vec3 scull(s * (0.26 + 0.07 * sc), -0.34, 0.36 + 0.04 * std::cos(pose->swimClock * 6.9115));
                const Real L = std::clamp(pose->swimStroke, Real(0), Real(1));
                want = scull + (stroke - scull) * L;
                break;
            }
            case PlayerPose::Mode::Air:
                want = Vec3(s * 0.3, -0.16, 0.45);   // out for balance
                break;
            case PlayerPose::Mode::Parachute:
                // up on the toggles, at the top corners of the view; W pulls them down a touch... S flares them
                want = Vec3(s * 0.3, 0.13, 0.32);
                break;
            case PlayerPose::Mode::Board:
                if (pose->board == 1) want = toLocal(k == 0 ? pose->handL : pose->handR);   // on the scooter's grips
                else want = Vec3(s * 0.34, -0.3, 0.32);   // the skateboard: out for balance
                break;
            case PlayerPose::Mode::Grapple: {
                // the right arm up along the rope, the left out for balance
                if (k == 1) {
                    const Vec3 sh = Vec3(0.21, -0.26, -0.04);
                    const Vec3 along = pose->ropePoints > 4 ? pose->rope[4] : pose->anchor;   // where the rope leaves the hand
                    Vec3 d = toLocal(along) - sh;
                    d = d.length() > 1e-4 ? normalize(d) : Vec3(0, 1, 0);
                    want = sh + d * 0.62;
                } else {
                    want = Vec3(-0.3, -0.2, 0.38);
                }
                break;
            }
            case PlayerPose::Mode::Wingsuit:
                // spread wide, the wings between arm and body: the hands at the edges of the view
                want = Vec3(s * 0.43, -0.1, 0.38);
                break;
            default: {
                // walking: the hands swing opposite the legs, low at the edge of the view; running pumps them
                const Real amp = std::clamp(pose->speed / 6.0, Real(0), Real(1));
                const Real swing = std::sin(TAU * pose->stride + (k == 0 ? 0.0 : TAU * 0.5));
                // (the view's lower edge is ~0.58 x the distance ahead below the eye: a hand at 0.45 ahead shows
                // above -0.26)
                if (pose->run && pose->speed > 3.0)
                    want = Vec3(s * 0.2, -0.22 + 0.04 * std::fabs(swing), 0.46 + 0.16 * swing);
                else
                    want = Vec3(s * 0.24, -0.38 + 0.15 * amp + 0.03 * amp * swing, 0.42 + 0.13 * amp * swing);
                want.y -= 0.1 * pose->landed;   // a landing's jolt
                break;
            }
        }
        if (k == 1 && !gun && pose->ropePoints >= 2 && pose->mode != PlayerPose::Mode::Grapple) {
            // the hook thrown, or the rope coming back: the right arm out along it
            const Vec3 sh = Vec3(0.21, -0.26, -0.04);
            Vec3 d = toLocal(pose->rope[std::min(4, pose->ropePoints - 1)]) - sh;
            if (d.length() > 0.05) want = sh + normalize(d) * 0.6;
        }
        if (gun) want = gunGrip[k];
        if (k == 0 && lift > 0) want = want + (Vec3(0.1, -0.06, 0.3) - want) * lift;   // across in front of the face
        if (!haveLocal_) local_[k] = want;
        // planted hands follow the grip fast (they hold the wall while the view moves); free ones ease
        const Real rate = held || gun ? 30.0 : 14.0;
        local_[k] = local_[k] + (want - local_[k]) * (1.0 - std::exp(-dt * rate));

        // THE BODY'S ARM (ADR-0254, ADR-0765): the kit person's, from the shoulder the view shows, the elbow bent so the
        // palm lands where it is wanted. The body faces the view: its x (the left) is the view's left, its z the
        // view's forward; the block arm says which way the elbow goes.
        const Vec3 shoulder = toWorld(Vec3(s * 0.21, -0.26, -0.04));
        const BlockBody::Part upperArm = BlockBody::upper(k);   // (k 0 the left: ArmL)
        BodyPose arm;
        arm.orientation = frameOf(right * -1.0, up);
        arm.scale = bodyScale;
        arm.position = shoulder - arm.orientation.rotate(BlockBody::parts()[upperArm].joint * bodyScale);
        reachTo(arm, upperArm, toWorld(local_[k]));
        Vec3 hand = toWorld(local_[k]), wristAt = hand, along = fwd;
        if (kit_.valid()) {
            const anim::KitBody::Posed posed = kit_.armOnly(k, shoulder, arm.orientation, hand, solveLimb(arm, k).hingeAxis, bodyScale);
            hand = kit_.grip(posed, k);
            wristAt = kit_.wrist(posed, k);
            along = normalize(hand - wristAt);   // the forearm, toward the hand
            Renderable* r = world.get<Renderable>(arm_[k]);
            Transform* t = world.get<Transform>(arm_[k]);
            if (r && t) {
                const MeshHandle old = r->mesh;
                r->mesh = ctx.assets.acquireMesh(kit_.mesh(posed, k == 0 ? anim::KitBody::LeftArm : anim::KitBody::RightArm, shoulder));
                ctx.assets.releaseMesh(old);
                const Wetness* wet = player.valid() ? world.get<Wetness>(player) : nullptr;   // (how wet, ADR-0616)
                r->instanceWet = wet ? wet->wet : 0.0f;
                t->position = shoulder;
                if (PrevTransform* pt = world.get<PrevTransform>(arm_[k])) pt->value = *t;   // glued to the view
            }
        }
        handWorld_[k] = hand;
        // THE WATCH, on the back of the left wrist: its face turned to the eye, 12 o'clock up the view
        if (k == 0) {
            const Vec3 wrist = wristAt - along * 0.015;   // just behind the hand
            Vec3 n = eye - wrist;
            n = n.length() > 1e-5 ? normalize(n) : fwd * -1.0;
            Vec3 fr = cross(up, n);
            fr = fr.length() > 1e-5 ? normalize(fr) : right;
            const Vec3 fu = cross(n, fr);
            const Real r = watch ? watch->radius : 0.022;
            const Quat fq = facing(n, fu);
            const Real cuff = kit_.cuff() * bodyScale;
            place(kWatchCase, wrist + n * (cuff + 0.003), fq, Vec3(r * 2.3, r * 2.3, 0.012));      // the case, on the strap
            place(kWatchStrap, wrist, facing(along, up), Vec3(cuff * 1.8, cuff * 1.8, 0.026));   // the strap round the wrist
            watchShown_ = true;
            if (watch && lift > 0.6) {
                watch->faceShown = true;
                watch->centre = wrist + n * (cuff + 0.0095);   // (just proud of the case's front)
                watch->right = fr;
                watch->up = fu;
            }
        }
        if (pose->mode == PlayerPose::Mode::Wingsuit) {   // the wing: a sheet hanging from the arm toward the body
            Vec3 span = hand - shoulder;
            const Real len = std::max(span.length(), Real(0.05));
            span = span * (1.0 / len);
            place(kWing + k, shoulder + span * (len * 0.5) - up * 0.16, facing(span, up), Vec3(0.012, 0.3, len));
        }
        else
            place(kWing + k, Vec3(0, kOut, 0), Quat::identity(), Vec3(1, 1, 1));
    }
    haveLocal_ = true;
    drawCanopy(true);
    drawRope(true);
}

}  // namespace engine
