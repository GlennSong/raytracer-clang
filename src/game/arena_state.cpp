#include "arena_state.h"
#include "../engine/components.h"
#include "../engine/editor_bridge.h"
#include "../engine/level_loader.h"
#include "../engine/script_assets.h"
#include "../engine/asset_root.h"
#include "../engine/asset_manager.h"
#include "../engine/systems/dev_control_system.h"
#include "../engine/systems/camera_system.h"
#include "../engine/systems/motion_system.h"
#include "../engine/systems/day_night_system.h"
#include "../engine/systems/character_system.h"
#include "../engine/systems/cloud_map_system.h"
#include "../engine/systems/sea_state_system.h"
#include "../engine/systems/weather_sim_system.h"
#include "../engine/systems/teleport_system.h"
#include "../engine/systems/building_interior_system.h"
#include "../engine/systems/door_system.h"
#include "../engine/systems/fire_escape_system.h"
#include "../engine/systems/ladder_system.h"
#include "../engine/systems/elevator_system.h"
#include "../engine/systems/model_motion_system.h"
#include "../engine/systems/interaction_system.h"
#include "../engine/systems/prefab_use_system.h"
#include "../engine/systems/interact_broker_system.h"
#include "../engine/systems/tool_cycle_system.h"
#include "../engine/systems/beacon_light_system.h"
#include "../engine/systems/terrain_lod_system.h"
#include "../engine/systems/residency_system.h"
#include "../engine/systems/grass_system.h"
#include "../engine/systems/flashlight_system.h"
#include "../engine/systems/model_overlay_system.h"
#include "../engine/systems/watch_system.h"
#include "../engine/systems/nature_collider_system.h"
#include "../apps/citysim/city_render.h"
#include "../apps/citysim/city_spectate.h"
#include "../apps/citysim/city_brain_system.h"
#include "../apps/citysim/city_traffic_audio.h"
#ifdef RT_ENABLE_PHYSICS
#include "../apps/citysim/city_physics.h"
#include "../apps/citysim/city_vehicles.h"
#include "../apps/citysim/city_near.h"
#include "../apps/citysim/city_walkers.h"
#include "../apps/citysim/train_system.h"
#include "../apps/citysim/city_bus_ride.h"
#include "../apps/citysim/city_map_tool.h"
#include "../apps/citysim/city_possess.h"
#endif
#include "../engine/systems/vehicle_system.h"
#include "../engine/systems/carry_system.h"
#include "../engine/systems/render_system.h"
#include "../engine/systems/light_system.h"
#include "../engine/systems/probe_system.h"
#include "../engine/systems/xr_camera_system.h"
#include "../engine/systems/debug_draw_system.h"
#include "../engine/systems/audio_system.h"
#include "../engine/systems/water_ambience_system.h"
#include "../engine/systems/lightning_system.h"
#include "../engine/systems/underwater_system.h"
#ifdef RT_ENABLE_PHYSICS
#include "../engine/systems/footstep_system.h"
#include "../engine/riding.h"
#include "../engine/systems/particle_system.h"
#include "../engine/systems/rain_system.h"
#include "../engine/systems/sea_spray_system.h"
#include "../engine/systems/motion_audio_system.h"
#endif
#include "../engine/audio/sfx.h"
#include "../engine/systems/camera_panel_system.h"
#include "../engine/systems/planet_lab_system.h"
#include <algorithm>
#ifdef RT_ENABLE_PHYSICS
#include "../engine/systems/physics_system.h"
#include "../engine/systems/player_system.h"
#include "../engine/systems/player_arms_system.h"
#include "../engine/systems/player_body_system.h"
#ifdef RT_ENABLE_SCRIPTING
#include "../engine/scripting/script_system.h"
#include "../engine/scripting/script_behaviour.h"
#include "../renderer/event.h"
#include <fstream>
#include <sstream>
#include <vector>
#endif
#endif
#include "../log.h"

// Recipe hot-reload (watch_scripts) file plumbing — unconditional: the watcher
// compiles in every build and simply no-ops on the web (baked assets).
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <functional>
#include <system_error>

using namespace engine;

#if defined(RT_ENABLE_PHYSICS) && defined(RT_ENABLE_SCRIPTING)
namespace {
std::string readTextFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) return {};
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
}  // namespace
#endif

namespace {

// The arena's sound content (ADR-0071): synthesizes the procedural clips
// (sfx.*, no sound files) and registers them by name, then turns physics
// Collision events into spatial impact cues — the full chain
// Jolt ContactListener -> EventBus -> PlaySound -> AudioEngine. Register
// after AudioSystem so the clips exist before the first cue resolves.
class ArenaSoundSystem : public System {
public:
    explicit ArenaSoundSystem(AudioSystem& audioSystem)
        : audioSystem(audioSystem) {}

    void onStart(FrameContext& ctx) override {
        if (!ctx.audio.ready()) return;
        uint32_t rate = ctx.audio.sampleRate();
        auto shot = sfx::gunshot(rate, 7);
        audioSystem.registerClip(
            "sfx/shot", ctx.audio.createClip(shot.data(), shot.size(), 1, rate));
        auto knock = sfx::impact(rate, 11);
        audioSystem.registerClip(
            "sfx/impact",
            ctx.audio.createClip(knock.data(), knock.size(), 1, rate));

#ifdef RT_ENABLE_PHYSICS
        EventBus* events = &ctx.events;
        collisionSub = ctx.events.subscribe<Collision>(
            [events](const Collision& hit) {
                // Gentle/resting touches stay silent; harder hits get louder
                // and slightly brighter. The cue is deferred to the frame
                // dispatch like every other reaction.
                if (hit.persisted || hit.speed < 2.0) return;   // (a scrape is not a knock)
                PlaySound cue;
                cue.clip = "sfx/impact";
                cue.spatial = true;
                cue.position = hit.position;
                cue.range = 45.0;
                double severity = std::min(hit.speed / 14.0, 1.0);
                cue.volume = static_cast<float>(0.25 + 0.75 * severity);
                cue.pitch = static_cast<float>(0.85 + 0.35 * severity);
                events->enqueue(cue);
            });
#endif
    }

    void onStop(FrameContext& ctx) override {
        ctx.events.unsubscribe(collisionSub);
        collisionSub = EventBus::INVALID_SUBSCRIPTION;
    }

private:
    AudioSystem& audioSystem;
    EventBus::SubscriptionId collisionSub = EventBus::INVALID_SUBSCRIPTION;
};

}  // namespace

ArenaState::ArenaState(Window& window, Renderer& renderer,
                       const std::string& levelFile,
                       EditorFactory makeEditorState, EditorBridge* bridge,
                       bool fromHere)
    : PlayingState(window), arenaRenderer(renderer), levelFile(levelFile),
      makeEditorState(std::move(makeEditorState)), bridge(bridge), fromHere_(fromHere)
{
    // With an editor to return to, Esc stops the playtest instead of quitting.
    addSystem<DevControlSystem>(this->makeEditorState == nullptr);
#ifdef RT_ENABLE_PHYSICS
    // A RIDER drawn on its carrier between steps (ADR-0243), BEFORE the camera system builds this frame's view from the
    // first-person eye (it sets that eye) and before the player's code places the third-person rig from the body
    auto& riding = addSystem<RidingSystem>(nullptr);
#endif
    auto& camSys = addSystem<CameraSystem>();
#ifdef RT_ENABLE_PHYSICS
    riding.setFly(&camSys.flyController());
    auto& physSys = addSystem<PhysicsSystem>();
    addSystem<PlayerSystem>(camSys.flyController(), physSys);
    addSystem<TeleportSystem>(camSys.flyController(), &physSys);   // Debug > Teleport, `teleport`
#ifdef RT_ENABLE_SCRIPTING
    // The gun is a Lua ScriptBehaviour on the player (gun.lua, ADR-0024; the one gun since ADR-0283);
    // ScriptSystem drives it. The script is attached in onEnter, once the player
    // entity exists. A build without scripting has no gun.
    ScriptSystem& scripts = addSystem<ScriptSystem>();
    scripts.setMuzzleCheck([&physSys](const Vec3& from, const Vec3& to) {
        const Vec3 d = to - from;
        Vec3 hit;
        return d.lengthSquared() > 1e-8 && physSys.physicsWorld().castRay(from, d * 1.05, hit);
    });
    scripts.setPush([&physSys](const Vec3& from, const Vec3& way, double across, double impulse, double speed) {
        return physSys.physicsWorld().push(from, way, across, impulse, speed);
    });
    // A behaviour may `require` a library beside it (a prefab's script: model_moves.lua). Found as a recipe's
    // modules are, and watched once read, so an edit to the library reloads a watched level too.
    scripts.setModuleSource([this, find = makeModuleSource(std::filesystem::path(levelFile).parent_path().string())](
                                const std::string& name, std::string& source, std::string& resolvedPath) {
        if (!find(name, source, resolvedPath)) return false;
        watch.add(resolvedPath);
        return true;
    });
#endif
#endif
    addSystem<MotionSystem>();
    // Agent-based city: drivers + pedestrians with acceleration, signals,
    // perception, and bounded-radius steering over the road network (ADR-0060).
    auto& citySys = addSystem<citysim::CityRenderSystem>();
    citySys_ = &citySys;   // polled in update() for the rebuild-roads button
    // Spectate camera (ADR-0064 follow-up): K cycles the view through the city's
    // agents and follows one (drive/walk their life with ring + cone lit). Reads
    // poses + drives ctx.view.camera only — no physics — so it sits OUTSIDE the
    // Jolt block, after CameraSystem/PlayerSystem so its override wins the frame.
    auto& spectateSys = addSystem<citysim::CitySpectateSystem>(citySys, camSys);
    // The resident with the agent brain (ADR-0441), on a level that states markers: `brain?`, `goto <marker>`,
    // `brain trait|day|follow`, `markers?`; draws the markers and the plan and has spectate follow the person.
    addSystem<citysim::CityBrainSystem>(citySys, spectateSys);
    // Ambient traffic's engine note (the citysim adapter over
    // engine::engineSoundFor — VehicleSystem voices the physical cars against
    // the same core). Reads agent poses + drives voices only, so it sits
    // outside the Jolt block: a physics-off build still has a city that sounds
    // like one.
    addSystem<citysim::CityTrafficAudioSystem>(citySys);
#ifdef RT_ENABLE_PHYSICS
    // Motion authority per regime (ADR-0062 rethink): AMBIENT traffic is moved by
    // ONE authority — the CitySim planner — drawn instanced and collided via
    // kinematic proxies (CityPhysicsSystem), which is what keeps forty cars
    // flowing. Full Jolt dynamics is an INTERACTION response: CityVehicleSystem
    // PROMOTES an ambient car to a real Vehicle when the player commandeers it
    // (registered before VehicleSystem so the same enter press then seats the
    // player). Walkers are physics characters (CityWalkerSystem) — their plant is
    // trivially controllable, so bodies-follow-planner works for them everywhere.
    citySys.setPedsExternallyOwned(true);
    auto& carBoxes = addSystem<citysim::CityPhysicsSystem>(citySys, physSys);   // car proxies + poles
    addSystem<citysim::CityVehicleSystem>(citySys);            // commandeer promotion
    addSystem<citysim::CityWalkerSystem>(citySys, physSys);    // spawn + drive walkers
    // The player IS a person in third person (ADR-0064, ADR-0254): the jointed body posed for what it does --
    // walking in the crowd's stride, climbing, swimming, flying, sat in a seat, limp. After PlayerSystem so the
    // capsule pose it reads is already this tick's.
    addSystem<PlayerBodySystem>();
    addSystem<citysim::TrainSystem>(physSys, camSys.flyController(), &citySys);   // trains on the level's tracks, and the player aboard
    addSystem<citysim::BusRideSystem>(citySys, physSys, camSys.flyController());   // the player on a bus (ADR-0486)
    // The map: tool slot 3 (city_map_tool) -- the city SVG through the game UI
    // layer; drag pans, the wheel zooms, C centres on you.
    addSystem<citysim::CityMapToolSystem>(citySys, camSys.flyController());
    // The control channel's avatar (ADR-0079): a walker a director takes over (its own car driver went with the old
    // driving, ADR-0459). AFTER CityWalkerSystem (commandeered pedestrians already have bodies) and after
    // PlayerSystem, so its chase-camera write wins.
    addSystem<citysim::CityPossessSystem>(citySys);
    // The near tier's cars (ADR-0447): the new driving's intent turned into pedals and wheel for a car physics carries,
    // and where it really is written back into the driving before each of its ticks. BEFORE VehicleSystem, which
    // consumes the command the same step.
    // (a car switched into physics loses its kinematic box at once: ADR-0449)
    addSystem<citysim::CityNearSystem>(citySys, physSys).useBoxes(&carBoxes);
    addSystem<VehicleSystem>(physSys, camSys);   // drives real cars: player + promoted
    addSystem<CarrySystem>(physSys);             // carry loose things, and put them in a car's trunk (ADR-0358)
    addSystem<FlashlightSystem>();               // the light (L / D-pad up): its beam, staged in render() before RenderSystem
    addSystem<WatchSystem>();                    // the watch (Q / D-pad down): compass, waypoint, time on the wrist
#else
    // physics-off build: no collider/vehicle/walker bridges; the spectate camera
    // above still follows the sim ghosts (citySys is consumed there).
#endif
    addSystem<GrassSystem>();            // the grass field around the camera (flora plan)
    addSystem<DayNightSystem>();
    addSystem<WeatherSimSystem>();    // the weather simulated over the land and the sea (ADR-0390)
    addSystem<CloudMapSystem>();      // the clouds' drift and the weather map that places them (ADR-0386)
    addSystem<SeaStateSystem>();      // the sea's roughness by place from the weather's wind, and the surf's rhythm (ADR-0621)
    addSystem<BeaconLightSystem>();   // aviation-beacon sprites + near point lights (skyscrapers v2 M4)
#ifdef RT_ENABLE_PHYSICS
    addSystem<ResidencySystem>();           // what is on the GPU, by where the camera is (ADR-0095)
    addSystem<TerrainLodSystem>(&physSys);  // CDLOD draws + near-node colliders (ADR-0036)
    addSystem<NatureColliderSystem>(physSys);   // trunk + rock colliders round the player (#55)
    addSystem<BuildingInteriorSystem>(&physSys);  // streamed interiors (ADR-0080)
    addSystem<DoorSystem>();  // visual double-acting leaves (ADR-0080)
    addSystem<LadderSystem>();  // roof ladders + vehicles' ladders: climb (engine/ladder.h)
    addSystem<FireEscapeSystem>(physSys);  // the fire escapes near the player, solid
    addSystem<ElevatorSystem>(&physSys);  // kinematic cabs + hoistway doors (skyscrapers v2 M5/M6)
    addSystem<ModelMotionSystem>(&physSys);  // stamped prefabs' moving nodes: pieces and kinematic bodies follow (#191 step 8)
    addSystem<CharacterSystem>(true, &physSys);   // the characters that play a clip, and their capsules (ADR-0821)
    addSystem<PrefabUseSystem>(&physSys);         // open, switch on, sit: what a stamped prefab offers (#191 step 9)
    addSystem<InteractionSystem>();       // sit / lie on furniture (the furniture library, M1)
    // THE INTERACTION BROKER owns E: AFTER every provider (transit, the lifts, furniture) so a frame's offers are
    // all in when it picks the focus (engine/interact_broker.h).
    addSystem<InteractBrokerSystem>(&physSys);
    addSystem<ToolCycleSystem>();   // LB / RB step through the tools (slot_1..8)
#else
    addSystem<ResidencySystem>();
    addSystem<TerrainLodSystem>();          // CDLOD draws only (no physics build)
    addSystem<CharacterSystem>(true);       // the characters that play a clip (ADR-0821)
#endif
    // LAST camera writer: when a headset tracks, rewrite the shared camera to
    // follow the head (culling/lamps/audio/Lua) and hand the gameplay camera
    // to the renderer as the locomotion-base hint. Must stay after every
    // other camera writer and before RenderSystem. Inert without a headset.
#ifdef RT_ENABLE_PHYSICS
    addSystem<PlayerArmsSystem>();   // the kit person's arms on this frame's first-person view (after the camera writers)
#endif
    addSystem<XrCameraSystem>();
    addSystem<UnderwaterSystem>();   // the camera under a water surface -> the composite's underwater look (#58)
    addSystem<LightSystem>();   // picks the frame's lights from everything that gives off light (ADR-0362)
    addSystem<ProbeSystem>();   // the reflection probes along the streets, and which to capture (ADR-0374)
    addSystem<RenderSystem>();
    addSystem<ModelOverlaySystem>();   // stamped models' shapes, markers and joints, when asked (#191)
    addSystem<DebugDrawSystem>();   // ctx.debug lines on top of the scene (ADR-0067)
    // After the camera systems so the listener follows this frame's view.
    auto& audioSys = addSystem<AudioSystem>();   // AudioSource/PlaySound -> AudioEngine (ADR-0069)
    // Procedural clips + Collision -> impact cues (ADR-0071).
    addSystem<ArenaSoundSystem>(audioSys);
#ifdef RT_ENABLE_PHYSICS
    addSystem<FootstepSystem>(physSys);    // footsteps by surface, jump + landing, grass swish (#62-#64)
    addSystem<MotionAudioSystem>();        // the moves heard: wind, the grapple, the canopy, boards
    addSystem<RainSystem>(&physSys);       // the rain round the camera: drops, splashes, its sound (ADR-0618)
    addSystem<SeaSpraySystem>();           // spray torn off the breaking whitecaps in a strong wind (ADR-0619)
    addSystem<ParticleSystem>();           // dust, smoke, bubbles, sparks: requested bursts + emitters, drawn
#endif
    addSystem<WaterAmbienceSystem>();      // surf along the coast, rivers running (#65)
    addSystem<LightningSystem>();          // a storm's lightning and thunder (ADR-0635)
    addSystem<CameraPanelSystem>(camSys);
    addSystem<PlanetLabSystem>();     // Debug > Planet Lab (RT_ENABLE_IMGUI)
}

// --- recipe hot-reload (the BUILDING LAB loop, building-grammar-plan.md P1) ---

// mtime as an opaque tick count; 0 = missing/unreadable (treated as unchanged,
// so a mid-save window never triggers a reload of a half-written file).
// Patch the lab level's script-entity `opts` on disk — the regenerate
// "button": mutate via fn, write back; the caller reloads. The panel/editor
// route goes through the same file, so keys, Lua edits, and (later) an
// inspector all share one source of truth.
static bool patchLabOpts(const std::string& levelFile,
                         const std::function<void(nlohmann::json&)>& fn) {
    std::ifstream f(levelFile);
    if (!f) return false;
    nlohmann::json root = nlohmann::json::parse(f, nullptr, false);
    if (!root.is_object() || !root.contains("entities")) return false;
    for (auto& ent : root["entities"]) {
        if (ent.value("shape", std::string()) != "script") continue;
        if (!ent["opts"].is_object()) ent["opts"] = nlohmann::json::object();
        fn(ent["opts"]);
        if (ent["opts"].contains("seed")) ent["seed"] = ent["opts"]["seed"];
        std::ofstream o(levelFile);
        if (!o) return false;
        o << root.dump(2) << "\n";
        return true;
    }
    return false;
}

// Reseed the road recipe on disk (the "rebuild road graph" button): bump the
// seed of every shape:"road" entity's generate recipe, so a reload regrows the
// whole city — roads, terrain grading, and buildings — from a fresh graph.
static bool patchRoadSeed(const std::string& levelFile) {
    std::ifstream f(levelFile);
    if (!f) return false;
    nlohmann::json root = nlohmann::json::parse(f, nullptr, false);
    if (!root.is_object() || !root.contains("entities")) return false;
    bool patched = false;
    for (auto& ent : root["entities"]) {
        if (ent.value("shape", std::string()) != "road") continue;
        if (!ent.contains("road") || !ent["road"].contains("generate")) continue;
        auto& gen = ent["road"]["generate"];
        const long long s = gen.value("seed", 5);
        gen["seed"] = static_cast<int>((s * 1103515245LL + 12345LL) % 99991LL) + 1;
        patched = true;
    }
    if (!patched) return false;
    std::ofstream o(levelFile);
    if (!o) return false;
    o << root.dump(2) << "\n";
    return true;
}

void ArenaState::update(FrameContext& ctx) {
    PlayingState::update(ctx);
    if (makeEditorState && ctx.actions.pressed("quit"))
        ctx.transition.replaceWith(makeEditorState());
    // Rebuild-road-graph button (device ask): reseed every generated road on
    // disk and reload — roads, terrain conform, and buildings all regrow from
    // the fresh graph, the same clean reset the editor→play loop uses. Works on
    // any level with a shape:"road" generate recipe (the living city).
    if (citySys_ && citySys_->consumeRebuildRoadsRequest()) {
        if (patchRoadSeed(levelFile))
            ctx.transition.replaceWith(std::make_unique<ArenaState>(
                window, arenaRenderer, levelFile, makeEditorState, bridge));
        return;
    }
    // A watched recipe changed on disk: replace this state with a fresh one on
    // the same level — the identical clean reset the editor→play loop uses
    // (systems, physics, and assets all rebuilt), so a saved Lua edit shows up
    // in seconds without touching the app.
    if (!watch.empty()) {
        // Lab regenerate keys (the "button to see different styles"): U bumps
        // the seed, O cycles the cladding style. Both PATCH the level file's
        // opts (persisting the pick) and reload straight away.
        bool patched = false;
        if (ctx.actions.pressed("lab_reseed"))
            patched = patchLabOpts(levelFile, [](nlohmann::json& o) {
                const long long s = o.value("seed", 7);
                o["seed"] = static_cast<int>((s * 1103515245LL + 12345LL) % 99991LL) + 1;
            });
        if (ctx.actions.pressed("lab_style"))
            patched = patchLabOpts(levelFile, [](nlohmann::json& o) {
                static const char* kStyles[] = {"brick",  "stucco", "concrete",
                                                "metal",  "glass",  "painted"};
                const std::string cur = o.value("style", "brick");
                int idx = 0;
                for (int i = 0; i < 6; ++i)
                    if (cur == kStyles[i]) idx = i;
                o["style"] = kStyles[(idx + 1) % 6];
            }) || patched;
        if (patched) {
            ctx.transition.replaceWith(std::make_unique<ArenaState>(
                window, arenaRenderer, levelFile, makeEditorState, bridge));
            return;
        }
        if (watch.tick()) ctx.transition.replaceWith(reloaded(ctx));
    }
}

std::unique_ptr<ArenaState> ArenaState::reloaded(FrameContext& ctx) const {
    std::unique_ptr<ArenaState> next = std::make_unique<ArenaState>(window, arenaRenderer, levelFile, makeEditorState, bridge);
    ctx.world.each<Transform, ControlledBy>([&](Entity, Transform& t, ControlledBy&) {
        next->keepPlace_ = true;
        next->keptPlace_ = t.position;
    });
    return next;
}

void ArenaState::onEnter(FrameContext& ctx) {
    // Always start from the document (edit mode may have just rewritten it).
    ctx.world.destroyAll();
    ctx.assets.clear();   // free the previous level's deduped GPU meshes
    ctx.settings.setBool("cameraFreeLook", false);
    ctx.settings.setBool("cameraDetachEnabled", true);
    if (!LevelLoader::load(levelFile, ctx.world, arenaRenderer, ctx.view, ctx.assets)) {
        LOG_ERROR << "Failed to load level: " << levelFile;
    }

    // AFTER the load, not before: the watch list is seeded from the files the
    // load actually opened, which is the only way it can include a module a
    // recipe `require`d. Running it first meant guessing from the level JSON.
    watch.collect(levelFile);   // recipe hot-reload, when the level opts in
    if (!watch.empty()) {
        ctx.actions.bindButton("lab_reseed", KeyCode::U);   // new seed, same style
        ctx.actions.bindButton("lab_style", KeyCode::O);    // cycle cladding style
    }

#if defined(RT_ENABLE_PHYSICS) && defined(RT_ENABLE_SCRIPTING)
    // Attach the Lua gun (ADR-0024) to the player and bind its fire action. The
    // player is the entity PlayerSystem drives (Transform + CharacterController +
    // ControlledBy). Collected first, then tagged, so we never add a component
    // mid-iteration (World::each contract, ADR-0006).
    ctx.actions.bindButton("fire", MouseButton::Left);
    ctx.actions.bindButton("fire", GamepadAxis::RightTrigger);   // RT: LB / RB cycle the tools
    ctx.actions.bindButton("kick", MouseButton::Right);   // with bare hands, where "fire" shoves (gun.lua)
    ctx.actions.bindButton("slot_1", KeyCode::Num1);   // bare hands (start here)
    ctx.actions.bindButton("slot_2", KeyCode::Num2);   // draw the gun
    {
        // Through the asset root: inside a sandboxed bundle (visionOS) the CWD
        // is a temp dir and the bare relative path finds nothing — no gun.
        std::string gun = readTextFile(engine::assetPath("assets/scripts/gun.lua"));
        if (gun.empty()) {
            LOG_WARN << "assets/scripts/gun.lua not found; player has no gun";
        } else {
            std::vector<Entity> players;
            ctx.world.each<Transform, ControlledBy>(
                [&](Entity e, Transform&, ControlledBy&) {
                    players.push_back(e);
                });
            for (Entity e : players) {
                if (!ctx.world.has<ScriptBehaviour>(e)) {
                    ScriptBehaviour sb;
                    sb.source = gun;
                    ctx.world.add<ScriptBehaviour>(e, sb);
                }
            }
        }
    }
    // Vehicles are spawned by the level loader from the level's "vehicles" block
    // (ADR-0059), so they are data-driven rather than hardcoded here.
#endif

    // Play From Here: start the player at the editor's view instead of the
    // document's spawn. The position rides the settings the editor camera
    // already persists on state exit (flyEye*), and the facing carries over
    // for free — the play camera restores flyYaw/Pitch.
    if (keepPlace_) {
        // (a body's own place, so only a hand's width of lift: what it stood on may have changed shape)
        ctx.world.each<Transform, ControlledBy>([&](Entity e, Transform& t, ControlledBy&) {
            t.position = keptPlace_ + Vec3(0, 0.1, 0);
            if (PrevTransform* prev = ctx.world.get<PrevTransform>(e)) prev->value = t;
        });
    }
    if (fromHere_) {
        // Drop the capsule in from a little above the eye rather than placing its
        // base exactly at the camera point: the eye sits in open (renderable)
        // space, but the capsule extends downward from its origin, so origin-at-
        // eye can bury the feet in the floor/ledge the camera hovers over —
        // leaving the controller wedged (penetrating on all sides, unable to
        // move). Starting a touch higher lets gravity settle it cleanly onto
        // whatever is underneath.
        constexpr Real kSpawnDropMargin = 1.5;
        Vec3 here(ctx.settings.getDouble("flyEyeX", 0.0),
                  ctx.settings.getDouble("flyEyeY", 1.5) + kSpawnDropMargin,
                  ctx.settings.getDouble("flyEyeZ", 0.0));
        ctx.world.each<Transform, ControlledBy>(
            [&](Entity e, Transform& t, ControlledBy&) {
                t.position = here;
                if (auto* prev = ctx.world.get<PrevTransform>(e))
                    prev->value = t;
            });
        // Bodies spawn from these transforms when PhysicsSystem starts below;
        // gravity settles the capsule onto whatever is underneath.
    }

    // Placed cameras persist in a sidecar next to the level; CameraSystem
    // loads/saves it (must be set before PlayingState::onEnter starts systems).
    // The level path itself feeds the panel's offline-render button.
    ctx.settings.setString("cameraStorePath", levelFile + ".cameras.json");
    ctx.settings.setString("levelPath", levelFile);
    PlayingState::onEnter(ctx);

    // The shell watches the playtest read-only: live hierarchy/inspector,
    // editing disabled (EditorBridge::editable() is false without an editor).
    if (bridge) bridge->attachObserver(&ctx.world, levelFile);
}

void ArenaState::onExit(FrameContext& ctx) {
    if (bridge) bridge->detach();
    PlayingState::onExit(ctx);
}
