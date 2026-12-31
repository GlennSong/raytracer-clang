cmake_minimum_required(VERSION 3.20)
project(raytracer LANGUAGES CXX C)

# Default to an OPTIMIZED build with symbols: an empty CMAKE_BUILD_TYPE means
# -O0, and the whole engine (erosion, weld, colonization, per-frame systems)
# had been running unoptimized — debug-build framerates and load times were
# being mistaken for engine limits (device: 10-60 fps, 3-minute loads).
# Explicit -DCMAKE_BUILD_TYPE=Debug still gives a true debug build.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Threads back the JobSystem (and the offline tracer that now uses it).
find_package(Threads REQUIRED)

# THE SAME NUMBERS ON EVERY MACHINE (#102, #166, #206): every seed must grow the same city on Linux and macOS, and a car
# must climb the same ledge. Apple's clang contracts a*b+c into one fused multiply-add on arm64 by default; x86-64's
# baseline has no FMA, so there the expression rounds twice. Contraction off makes arm64 round like x86 (and changes
# nothing on x86). Jolt's own switch for the same (CROSS_PLATFORM_DETERMINISTIC) is set with the physics below.
option(RT_DETERMINISTIC_FP "Round floating point the same on every platform (no FMA contraction)" ON)
if(RT_DETERMINISTIC_FP AND (CMAKE_CXX_COMPILER_ID MATCHES "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "GNU"))
    add_compile_options(-ffp-contract=off)
endif()

# On Windows the UCRT headers gate M_PI (and the other M_* math constants)
# behind _USE_MATH_DEFINES. clang targets the MSVC runtime here, so define it
# project-wide before any translation unit includes <cmath>. No-op elsewhere.
if(WIN32)
    add_compile_definitions(_USE_MATH_DEFINES)
endif()

# The Jolt job adapter derives from a JPH polymorphic base. Jolt is built without
# C++ RTTI, so this one TU must match — otherwise its typeinfo references a base
# typeinfo symbol Jolt never emitted (link error). Applies in every target that
# compiles the file (physics_tests, viewer).
set_source_files_properties(src/engine/physics/jolt_job_adapter.cpp
    PROPERTIES COMPILE_OPTIONS "-fno-rtti")

# ============================================================
# engine_core — the platform-free engine library (editor-app plan, Phase A1).
# ECS, systems, cameras, the level document, input: one library linked by
# every host (viewer/runtime, the future editor application, tests, tracer),
# so the editor viewport and the game are the same code by construction.
# Excluded on purpose: window/render *backends* (each host brings its own,
# ADR-0001) and Jolt-coupled systems (hosts that enable physics add them).
# ============================================================
add_library(engine_core STATIC
    src/rt_math.cpp
    src/curve.cpp
    src/log.cpp
    src/job_system.cpp
    src/sim_phase.cpp
    src/renderer/settings.cpp
    src/renderer/light_clusters.cpp
    src/renderer/probe_grid.cpp
    src/renderer/hosted_window.cpp
    src/renderer/debug_ui_clipboard.cpp
    src/engine/recent_scenes.cpp
    src/engine/clock.cpp
    src/engine/control/control_channel.cpp
    src/engine/control/control_commands.cpp
    src/engine/frame_stats.cpp
    src/engine/pass_cost.cpp
    src/engine/event_bus.cpp
    src/engine/event_types.cpp
    src/engine/debug_draw.cpp
    src/engine/world.cpp
    src/engine/components.cpp
    src/engine/application.cpp
    src/engine/application_commands.cpp
    src/engine/application_report.cpp
    src/engine/state_stack.cpp
    src/engine/states/playing_state.cpp
    src/engine/states/debug_overlay_state.cpp
    src/engine/states/field_report_state.cpp
    src/engine/states/editor_state.cpp
    src/engine/screenshot.cpp
    src/engine/field_report.cpp
    src/engine/mesh_shapes.cpp
    src/engine/mesh_words.cpp
    src/engine/mesh_surfaces.cpp
    src/engine/mesh_builder.cpp
    src/engine/mesh_unwrap.cpp
    src/engine/mesh_bake.cpp
    # the triangle BVH and its geometry, shared by the path tracer and the baker (mesh_bake.cpp)
    src/geometry.cpp
    src/aabb.cpp
    src/triangle_bvh.cpp
    src/engine/board_meshes.cpp          # the skateboard and scooter a body rides (player, citysim children)
    src/engine/bundle/bundle.cpp
    src/engine/bundle/bake.cpp
    src/engine/bundle/cache_use.cpp
    src/engine/bundle/codecs.cpp
    src/engine/glb_export.cpp
    src/engine/bundle/bundle_glb.cpp
    src/engine/procgen/city/lot_cache.cpp
    src/engine/lot_grow_setup.cpp
    src/engine/city_grow.cpp
    src/engine/editable_curve.cpp
    src/engine/curve_edit.cpp
    src/engine/animation_path.cpp
    src/engine/asset_manager.cpp
    src/engine/procgen/noise.cpp
    src/engine/procgen/terrain.cpp
    src/engine/procgen/terrain_horizon.cpp
    src/engine/procgen/rock_layers.cpp
    src/engine/procgen/ground_clutter.cpp
    src/engine/procgen/terrain_world_map.cpp
    src/engine/procgen/terrain_lod.cpp
    src/engine/procgen/height_pyramid.cpp
    src/engine/procgen/lsystem.cpp
    src/engine/procgen/skeleton.cpp
    src/engine/procgen/proc_model.cpp
    src/engine/procgen/model_file.cpp
    src/engine/procgen/model_store.cpp
    src/engine/procgen/tree.cpp
    src/engine/procgen/tree_recipe.cpp
    src/engine/procgen/tree_lods.cpp
    src/engine/procgen/branch_cards.cpp
    src/engine/procgen/leaf_card.cpp
    src/engine/procgen/foliage_kit.cpp
    src/engine/procgen/surface_maps.cpp
    src/engine/procgen/vehicle/car_interior.cpp
    src/engine/procgen/vehicle/occupant.cpp
    src/engine/procgen/person.cpp
    src/engine/block_body.cpp            # the person as ten blocks: poses, two-bone limbs, the ragdoll's parts
    src/engine/player/driver_seat.cpp    # the player at the wheel: the eject rule and the seated pose (ADR-0252)
    src/engine/player/seat_motion.cpp    # every rider: the seat's jolt and the body's sway (ADR-0252, ADR-0275)
    src/engine/procgen/tree_cache.cpp
    src/engine/procgen/vehicle/train_mesh.cpp
    src/engine/procgen/texture_field.cpp
    src/engine/procgen/terrain_field.cpp
    src/engine/procgen/regrade.cpp       # a town's patch of mountain levelled, its shape kept (ADR-0323)
    src/engine/procgen/earthwork.cpp
    src/engine/procgen/erosion.cpp
    src/engine/procgen/stream_power.cpp
    src/engine/procgen/drainage.cpp
    src/engine/procgen/terrain_weather.cpp
    src/engine/procgen/terrain_maps.cpp
    src/engine/procgen/real_tree.cpp
    src/engine/procgen/polymesh.cpp
    src/engine/procgen/forest.cpp
    src/engine/procgen/trails.cpp
    src/engine/procgen/rock.cpp
    src/engine/procgen/cellular.cpp
    src/engine/procgen/planet.cpp
    src/engine/procgen/atmosphere.cpp
    src/engine/procgen/scatter.cpp
    src/engine/procgen/grass.cpp
    src/engine/procgen/stylized_tree.cpp
    src/engine/procgen/ground_cover.cpp
    src/engine/procgen/ground_layers.cpp
    src/engine/procgen/stylized_rock.cpp
    src/engine/procgen/material_recipes.cpp
    src/engine/procgen/hydrology.cpp
    src/engine/procgen/sdf.cpp
    src/engine/procgen/city/polygon.cpp
    src/engine/procgen/city/shape_grammar.cpp
    src/engine/procgen/city/trades.cpp
    src/engine/procgen/city/shop_signs.cpp
    src/engine/procgen/city/city_svg.cpp
    src/engine/procgen/city/parcel.cpp
    src/engine/procgen/city/plan/city_plan.cpp
    src/engine/procgen/city/plan/plan_scene.cpp
    src/engine/procgen/city/plan/land_shape.cpp
    src/engine/procgen/world/place_names.cpp
    src/engine/procgen/world/road_signs.cpp
    src/engine/procgen/world/road_sign_build.cpp
    src/engine/procgen/world/island_scene.cpp
    src/engine/procgen/world/island_rail.cpp
    src/engine/procgen/city/site_plan.cpp
    src/engine/procgen/city/core_plan.cpp
    src/engine/procgen/city/space_graph.cpp
    src/engine/procgen/city/circulation.cpp
    src/engine/procgen/city/mass.cpp
    src/engine/procgen/city/mass_stack.cpp
    src/engine/procgen/city/cells.cpp
    src/engine/procgen/city/implicit.cpp
    src/engine/procgen/city/mesh_mass.cpp
    src/engine/procgen/city/envelope.cpp
    src/engine/procgen/city/section.cpp
    src/engine/procgen/city/face.cpp
    src/engine/procgen/city/room_plan.cpp
    src/engine/procgen/city/floor_zones.cpp
    src/engine/procgen/city/ladders.cpp
    src/engine/procgen/city/furniture.cpp
    src/engine/procgen/furniture_kit.cpp
    src/engine/procgen/furniture_library.cpp
    src/engine/interaction.cpp
    src/engine/interior_occupants.cpp
    src/engine/interact_broker.cpp
    src/engine/vehicle_damage.cpp
    src/engine/furniture_draw.cpp
    src/engine/procgen/city/road_network.cpp
    src/engine/procgen/city/street_kit.cpp
    src/engine/procgen/city/street_furniture.cpp
    src/engine/procgen/city/tree_room.cpp
    src/engine/procgen/city/street_names.cpp     # the planner's street-name generator (ADR-0420)
    src/engine/procgen/city/street_signs.cpp     # street name signs: plan, lettered atlas, meshes
    src/engine/text/font.cpp                     # TrueType text into images (stb_truetype)
    src/engine/ui/ui_text.cpp                    # the game UI's words: glyph atlases as UI quads (ADR-0250)
    src/engine/procgen/city/road_mesh.cpp
    src/engine/procgen/city/triangulate.cpp
    src/engine/procgen/city/water_mesh.cpp
    src/engine/procgen/sea_state.cpp
    src/engine/procgen/city/terrain_route.cpp
    src/engine/procgen/world/island_world.cpp
    src/engine/procgen/world/settlements.cpp   # the kinds of place on an island (settlements.lua)
    src/engine/procgen/city/buildability.cpp
    src/engine/procgen/city/road_spec.cpp
    # the roads module (2026-09-20): the road ENTITY and its recipe are shared
    # model; the lattice mesher that used to sit in the same file is deprecated
    # but still what every shipped level builds, so it still compiles.
    src/engine/procgen/city/roads/road_entity.cpp
    src/engine/procgen/city/roads/kerb_coords.cpp
    src/engine/procgen/city/roads/road_builder.cpp
    src/engine/procgen/city/roads/ground_grid.cpp
    src/engine/procgen/city/roads/lane_graph.cpp   # the driving model's road data (design 5.2, #236)
    src/engine/procgen/city/road_semantics.cpp
    src/engine/procgen/city/road_rules.cpp
    src/engine/procgen/city/road_offset.cpp
    src/engine/procgen/city/architect.cpp
    src/engine/procgen/city/building_uses.cpp
    src/engine/procgen/city/facade_kit.cpp
    src/engine/procgen/city/building_collider.cpp
    src/engine/procgen/city/city_lots.cpp
    src/engine/procgen/city/far_pictures.cpp
    src/engine/procgen/city/structure_set.cpp
    src/engine/procgen/city/block_grade.cpp
    src/engine/asset_root.cpp
    src/engine/script_assets.cpp
    src/engine/script_watch.cpp
    src/engine/level_loader.cpp
    src/engine/model_spawn.cpp      # a model into the world: materials and collision shapes (#191)
    src/engine/prefab_stamp.cpp     # a prefab stamped as one entity (#191)
    src/engine/character_spawn.cpp  # one character of a kit, its own textures on it
    src/engine/posed_character.cpp  # ...that plays a clip (ADR-0821)
    src/engine/loose_physics.cpp    # ...whose hair, skirt and zips the physics moves (ADR-0826)
    src/engine/systems/character_system.cpp
    src/engine/model_rooms.cpp      # a model's own rooms: probes, lamps kept to them (ADR-0652)
    src/engine/prefab_batch.cpp     # copies of a prefab drawn in shared groups, no entity each (#315)
    src/engine/spot_book.cpp        # who is using which spot a body takes: the city's people and the player (ADR-0576)
    src/engine/model_motion.cpp     # a model instance's moving nodes (#191)
    src/engine/model_inspect.cpp    # a stamped model described: its tree as data (#191)
    src/engine/model_overlay.cpp    # a stamped model's shapes, markers and joints as debug lines (#191)
    src/engine/drawn_road.cpp
    src/engine/level_params.cpp
    src/engine/level_writer.cpp
    src/engine/model_importer.cpp
    src/engine/camera_store.cpp
    src/engine/editor_bridge.cpp
    src/engine/properties.cpp
    src/engine/component_registry.cpp
    src/engine/property_json.cpp
    src/engine/imgui_properties.cpp
    src/engine/undo_stack.cpp
    src/engine/day_night_cycle.cpp
    src/engine/sky_chart.cpp
    src/engine/input/input_map.cpp
    src/engine/input/player_input.cpp
    src/engine/camera/orbit_camera_controller.cpp
    src/engine/camera/fly_camera_controller.cpp
    src/engine/camera/follow_camera_controller.cpp
    src/engine/camera/scene_camera.cpp
    src/engine/systems/camera_system.cpp
    src/engine/systems/camera_panel_system.cpp
    src/engine/systems/editor_system.cpp
    src/engine/systems/motion_system.cpp
    src/engine/anim/skeleton.cpp
    src/engine/anim/mannequin.cpp
    src/engine/anim/skinned_mesh.cpp
    src/engine/anim/skin_import.cpp
    src/engine/anim/clip.cpp
    src/engine/anim/playing.cpp          # clips faded into and laid over one another (ADR-0823)
    src/engine/anim/fit.cpp              # a movement made for one body, on another (ADR-0824)
    src/engine/anim/gaze.cpp             # where a character looks, and how it blinks (gaze.lua)
    src/engine/anim/limbs.cpp            # elbows and knees in their limits, feet on the ground, hands on things (ADR-0825)
    src/engine/anim/balance.cpp          # what a body stands on, and where its weight is heading (ADR-0832)
    src/engine/anim/footwork.cpp         # steps to another spot, and the movement goes on from there (ADR-0830)
    src/engine/anim/posture.cpp          # how somebody falls, lies and gets up again (falls.lua, ADR-0831)
    src/engine/anim/landing.cpp          # where a borrowed movement's hands and feet land (ADR-0825)
    src/engine/anim/loose.cpp            # the parts of a character that physics swings (ADR-0826)
    src/engine/anim/solid_body.cpp       # ...and its body as the solid pieces they lie on, and that fall (ADR-0827)
    src/engine/anim/rig_roles.cpp
    src/engine/anim/character_kit.cpp
    src/engine/anim/kit_play.cpp         # what a kit person plays: strides, idles, fades (crowd and player)
    src/engine/anim/kit_body.cpp         # a kit person posed by the block body's moves (the player, ADR-0765)
    src/engine/audio/audio_engine.cpp
    src/engine/audio/sfx.cpp
    src/engine/audio/engine_voices.cpp   # the running cars, heard: one pool (ADR-0285)
    src/engine/audio/sfx_ground.cpp
    src/engine/audio/sfx_motion.cpp
    src/engine/audio/sfx_rain.cpp     # rain on the street and the roof, drips after (ADR-0618)
    src/engine/systems/audio_system.cpp
    src/engine/systems/render_system.cpp
    src/engine/systems/light_system.cpp
    src/engine/systems/probe_system.cpp
    src/engine/systems/cloud_map_system.cpp
    src/engine/systems/sea_state_system.cpp
    src/engine/systems/weather_sim_system.cpp
    src/engine/lights/light_kinds.cpp
    src/engine/lights/light_picker.cpp
    src/engine/lights/probe_sites.cpp
    src/engine/lights/room_grids.cpp
    src/engine/sky/sky_atmosphere.cpp
    src/engine/sky/cloud_book.cpp
    src/engine/sky/cloud_map.cpp
    src/engine/sky/weather_sim.cpp
    src/engine/systems/xr_camera_system.cpp
    src/engine/systems/debug_draw_system.cpp
    src/engine/systems/dev_control_system.cpp
    src/engine/systems/debug_overlay_system.cpp
    src/engine/systems/planet_lab_system.cpp
    src/engine/systems/day_night_system.cpp
    src/engine/systems/teleport_pose.cpp
    src/engine/systems/building_interior_system.cpp
    src/engine/systems/door_system.cpp
    src/engine/systems/ladder_system.cpp
    src/engine/systems/elevator_system.cpp
    src/engine/systems/model_motion_system.cpp   # moves model instances and their kinematic bodies (#191)
    src/engine/systems/model_overlay_system.cpp  # draws them when asked (#191)
    src/engine/systems/interaction_system.cpp
    src/engine/systems/prefab_use_system.cpp     # stamped prefabs offer their uses to the broker (#191 step 9)
    src/engine/prefab_use.cpp                    # what a person can do to a stamped prefab
    src/engine/systems/interact_broker_system.cpp
    src/engine/systems/tool_cycle_system.cpp
    src/engine/systems/beacon_light_system.cpp
    src/engine/particles.cpp                    # dust, smoke, bubbles, streaks, sparks, splashes: the simulation
    src/engine/systems/particle_system.cpp      # ...drawn as camera-facing quads, and what sets them off
    src/engine/systems/sea_spray_system.cpp     # spray torn off the whitecaps in a strong wind (ADR-0619)
    src/engine/systems/lightning_system.cpp     # a storm's lightning and thunder (ADR-0635)
    src/engine/systems/terrain_lod_system.cpp
    src/engine/systems/residency_system.cpp
    src/engine/systems/grass_system.cpp
    src/engine/systems/water_ambience_system.cpp
    src/engine/systems/underwater_system.cpp
    src/engine/systems/flashlight_system.cpp
    src/engine/systems/watch_system.cpp      # the watch on the wrist: compass, waypoint, time (ADR-0251)
    src/engine/residency.cpp
    src/engine/occlusion.cpp
    # NOTE: the agent-based city simulation (ADR-0060…0066) is NOT here. It is an
    # APPLICATION of the engine, built as its own `citysim` static library below
    # (src/apps/citysim). engine_core is the platform-free, city-free engine; a
    # host that wants the living world links `citysim` on top. Keeping it out of
    # the core is what lets a plain engine app carry none of the city's code.
)
target_include_directories(engine_core SYSTEM PUBLIC ${CMAKE_SOURCE_DIR}/third_party)
# Developer tools in the game itself (field reports: F9, engine/field_report.h). ON for every build we run; a
# shipped build turns it OFF and the key, the box and the issue filer are compiled out.
option(RT_DEV_TOOLS "Build the in-game developer tools (F9 field reports)" ON)
if(RT_DEV_TOOLS)
    target_compile_definitions(engine_core PUBLIC RT_DEV_TOOLS=1)
endif()
# the report's issue filer (tools/file_report.py) is found in the source tree when the viewer runs elsewhere
set_source_files_properties(src/engine/application_report.cpp PROPERTIES
                            COMPILE_DEFINITIONS RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
# Build identity (ADR-0084): `git describe` at configure time into a generated header, so logs, the
# `info` control verb and bundle manifests can say which engine built what. Content keys, not this
# string, decide whether a bundle is current — a stale describe after commits is only cosmetic.
execute_process(COMMAND git describe --always --dirty --tags
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
                OUTPUT_VARIABLE RT_GIT_DESCRIBE OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET RESULT_VARIABLE RT_GIT_DESCRIBE_RC)
if(NOT RT_GIT_DESCRIBE_RC EQUAL 0 OR RT_GIT_DESCRIBE STREQUAL "")
    set(RT_GIT_DESCRIBE "unknown")
endif()
configure_file(${CMAKE_SOURCE_DIR}/src/engine/build_info.h.in ${CMAKE_BINARY_DIR}/generated/engine/build_info.h @ONLY)
# The engine's own headers are reached from the src root (e.g. `engine/bundle/bundle.h`) as well as
# relative to each file. engine_core used to inherit this only by linking a library that declared it.
target_include_directories(engine_core PUBLIC ${CMAKE_SOURCE_DIR}/src)
target_include_directories(engine_core PUBLIC ${CMAKE_BINARY_DIR}/generated)
target_compile_options(engine_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(engine_core PUBLIC Threads::Threads)

# meshoptimizer (MIT, third_party/meshoptimizer): its lossless vertex and index codecs, for the bundle's
# compact meshes (ADR-0224), and its simplifier, for the road surfaces (road_sheet.cpp, ADR-0805). Built as its own small library so the engine's warnings stay the engine's.
find_package(Git QUIET)
if(NOT EXISTS "${CMAKE_SOURCE_DIR}/third_party/meshoptimizer/src/meshoptimizer.h" AND Git_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} submodule update --init -- third_party/meshoptimizer
                    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
add_library(meshopt_codecs STATIC
    third_party/meshoptimizer/src/vertexcodec.cpp
    third_party/meshoptimizer/src/indexcodec.cpp
    third_party/meshoptimizer/src/simplifier.cpp
    third_party/meshoptimizer/src/allocator.cpp
)
target_include_directories(meshopt_codecs SYSTEM PUBLIC ${CMAKE_SOURCE_DIR}/third_party/meshoptimizer/src)
target_link_libraries(engine_core PUBLIC meshopt_codecs)

# Manifold (Apache-2.0, third_party/manifold, v3.5.5): exact booleans on closed meshes, behind the engine's own words
# MeshBuilder::boolean / mesh.union, mesh.subtract, mesh.intersect (#191 step 3). Only engine/mesh_boolean.cpp includes
# it. Built static, single-threaded, without its 2-D cross sections, tests or bindings; in a function so the switches
# it reads do not leak into the rest of this build.
if(NOT EXISTS "${CMAKE_SOURCE_DIR}/third_party/manifold/CMakeLists.txt" AND Git_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} submodule update --init -- third_party/manifold
                    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
function(rt_add_manifold)
    set(BUILD_SHARED_LIBS OFF)
    set(MANIFOLD_CROSS_SECTION OFF)
    set(MANIFOLD_TEST OFF)
    set(MANIFOLD_PAR OFF)
    set(MANIFOLD_PYBIND OFF)
    set(MANIFOLD_CBIND OFF)
    set(MANIFOLD_JSBIND OFF)
    set(MANIFOLD_DEBUG OFF)
    add_subdirectory(${CMAKE_SOURCE_DIR}/third_party/manifold ${CMAKE_BINARY_DIR}/manifold EXCLUDE_FROM_ALL)
endfunction()
rt_add_manifold()
target_sources(engine_core PRIVATE src/engine/mesh_boolean.cpp)
target_link_libraries(engine_core PRIVATE manifold)

# Dear ImGui (ADR-0011): core + ImGuizmo compile inside engine_core (the
# panels/gizmos live there); platform backends (GLFW/Metal) attach per host.
#
# ON by default (2026-08-16), matching RT_ENABLE_SCRIPTING/AUDIO/PHYSICS. It was
# opt-in, which meant the obvious `cmake -S . -B build` produced an editor whose
# debug overlay was silently absent: backtick still pushes DebugOverlayState (the
# handler is in Application::runFrame, so the editor routes it fine), the state
# just draws nothing, because every ImGui call site is behind #ifdef
# RT_ENABLE_IMGUI. Nothing errors, so it reads as a broken keybinding rather than
# a missing build flag — which cost real time more than once.
#
# The usual reason to gate a submodule feature does not apply: the branch below
# already runs `git submodule update --init` when third_party/imgui is missing.
# The WEB build is the exception: its WebGPU renderer has no ImGui draw backend and viewer_web links
# no platform backend, so ON there failed at link (ImGui_ImplGlfw_* undefined) from the day the default
# flipped (e89ced6b) -- every Deploy Web run since 2026-08-17.
if(EMSCRIPTEN)
    set(RT_IMGUI_DEFAULT OFF)
else()
    set(RT_IMGUI_DEFAULT ON)
endif()
option(RT_ENABLE_IMGUI "Build with the Dear ImGui debug UI" ${RT_IMGUI_DEFAULT})
if(RT_ENABLE_IMGUI)
    set(IMGUI_DIR ${CMAKE_SOURCE_DIR}/third_party/imgui)
    if(NOT EXISTS ${IMGUI_DIR}/imgui.cpp)
        find_package(Git QUIET)
        if(GIT_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/.git)
            message(STATUS "Dear ImGui submodule missing — running 'git submodule update --init'")
            execute_process(
                COMMAND ${GIT_EXECUTABLE} submodule update --init
                        third_party/imgui
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endif()
    if(NOT EXISTS ${IMGUI_DIR}/imgui.cpp)
        message(FATAL_ERROR
            "Dear ImGui submodule not found at third_party/imgui.\n"
            "Fetch it with:  git submodule update --init")
    endif()
    target_sources(engine_core PRIVATE
        ${IMGUI_DIR}/imgui.cpp
        ${IMGUI_DIR}/imgui_draw.cpp
        ${IMGUI_DIR}/imgui_tables.cpp
        ${IMGUI_DIR}/imgui_widgets.cpp
    )
    target_include_directories(engine_core SYSTEM PUBLIC ${IMGUI_DIR})
    target_compile_definitions(engine_core PUBLIC RT_ENABLE_IMGUI=1)

    set(IMGUIZMO_DIR ${CMAKE_SOURCE_DIR}/third_party/ImGuizmo)
    if(EXISTS ${IMGUIZMO_DIR}/src/ImGuizmo.cpp)
        target_sources(engine_core PRIVATE ${IMGUIZMO_DIR}/src/ImGuizmo.cpp)
        target_include_directories(engine_core SYSTEM PRIVATE ${IMGUIZMO_DIR}/src)
        # Vendored third-party source: not our warnings to fix, and it trips
        # -Wnested-anon-types. Same treatment as lua_static below — silencing it
        # per-file keeps OUR warnings visible instead of drowning them.
        set_source_files_properties(${IMGUIZMO_DIR}/src/ImGuizmo.cpp
                                    PROPERTIES COMPILE_OPTIONS "-w")
    else()
        message(WARNING "ImGuizmo submodule missing - editor gizmos disabled; "
                        "run: git submodule update --init third_party/ImGuizmo")
    endif()
endif()

# ============================================================
# Lua scripting (ADR-0023) — pure ANSI-C, builds and runs headless like Jolt, so
# it compiles into engine_core (no GPU/OS deps). Sealed behind ScriptVM; the
# sandbox opens only the pure stdlibs. The lua/lua source ships no build, so we
# compile its core ourselves, excluding the lua.c/luac.c stand-alone mains.
# ============================================================
option(RT_ENABLE_SCRIPTING "Build the Lua scripting layer" ON)
if(RT_ENABLE_SCRIPTING)
    set(LUA_DIR ${CMAKE_SOURCE_DIR}/third_party/lua)
    if(NOT EXISTS ${LUA_DIR}/lua.h)
        find_package(Git QUIET)
        if(GIT_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/.git)
            message(STATUS "Lua submodule missing — running 'git submodule update --init'")
            execute_process(
                COMMAND ${GIT_EXECUTABLE} submodule update --init third_party/lua
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endif()
    if(NOT EXISTS ${LUA_DIR}/lua.h)
        message(FATAL_ERROR
            "Lua submodule not found at third_party/lua.\n"
            "Fetch it with:  git submodule update --init third_party/lua\n"
            "or configure with -DRT_ENABLE_SCRIPTING=OFF to build without scripting.")
    endif()

    file(GLOB LUA_SOURCES ${LUA_DIR}/*.c)
    # lua.c/luac.c are the standalone interpreter/compiler mains; onelua.c is the
    # single-file amalgamation that #includes every other .c — leaving it in the
    # archive defines every Lua symbol twice. Desktop linkers never happened to
    # pull that member, but wasm-ld does and the web link exploded in duplicates.
    list(REMOVE_ITEM LUA_SOURCES ${LUA_DIR}/lua.c ${LUA_DIR}/luac.c ${LUA_DIR}/onelua.c)
    add_library(lua_static STATIC ${LUA_SOURCES})
    target_include_directories(lua_static SYSTEM PUBLIC ${LUA_DIR})
    target_compile_options(lua_static PRIVATE -w)   # vendored C; not our warnings

    # Apple's embedded platforms (visionOS, iOS, tvOS) are sandboxed and do not
    # provide system(), so os.execute fails to COMPILE there. LUA_USE_IOS is
    # Lua's own supported switch for exactly this — loslib.c reads it and stubs
    # l_system out ("Despite claiming to be ISO C, iOS does not implement
    # 'system'"). It also implies LUA_USE_POSIX + LUA_USE_DLOPEN, both fine here.
    # Set it via the platform check rather than patching the submodule.
    if(CMAKE_SYSTEM_NAME MATCHES "^(visionOS|iOS|tvOS|watchOS)$")
        target_compile_definitions(lua_static PRIVATE LUA_USE_IOS=1)
    endif()

    # NOTE: the citysim-specific Lua readers (agent_goals, vehicle_body) are NOT
    # here — they read citysim types, so they live in the `citysim` library
    # (src/apps/citysim/scripting) to keep engine_core free of any app dependency.
    target_sources(engine_core PRIVATE
        src/engine/scripting/script_vm.cpp
        src/engine/scripting/script_modules.cpp
        src/engine/scripting/model_recipes.cpp
        src/engine/scripting/prefab_list.cpp
        src/engine/scripting/procgen_bindings.cpp
        src/engine/scripting/gameplay_bindings.cpp
        src/engine/scripting/script_system.cpp
        src/engine/scripting/lua_json.cpp
        src/engine/scripting/vehicle_spec.cpp
        src/engine/scripting/fleet_lua.cpp      # a level's fleet as the engine reads it: slots, sizes, what the roads are checked against (ADR-0435)
        src/engine/scripting/carry_items.cpp
        src/engine/scripting/trades_lua.cpp
        src/engine/scripting/open_lots_lua.cpp
        src/engine/scripting/lights_lua.cpp
        src/engine/scripting/clouds_lua.cpp
        src/engine/scripting/wetness_lua.cpp     # how the ground fills, dries and looks wet (ADR-0613/0614)
        src/engine/scripting/street_props_spec.cpp
        src/engine/scripting/furniture_library_lua.cpp
        src/engine/scripting/furniture_models_lua.cpp
        src/engine/scripting/tree_recipes_lua.cpp
        src/engine/scripting/settlements_lua.cpp
        src/engine/scripting/particles_lua.cpp
    )
    target_link_libraries(engine_core PUBLIC lua_static)
    target_compile_definitions(engine_core PUBLIC RT_ENABLE_SCRIPTING=1)
endif()

# ============================================================
# driving — the driving model, rebuilt as its own library (#234,
# docs/driving-model-design.md section 3). It is given a lane graph (and, as the
# tasks after #234 land, a rule set and vehicle classes), is told "start this
# trip", steps the traffic and reports events. Links engine_core ONLY and
# includes nothing from citysim, the renderer, the entity world, the physics
# wrapper or Lua; citysim links `driving` (the arrow goes one way: citysim ->
# driving -> engine_core). driving_tests checks the includes of every file in
# src/apps/driving and fails if one reaches past that line.
# ============================================================
add_library(driving STATIC
    src/apps/driving/act.cpp             # speeding up, following and stopping: the move step's formulas (#253)
    src/apps/driving/announce.cpp        # the board: who will be on which crossing point, and when (#262)
    src/apps/driving/conflict.cpp        # who goes first where two cars' paths meet: the one resolver (#263)
    src/apps/driving/decide.cpp         # rules' answers combined into one decision, with its reasons (#252)
    src/apps/driving/driving.cpp
    src/apps/driving/give_way.cpp        # judging the gaps a driver gives way by at junctions; patience (#262)
    src/apps/driving/junction_plan.cpp   # each driver's plan for the junctions ahead: connector, waiting points (#260)
    src/apps/driving/measure.cpp         # the plan's measurements table, counted while the tick runs (#257)
    src/apps/driving/contact.cpp         # body against body on the plan: the one test (measurements, crashes)
    src/apps/driving/notice.cpp         # facts: what a driver can notice, registered by name (#251)
    src/apps/driving/right_of_way.cpp    # who gives way to whom at every junction, worked out at load (#260)
    src/apps/driving/road_rules.cpp      # the graph's regulation kinds bound to the rule set's devices (#251)
    src/apps/driving/room.cpp            # room beyond a junction, asked for and granted one car at a time (#264)
    src/apps/driving/things.cpp          # what is in a driver's way, whatever it is, and going round it (ADR-0451)
    src/apps/driving/lane_change.cpp     # lane changes: the lane the route needs, MOBIL's safe gap, the move (sitting 5)
    src/apps/driving/route.cpp           # a vehicle class bound to the road for the one router (roads/route.h, ADR-0467)
    src/apps/driving/signal_programme.cpp   # the traffic lights' clock: programmes, yellow, a pure function of time (#261)
    src/apps/driving/rule_set.cpp
    src/apps/driving/trace.cpp           # each car's recent decisions, and the driver card (#256)
    src/apps/driving/traffic_state.cpp   # each car's record and each path's cars in order (#249)
    src/apps/driving/trip_places.cpp     # where trips can begin and end, for a host that sends cars anywhere (#255)
    src/apps/driving/vehicle_class.cpp
    src/apps/driving/wait_graph.cpp      # who is waiting for whom, and its loops (#256)
)
target_compile_options(driving PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(driving PUBLIC engine_core)
if(RT_ENABLE_SCRIPTING)
    # The one place the driving library meets Lua: the rule-set reader (#250). Lua comes through engine_core.
    target_sources(driving PRIVATE src/apps/driving/scripting/lua_table_reader.cpp   # what the readers share
                                   src/apps/driving/scripting/rule_set_lua.cpp
                                   src/apps/driving/scripting/rules_lua.cpp          # + the rules, compiled (#252)
                                   src/apps/driving/scripting/vehicle_class_lua.cpp)   # + the vehicles' driving blocks (#248)
endif()

# The driving library's own headless tests: engine_core + driving, never citysim.
add_executable(driving_tests tests/main.cpp tests/test_driving.cpp tests/test_driving_rules.cpp
    tests/test_driving_vehicles.cpp tests/test_driving_traffic.cpp tests/test_driving_notice.cpp
    tests/test_driving_decide.cpp tests/test_driving_route.cpp
    tests/test_driving_tick.cpp     # the three-step tick: speed, following, stopping, arriving (#253)
    tests/test_driving_trace.cpp    # the decision trace, the driver card and the wait-for graph (#256)
    tests/test_driving_measure.cpp  # the measurements table's arithmetic, breaches staged by hand (#257)
    tests/test_driving_trip_places.cpp   # where trips begin and end; routes with no lane change; default limits (#255)
    tests/test_driving_junctions.cpp     # who gives way to whom at load, and each driver's junction plan (#260)
    tests/test_driving_give_way.cpp      # announcing, and giving way at junctions, on synthetic roads (#262)
    tests/test_driving_conflict.cpp      # the one conflict resolver's guarantees: order, consistent, answers, no rings (#263)
    tests/test_driving_control_plan.cpp  # the lab's placement policy on the synthetic grid, and the table from it (#240)
    tests/driving_test_roads.cpp)  # small realistic road networks for the driving tests (#254)
target_include_directories(driving_tests PRIVATE src tests)
target_compile_options(driving_tests PRIVATE -Wall -Wextra)
target_compile_definitions(driving_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(driving_tests PRIVATE engine_core driving)
add_test(NAME driving_tests COMMAND driving_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# ============================================================
# brain — the agent brain's core (docs/agent-brain-design.md, ADR-0440): each
# person's record (intent, plan, doing, what they have), the machine that moves
# them from state to state as assets/scripts/brain.lua says, and the trip
# planner it plans with. It meets the world only through the interfaces in
# brain_skills.h, so it is tested with stand-in skills and is not yet wired
# into the crowd. It includes nothing from the city sim (city_sim.h), the
# renderer, the entity world or the physics wrapper; brain_tests checks the
# includes of every file in src/apps/citysim/brain. The arrows go one way:
# citysim -> brain -> driving -> engine_core.
# The trip planner (trip_plan.cpp, with its Lua reader) is compiled HERE, once,
# and citysim gets it by linking brain: the brain plans with the same planner
# the one-agent lab uses, not a copy.
# ============================================================
add_library(brain STATIC
    src/apps/citysim/trip_plan.cpp             # the trip planner: every way of travelling priced leg by leg (ADR-0415)
    src/apps/citysim/brain/brain.cpp           # the machine: events in, each person moved from state to state
    src/apps/citysim/brain/brain_table.cpp     # the states and transitions, checked and compiled from the data
    src/apps/citysim/brain/brain_states.cpp    # what each state does, registered under its name
    src/apps/citysim/brain/brain_planner.cpp   # the plan layer: the trip planner asked, the answer in fixed legs
    src/apps/citysim/brain/brain_driving.cpp   # the drive skill and the road questions, over the driving library
)
target_compile_options(brain PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(brain PRIVATE src)
target_link_libraries(brain PUBLIC engine_core driving)
if(RT_ENABLE_SCRIPTING)
    target_sources(brain PRIVATE src/apps/citysim/brain/scripting/brain_lua.cpp   # brain.lua
                                 src/apps/citysim/scripting/travel_lua.cpp)       # travel.lua
endif()

# The brain's own headless tests: engine_core + driving + brain, never citysim. Its own program, so the test that
# counts allocations can replace the global operator new without touching any other suite. They run on the shipped
# brain.lua, so they are built only with the scripting layer.
if(RT_ENABLE_SCRIPTING)
    add_executable(brain_tests tests/main.cpp
        tests/brain_fakes.cpp          # stand-in world and skills: deterministic, by the clock
        tests/test_brain_table.cpp     # the record's size; the data's honesty; the shipped brain.lua and travel.lua
        tests/test_brain_trip.cpp      # one person's trips: plan, states and times; interruptions; far and near
        tests/test_brain_scale.cpp     # 1,000 people: the same hash twice; no allocation in a transition
        tests/test_brain_driving.cpp)  # the real drive skill over the driving library
    target_include_directories(brain_tests PRIVATE src tests)
    target_compile_options(brain_tests PRIVATE -Wall -Wextra)
    target_compile_definitions(brain_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
    target_link_libraries(brain_tests PRIVATE engine_core driving brain)
    add_test(NAME brain_tests COMMAND brain_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()

# ============================================================
# citysim — the living-world APPLICATION library (ADR-0060…0066). The agent
# city sim, traffic, places, and its render bridge: an application built ON the
# engine, not part of it. Links engine_core (the only arrow — citysim depends on
# the engine, never the reverse), so a host that wants the living world links
# `citysim`; a plain engine app links only engine_core and carries none of this.
# Headless-safe: no GPU/windowing here (the Jolt-coupled bridges — city_physics
# /vehicles/walkers/player_body — stay in RT_PHYSICS_HOST_SOURCES, compiled per
# host alongside Jolt, exactly as engine_core keeps Jolt systems out).
# ============================================================
add_library(citysim STATIC
    src/apps/citysim/control_policy_file.cpp   # the shared control placement policy, read from its files (ADR-0422)
    src/apps/citysim/city_goals.cpp
    src/apps/citysim/city_roles.cpp
    src/apps/citysim/needs.cpp          # a person's meters and traits (needs.lua, ADR-0679)
    src/apps/citysim/activities.cpp
    src/apps/citysim/rail_sim.cpp   # trains on the road builder's tracks: lines, timetable, carriage poses
    src/apps/citysim/city_rail_riders.cpp   # people taking the train: stations on the streets, who is where
    src/apps/citysim/station_boards.cpp   # the stations' names on their platforms
    src/apps/citysim/station_entrance.cpp   # the pavilion over each station's way in
    src/apps/citysim/rail_board.cpp   # a platform's departure board: next trains, minutes away
    src/apps/citysim/city_map_raster.cpp  # the map tool's picture: the city SVG, rasterized (nanosvg)
    src/apps/citysim/places.cpp          # places layer: buildings → routable POIs (ADR-0066)
    src/apps/citysim/place_kinds.cpp     # what kind each place is, its tags, a home's dwellings (places.lua)
    src/apps/citysim/households.cpp      # ages, life stages, households in the dwellings (people.lua)
    src/apps/citysim/relationships.cpp   # surface-level social graph (ADR-0066)
    src/apps/citysim/city_sim.cpp
    src/apps/citysim/city_walk_points.cpp   # the sim's walk points: places on the road model's walks (the street map's nodes were)
    src/apps/citysim/city_driving.cpp   # the drivers handed to the new driving model (v2, #255)
    src/apps/citysim/city_buses.cpp   # the people on the buses (ADR-0484)
    src/apps/citysim/city_bus_cabin.cpp   # the bus's rules for a rider (ADR-0486)
    src/apps/citysim/city_car.cpp       # a household's car as one entity: its components (ADR-0444)
    src/apps/citysim/city_poses.cpp     # where the city's bodies are each fixed step: cars and walkers (ADR-0454)
    src/apps/citysim/city_render.cpp
    src/apps/citysim/city_driving_verbs.cpp   # the driving's questions on the control channel (ADR-0758)
    src/apps/citysim/city_spectate.cpp   # spectate camera: cycle + follow NPCs (headless-safe)
    # (trip_plan.cpp, the trip planner, is compiled in the `brain` library above, which citysim links)
    src/apps/citysim/city_brain.cpp      # the resident with the agent brain: the world, walking and driving for real (ADR-0441)
    src/apps/citysim/city_brain_system.cpp   # ...seen and told: brain?, goto, the markers and the plan drawn
    src/apps/citysim/brain_people.cpp    # the brain's people from the city's own households (ADR-0490)
    src/apps/citysim/city_traffic_audio.cpp   # ambient traffic engine note (voice pool)
    src/apps/citysim/city_meshes.cpp
)
target_compile_options(citysim PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(citysim PUBLIC engine_core driving brain)   # driving: the new driving model (citysim.driving = "v2"); brain: the trip planner
if(RT_ENABLE_SCRIPTING)
    # The citysim-specific Lua readers (moved out of engine_core): they turn Lua
    # goal/fleet tables into citysim types, so they belong to the app, not the core.
    target_sources(citysim PRIVATE
        src/apps/citysim/scripting/agent_goals.cpp
        src/apps/citysim/scripting/activities_lua.cpp
        src/apps/citysim/scripting/roles_lua.cpp
        src/apps/citysim/scripting/needs_lua.cpp
        src/apps/citysim/scripting/place_kinds_lua.cpp
        src/apps/citysim/scripting/people_lua.cpp
        # (travel_lua.cpp, travel.lua's reader, is compiled in the `brain` library with the planner it reads for)
        src/apps/citysim/scripting/vehicle_body.cpp
    )
endif()

# ============================================================
# The LANES road builder (ADR-0083, folded into the roads module by ADR-0089):
# lanes as the atomic paved object, footprints by polygon union, one constrained
# Delaunay over every lane outline, heights by projection onto the owning spine.
# There is no lab and no separate library any more — it builds inside engine_core,
# the only road builder since the lattice retired (2026-10-14). Its two geometry deps
# (Clipper2, CDT: pinned submodules, reached only through roads/lanes/geom2d.cpp)
# are required.
# ============================================================
option(RT_BUILD_ROADS_LANES "Build the lanes road builder (needs the Clipper2 and CDT submodules)" ON)
# The city planner: design a city as data (a road graph and blocks with a use),
# score it with the engine's own parcel walk and router, draw it (ADR-0092).
# Engine-only — it plans a city, it does not build one, so no roads builder here.
add_executable(city_plan tools/city_plan.cpp)
target_include_directories(city_plan PRIVATE src)
target_compile_options(city_plan PRIVATE -Wall -Wextra)
target_link_libraries(city_plan PRIVATE engine_core citysim)   # citysim: the bus network (local routes on the island's map)

if(RT_BUILD_ROADS_LANES)
    foreach(dep IN ITEMS Clipper2 CDT)
        if(NOT EXISTS "${CMAKE_SOURCE_DIR}/third_party/${dep}/LICENSE" AND Git_FOUND)
            message(STATUS "roads/lanes: fetching third_party/${dep} submodule")
            execute_process(COMMAND ${GIT_EXECUTABLE} submodule update --init -- third_party/${dep}
                            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endforeach()
    if(EXISTS "${CMAKE_SOURCE_DIR}/third_party/Clipper2/CPP/CMakeLists.txt" AND EXISTS "${CMAKE_SOURCE_DIR}/third_party/CDT/CDT/CMakeLists.txt")
        set(CLIPPER2_UTILS OFF CACHE BOOL "" FORCE)
        set(CLIPPER2_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(CLIPPER2_TESTS OFF CACHE BOOL "" FORCE)
        add_subdirectory(third_party/Clipper2/CPP EXCLUDE_FROM_ALL)
        add_subdirectory(third_party/CDT/CDT EXCLUDE_FROM_ALL)
        # third-party headers are system headers: the engine's -Wpedantic is for the engine
        get_target_property(_clipper_inc Clipper2 INTERFACE_INCLUDE_DIRECTORIES)
        set_target_properties(Clipper2 PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_clipper_inc}")
        get_target_property(_cdt_inc CDT INTERFACE_INCLUDE_DIRECTORIES)
        set_target_properties(CDT PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_cdt_inc}")

        target_sources(engine_core PRIVATE
            src/engine/procgen/city/roads/lanes/geom2d.cpp
            src/engine/procgen/city/roads/lanes/road_graph_spec.cpp
            src/engine/procgen/city/roads/lanes/terrain_recipe.cpp
            src/engine/procgen/city/roads/lanes/polyline_ops.cpp
            src/engine/procgen/city/roads/lanes/lane_expand.cpp
            src/engine/procgen/city/roads/lanes/walk_lanes.cpp   # the walks for people on foot, from the drawn pavement (ADR-0465)
            src/engine/procgen/city/roads/lanes/vertical_profile.cpp
            src/engine/procgen/city/roads/lanes/road_design.cpp
            src/engine/procgen/city/roads/lanes/deck_height.cpp
            src/engine/procgen/city/roads/lanes/pavement.cpp
            src/engine/procgen/city/roads/lanes/road_levels.cpp   # which roads are one surface and which pass over (ADR-0794)
            src/engine/procgen/city/roads/lanes/terrain_conform.cpp
            src/engine/procgen/city/roads/lanes/lanes.cpp
            src/engine/procgen/city/roads/lanes/deck_mesh.cpp
            src/engine/procgen/city/roads/lanes/road_sheet.cpp
            src/engine/procgen/city/roads/lanes/lanes_export.cpp
            src/engine/procgen/city/roads/lanes/block_audit.cpp
            src/engine/procgen/city/roads/lanes/interchange.cpp
            src/engine/procgen/city/roads/lanes/city_producer.cpp
            src/engine/procgen/city/roads/lanes/lots_producer.cpp
            src/engine/procgen/city/roads/lanes/lane_graph_build.cpp   # the lane graph from the built lanes (#237)
            src/engine/procgen/city/roads/lanes/lane_graph_connect.cpp   # the paths through its junctions (#238)
            src/engine/procgen/city/roads/lanes/lane_graph_crossings.cpp   # where they cross, join and split (#239)
            src/engine/procgen/city/roads/lanes/swept_body.cpp   # the ground a long body covers along a path (#284)
            src/engine/procgen/city/roads/lanes/lane_level.cpp   # the lane graph as a table built from the road model (ADR-0426)
            src/engine/procgen/city/roads/lanes/road_model_cache.cpp   # a level's built road model saved and read back (ADR-0429)
            src/engine/procgen/city/roads/lanes/control_plan.cpp   # every junction's control and every road's limit, planned (#240)
            src/engine/procgen/city/roads/lanes/road_layout.cpp   # the road file's junctions and streets, with ids (ADR-0417)
            src/engine/procgen/city/roads/road_model.cpp   # the one road model, assembled from a build (ADR-0417)
            src/engine/procgen/city/roads/route.cpp   # the one route-finder over the lane level, cars and walkers (ADR-0467)
            src/engine/procgen/city/roads/bus_planner.cpp   # a town's bus lines laid over the road model (ADR-0482)
            src/engine/procgen/city/roads/road_problem.cpp   # a problem the road build found, as a record (ADR-0438)
            src/engine/procgen/city/roads/vehicle_size.cpp   # the body a road is checked against per vehicle tag (ADR-0435)
            src/engine/procgen/city/roads/lane_turns.cpp   # which turns a junction offers, which lane takes each (ADR-0426)
            src/engine/procgen/city/roads/control_signs.cpp   # the signs that follow from its facts (ADR-0424)
            src/engine/procgen/city/roads/lanes_builder.cpp
        )
        target_link_libraries(engine_core PRIVATE Clipper2 CDT::CDT)
        # Consumers ask "is the lanes builder in this build?", never "is the lab enabled?"
        target_compile_definitions(engine_core PUBLIC RT_ROADS_LANES=1)

        # Headless hosts: the same builder, no window.
        add_executable(lanes_tool tools/lanes_tool.cpp)
        target_include_directories(lanes_tool PRIVATE src)
        target_compile_options(lanes_tool PRIVATE -Wall -Wextra)
        target_link_libraries(lanes_tool PRIVATE engine_core citysim)

        add_executable(lanes_tests tests/main.cpp tests/test_lanes.cpp
            tests/test_control_plan.cpp   # every junction's control and every road's limit, planned and carried (#240)
            tests/test_road_model.cpp     # the road file's layout and the one road model (ADR-0417)
            tests/test_road_paint.cpp)    # the road paint is read off the road model (ADR-0431)
        target_include_directories(lanes_tests PRIVATE src tests)
        target_compile_options(lanes_tests PRIVATE -Wall -Wextra)
        target_compile_definitions(lanes_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
        target_link_libraries(lanes_tests PRIVATE engine_core citysim CDT::CDT)
        add_test(NAME lanes_tests COMMAND lanes_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    else()
        # The lanes builder is the ONLY road builder (the lattice retired 2026-10-14): no submodules, no roads.
        message(FATAL_ERROR "roads/lanes: Clipper2/CDT submodules missing (git submodule update --init) -- the lanes builder is the engine's only road builder")
    endif()
endif()

# ============================================================
# rt_bake (ADR-0084): prebuild a level's bundle from the command line — the same bakeLevel() the
# editor's "Bake level cache" button calls. Producers register from whichever producer libraries
# are linked in; a build with none prints "no producers are registered in this build".
# ============================================================
# rt_erode (ADR-0123): a level's terrain through the erosion stages, grids out for tools/erosion_preview.py
add_executable(rt_erode tools/rt_erode.cpp)
target_link_libraries(rt_erode PRIVATE engine_core Threads::Threads)
target_include_directories(rt_erode PRIVATE src)

add_executable(rt_bake tools/rt_bake.cpp)
target_link_libraries(rt_bake PRIVATE engine_core Threads::Threads)
target_include_directories(rt_bake PRIVATE src)

# The sign kit (ahead of #241): US road signs as data (assets/scripts/signs_us.lua over sign_kit.lua), faces drawn
# into the road-sign atlas (ADR-0110), models from the mesh words. sign_tool writes the gallery (out/signlab);
# sign_tests: every sign builds, passes the mesh audit, is deterministic, and a sign written only in Lua builds.
if(RT_ENABLE_SCRIPTING)
    target_sources(engine_core PRIVATE src/engine/procgen/world/sign_kit.cpp src/engine/scripting/sign_kit_lua.cpp)
    add_executable(sign_tool tools/sign_tool.cpp)
    target_include_directories(sign_tool PRIVATE src)
    target_compile_options(sign_tool PRIVATE -Wall -Wextra)
    target_link_libraries(sign_tool PRIVATE engine_core)
    add_executable(sign_tests tests/main.cpp tests/test_sign_kit.cpp)
    target_include_directories(sign_tests PRIVATE src tests)
    target_compile_options(sign_tests PRIVATE -Wall -Wextra)
    target_link_libraries(sign_tests PRIVATE engine_core)
    add_test(NAME sign_tests COMMAND sign_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()

# ============================================================
# Audio (ADR-0069) — miniaudio, a single-header C submodule pinned at a
# release tag, sealed behind AudioEngine. Cross-platform and device-optional
# (null-device fallback, or Manual mode with no device at all), so it builds
# and tests headless. OFF leaves the AudioEngine stub in place (silence) —
# audio_engine.cpp compiles either way, so the engine API is always present.
# Skipped under Emscripten until the web audio path is designed.
# ============================================================
option(RT_ENABLE_AUDIO "Build the miniaudio-backed audio engine" ON)
if(RT_ENABLE_AUDIO AND NOT EMSCRIPTEN)
    set(MINIAUDIO_DIR ${CMAKE_SOURCE_DIR}/third_party/miniaudio)
    if(NOT EXISTS ${MINIAUDIO_DIR}/miniaudio.h)
        find_package(Git QUIET)
        if(GIT_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/.git)
            message(STATUS "miniaudio submodule missing — running 'git submodule update --init'")
            execute_process(
                COMMAND ${GIT_EXECUTABLE} submodule update --init third_party/miniaudio
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endif()
    if(NOT EXISTS ${MINIAUDIO_DIR}/miniaudio.h)
        message(FATAL_ERROR
            "miniaudio submodule not found at third_party/miniaudio.\n"
            "Fetch it with:  git submodule update --init third_party/miniaudio\n"
            "or configure with -DRT_ENABLE_AUDIO=OFF to build without audio.")
    endif()
    # The single implementation TU, compiled as C with warnings off (the Lua
    # pattern). dl/pthread/m are miniaudio's documented Linux link deps.
    add_library(miniaudio_static STATIC src/engine/audio/miniaudio_impl.c)
    target_include_directories(miniaudio_static SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/third_party)
    target_compile_options(miniaudio_static PRIVATE -w)
    target_link_libraries(miniaudio_static PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
    if(NOT APPLE AND NOT WIN32)
        target_link_libraries(miniaudio_static PUBLIC m)
    endif()
    if(APPLE)
        target_link_libraries(miniaudio_static PUBLIC
            "-framework CoreFoundation" "-framework CoreAudio"
            "-framework AudioToolbox")
    endif()

    # On Apple's EMBEDDED platforms miniaudio's Core Audio backend drives
    # AVAudioSession, which is Objective-C — so the single TU has to be compiled
    # as Objective-C or it fails on the first Foundation header ("expected
    # identifier or '('", the compiler meeting @class in a .c file). macOS does
    # not need this: its Core Audio path is plain C. Compiling as OBJC rather
    # than renaming the file keeps one source serving every platform.
    if(CMAKE_SYSTEM_NAME MATCHES "^(visionOS|iOS|tvOS|watchOS)$")
        enable_language(OBJC)
        set_source_files_properties(src/engine/audio/miniaudio_impl.c
                                    PROPERTIES LANGUAGE OBJC)
        target_link_libraries(miniaudio_static PUBLIC "-framework AVFoundation")
    endif()

    target_link_libraries(engine_core PUBLIC miniaudio_static)
    target_compile_definitions(engine_core PUBLIC RT_ENABLE_AUDIO=1)
endif()

# ============================================================
# Tracy profiler (ADR-0068) — off by default. When ON: compile the Tracy
# client into engine_core and define RT_ENABLE_PROFILER, which turns the
# RT_PROFILE_* macros (src/profile.h) into real zones. Capture by connecting
# the Tracy UI to the running process (works headless, over the network).
# ============================================================
option(RT_ENABLE_PROFILER "Build with the Tracy profiler client" OFF)
if(RT_ENABLE_PROFILER)
    set(TRACY_DIR ${CMAKE_SOURCE_DIR}/third_party/tracy)
    if(NOT EXISTS ${TRACY_DIR}/CMakeLists.txt)
        find_package(Git QUIET)
        if(GIT_FOUND AND EXISTS ${CMAKE_SOURCE_DIR}/.git)
            message(STATUS "Tracy submodule missing — running 'git submodule update --init'")
            execute_process(
                COMMAND ${GIT_EXECUTABLE} submodule update --init third_party/tracy
                WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
        endif()
    endif()
    if(NOT EXISTS ${TRACY_DIR}/CMakeLists.txt)
        message(FATAL_ERROR
            "Tracy submodule not found at third_party/tracy.\n"
            "Fetch it with:  git submodule update --init third_party/tracy\n"
            "or configure with -DRT_ENABLE_PROFILER=OFF.")
    endif()
    # Record only while a profiler UI is connected, so an instrumented build
    # left running doesn't grow an unbounded event buffer.
    set(TRACY_ON_DEMAND ON CACHE BOOL "" FORCE)
    add_subdirectory(third_party/tracy ${CMAKE_BINARY_DIR}/tracy)
    target_link_libraries(engine_core PUBLIC TracyClient)
    target_compile_definitions(engine_core PUBLIC RT_ENABLE_PROFILER=1)
endif()

# Offline path-tracer sources (the tracer's own scene/camera/image stack).
set(CORE_SOURCES
    src/image.cpp
    src/camera.cpp
    src/material.cpp
    src/scene.cpp
    src/instance.cpp
    src/level_scene.cpp
    src/path_tracer.cpp
)

# ============================================================
# Offline path tracer (no GPU dependencies)
# ============================================================
add_executable(raytracer
    src/main.cpp
    ${CORE_SOURCES}
)
target_compile_options(raytracer PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(raytracer PRIVATE engine_core)

# ============================================================
# Unit tests (no GPU dependencies)
# ============================================================
add_executable(run_tests
    tests/main.cpp
    tests/test_bundle.cpp
    tests/test_lane_graph.cpp
    tests/test_lot_cache.cpp
    tests/test_math.cpp
    tests/test_tolerance_literals.cpp
    tests/test_slot_map.cpp
    tests/test_sparse_set.cpp
    tests/test_world.cpp
    tests/test_clock.cpp
    tests/test_control_channel.cpp
    tests/test_field_report.cpp
    tests/test_weather_cycle.cpp
    tests/test_cloud_map.cpp
    tests/test_weather_sim.cpp
    tests/test_wetness.cpp
    tests/test_far_traveller.cpp
    tests/test_editor_home_view.cpp
    tests/test_vehicle_audio.cpp
    tests/test_particles.cpp
    tests/test_frame_stats.cpp
    tests/test_event_bus.cpp
    tests/test_debug_draw.cpp
    tests/test_skeleton.cpp
    tests/test_skin.cpp
    tests/test_character_kit.cpp
    tests/test_posed_character.cpp
    tests/test_gaze.cpp
    tests/test_fit.cpp
    tests/test_limbs.cpp
    tests/test_kit_body.cpp
    tests/test_input_map.cpp
    tests/test_ui_text.cpp   # the game UI's words; the watch's readouts (ADR-0250/0251)
    src/renderer/null_renderer.cpp   # Renderer::create (the UI kit's textures, uploaded nowhere)
    tests/test_player_input.cpp
    tests/test_camera.cpp
    tests/test_follow_camera.cpp
    tests/test_scene_camera.cpp
    tests/test_camera_store.cpp
    tests/test_recent_scenes.cpp
    tests/test_lens.cpp
    tests/test_level_scene.cpp
    tests/test_pbr_lighting.cpp
    tests/test_level_writer.cpp
    tests/test_hosted_window.cpp
    tests/test_properties.cpp
    tests/test_undo.cpp
    tests/test_hierarchy.cpp
    tests/test_job_system.cpp
    tests/test_sim_phase.cpp
    tests/test_frustum.cpp
    tests/test_day_night.cpp
    tests/test_sky_chart.cpp
    tests/test_terrain_horizon.cpp
    tests/test_tracer_sky.cpp
    tests/test_city_svg.cpp
    tests/test_teleport.cpp
    tests/test_cube_faces.cpp
    tests/test_path_tracer.cpp
    tests/test_asset_manager.cpp
    tests/test_mesh_builder.cpp
    tests/test_mesh_unwrap.cpp
    tests/test_mesh_bake.cpp
    tests/test_vehicle_damage.cpp
    tests/test_vehicle_fuel.cpp
    tests/test_carry_stow.cpp
    tests/test_camera_frame.cpp
    tests/test_trades.cpp
    tests/test_lights.cpp
    tests/test_sky_atmosphere.cpp
    tests/test_light_clusters.cpp
    tests/test_draw_index.cpp
    tests/test_light_jump.cpp
    tests/test_luminance_meter.cpp
    tests/test_gpu_pass_times.cpp
    tests/test_cloud_march_params.cpp
    tests/test_temporal_aa.cpp
    tests/test_room_grids.cpp      # where a building's room probes stand (room-probes plan step 1)
    tests/test_room_probe_pool.cpp # which slots each room grid has, and how far its light counts
    tests/test_danger_dodge.cpp
    tests/test_mesh_surfaces.cpp
    tests/test_cube_sphere.cpp
    tests/test_noise.cpp
    tests/test_terrain.cpp
    tests/test_sea_rings.cpp
    tests/test_sea_state.cpp
    tests/test_seabed.cpp
    tests/test_sea_waves.cpp
    tests/test_lsystem.cpp
    tests/test_tree.cpp
    tests/test_rock.cpp
    tests/test_planet.cpp
    tests/test_atmosphere.cpp
    tests/test_scatter.cpp
    tests/test_polymesh.cpp
    tests/test_vehicle_kit.cpp
    tests/test_terrain_route.cpp
    tests/test_sdf.cpp
    tests/test_city.cpp
    tests/test_surface_maps.cpp
    tests/test_vehicle_lamps.cpp
    tests/test_model_importer.cpp
    tests/test_instancing.cpp
    tests/test_instance_tlas.cpp
    tests/test_texture_field.cpp
    tests/test_terrain_field.cpp
    tests/test_regrade.cpp
    tests/test_earthwork.cpp
    tests/test_winding.cpp
    tests/test_see_through.cpp
    tests/test_road_semantics.cpp
    tests/test_road_layers.cpp
    tests/test_road_offset.cpp
    tests/test_building_lod.cpp
    tests/test_road_builder.cpp
    tests/test_gpu_vertex.cpp
    tests/test_road_graph_order.cpp
    tests/test_road_rules.cpp
    tests/test_road_weld.cpp
    tests/test_road_spec.cpp
    tests/test_street_furniture.cpp
    tests/test_tree_room.cpp
    tests/test_bus_lines.cpp
    tests/test_bus_ride.cpp
    tests/test_street_signs.cpp
    tests/test_editable_curve.cpp
    tests/test_curve.cpp
    tests/test_curve_edit.cpp
    tests/test_curb_return.cpp
    tests/test_animation_path.cpp
    tests/test_terrain_lod.cpp
    tests/test_height_pyramid.cpp
    tests/test_residency.cpp
    tests/test_terrain_async.cpp
    tests/test_perception.cpp
    tests/test_agent_memory.cpp
    tests/test_state_machine.cpp
    tests/test_cascade_fit.cpp
    tests/test_mesh_clusters.cpp
    tests/test_fall_respawn.cpp
    tests/test_city_sim.cpp
    tests/test_city_goals.cpp
    tests/test_rail_sim.cpp
    tests/test_rail_riders.cpp
    tests/test_island_rail.cpp
    tests/test_city_perception.cpp
    tests/test_driver_agent.cpp
    tests/test_lane_follow.cpp
    tests/test_traffic_sense.cpp
    tests/test_city_fleet.cpp
    tests/test_city_drive.cpp
    tests/test_city_render.cpp
    tests/test_city_parking.cpp
    tests/test_city_deck_height.cpp
    tests/test_city_possess.cpp
    tests/test_city_flow.cpp
    tests/test_city_spectate.cpp
    tests/test_trip_plan.cpp
    tests/test_places.cpp
    tests/test_screen_project.cpp
    tests/test_relationships.cpp
    tests/test_city_lots.cpp
    tests/test_site_plan.cpp
    tests/test_core_plan.cpp
    tests/test_space_graph.cpp
    tests/test_circulation.cpp
    tests/test_mass_stack.cpp
    tests/test_cells.cpp
    tests/test_implicit.cpp
    tests/test_mesh_mass.cpp
    tests/test_envelope.cpp
    tests/test_section.cpp
    tests/test_floor_zones.cpp
    tests/test_tree_recipe.cpp
    tests/test_room_plan.cpp
    tests/test_ladders.cpp
    tests/test_furniture.cpp
    tests/test_flatten_grade.cpp
    tests/test_architect.cpp
    tests/test_erosion_gpu.cpp
    tests/test_city_plan.cpp
    tests/test_road_signs.cpp
    tests/test_island_links.cpp
    ${CORE_SOURCES}
)
target_compile_options(run_tests PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(run_tests PRIVATE citysim engine_core)
target_include_directories(run_tests PRIVATE src tests)   # engine headers include each other from the src root
# Tests read source-tree files (scripts, levels, fixtures) through RT_SOURCE_DIR.
target_compile_definitions(run_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
if(RT_ENABLE_SCRIPTING)
    target_sources(run_tests PRIVATE
        tests/test_script_vm.cpp
        tests/test_mesh_lua_words.cpp
        tests/test_model_nodes.cpp      # a model's tree of nodes: the record, Lua, the bake and the loader (#191)
        tests/test_model_markers.cpp    # a model's markers and its table of materials (#191)
        tests/test_model_uses.cpp       # one model placed inside another, stored once (#191)
        tests/test_model_motion.cpp     # how a node may move, poses, and the rig tables (#191)
        tests/test_model_levels.cpp     # a model's levels of detail (#191)
        tests/test_mesh_shape.cpp       # triangle shape and left-against-right measures (#191)
        tests/test_model_shapes.cpp     # a model's collision shapes on its nodes (#191)
        tests/test_model_file.cpp       # a model written to a glTF file and read back (#191)
        tests/test_model_store.cpp      # the model store and the list of named models (#191)
        tests/test_prefab.cpp           # the prefab list, a model's draws by distance, stamping one entity (#191)
        tests/test_prefab_use.cpp       # what a person can do to a stamped prefab: uses read, written and done (#191)
        tests/test_facade_kit.cpp       # a building in a facade kit: its pieces, its frame, its open floors (#308)
        tests/test_openings.cpp         # openings.lua: a hole through a wall with a frame and a pane (#191)
        tests/test_script_modules.cpp
        tests/test_script_system.cpp
        tests/test_gun_script.cpp
        tests/test_flora.cpp
        tests/test_agent_goals.cpp
        tests/test_vehicle_body.cpp
        tests/test_interaction.cpp
        tests/test_spot_book.cpp)
    # Lets the gun test read the actual shipped assets/scripts/gun.lua.
    target_compile_definitions(run_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
endif()
if(RT_ENABLE_AUDIO AND NOT EMSCRIPTEN)
    # Headless audio tests: Manual mode (no device), the mix pumped by hand.
    target_sources(run_tests PRIVATE tests/test_audio.cpp)
endif()
enable_testing()
# from the repo: the tests read assets/ by relative path (street names, the sign font, places)
add_test(NAME unit_tests COMMAND run_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

# ============================================================
# Content gate: every SHIPPED level is playable (AGENTS.md § Playable Scenes)
# ============================================================
# Its own binary, and its own ctest entry, because it is a different KIND of
# test: it runs the real procgen for the levels (assets/levels/tests/ on push, the scenes nightly: ADR-0671), which
# costs minutes where the unit suite costs seconds. Folding it into run_tests
# would make the fast loop slow enough that people stop running it — and a gate
# nobody runs is the failure this whole file guards against. CI runs `ctest`,
# so it is gated there either way.
add_executable(level_tests
    tests/main.cpp
    tests/test_levels_playable.cpp
    tests/test_traffic_lab_v2.cpp   # the traffic lab driven by the new model; a v1 level's state unchanged (#255, #235)
    tests/test_brain_lab.cpp        # one resident with the agent brain makes a whole trip between markers (ADR-0441)
    tests/test_prefab_street_gi.cpp # the test world grows its glass office and punched ones, with lit rooms (room-probes step 0)
    tests/test_prefab_street_crowd.cpp # the test street's walks and walkers, on its own hand-drawn blocks (#377)
    tests/test_city_crowd.cpp       # ci_town's crowd on the new driving (river_town's until ADR-0671; ADR-0457)
    tests/test_city_brain.cpp       # the brain runs every household of ci_town (RT_BRAIN_LEVEL: the island), far by attention (ADR-0496, 0670)
    tests/test_city_cars.cpp        # ci_town's household cars keep their rules: no jumps, trips set off, nothing stranded (ADR-0742..)
    tests/test_bus_study.cpp        # why so few ride the buses: every plan watched (a study, 2026-12-02)
    tests/test_walk_join_levels.cpp # where a place joins the walks: the street map's look-ups beside the one query (ADR-0468)
    # Drives the real LevelLoader, which needs a Renderer. NullRenderer
    # satisfies Renderer::create() without a GPU (exactly one create() is linked
    # per target, and this target links no backend).
    src/renderer/null_renderer.cpp
    ${CORE_SOURCES}
)
target_compile_options(level_tests PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(level_tests PRIVATE citysim engine_core)
# Reads assets/levels + assets/scripts from the source tree, like the game does.
target_compile_definitions(level_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
# from the repo: the tests read assets/ by relative path (street names, the sign font, places)
# TWO ENTRIES, split by source file (ADR-0600, #371): run whole, the push run hit the 1800 s cap on every run from
# 2026-11-25 to 2026-12-02 on both platforms, stopping in traffic_lab_v2 with 22 cases never run.
#  - levels: every case of test_levels_playable.cpp (the shipped levels loaded ONCE, ~790 s cold on a runner, and the
#    cities' cases): 1604 s on the 2026-12-02 run;
#  - labs: the rest (traffic_lab_v2, brain_lab, walk_join). On push the island cases (island_brain, bus_study: a heavy
#    level) and river_town's crowd cases (half an hour of the town's day: 7 min on 24 cores, past the cap on a runner)
#    return at once (tests/level_heavy.h); the nightly runs them.
# The nightly runs the same groups as its own jobs. Loading every shipped city is minutes of procgen: 1800 s each.
add_test(NAME level_tests_levels COMMAND level_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(level_tests_levels PROPERTIES TIMEOUT 1800 ENVIRONMENT "RT_TEST_FILE=test_levels_playable")
add_test(NAME level_tests_labs COMMAND level_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(level_tests_labs PROPERTIES TIMEOUT 1800 ENVIRONMENT "RT_TEST_FILE=!test_levels_playable")

# ============================================================
# Headless demos (tools/): small programs that show the engine systems in
# action without a GPU or an audio device — the path tracer renders the
# DebugDraw ribbons to a PNG, and Manual-mode audio mixes a spatial scene to
# a WAV. Handy on CI/remote machines; also fine on a dev box.
# ============================================================
option(RT_BUILD_DEMOS "Build the headless demo tools" ON)
if(RT_BUILD_DEMOS)
    add_executable(debug_draw_demo tools/debug_draw_demo.cpp ${CORE_SOURCES})
    target_include_directories(debug_draw_demo PRIVATE src)
    target_compile_options(debug_draw_demo PRIVATE -Wall -Wextra)
    target_link_libraries(debug_draw_demo PRIVATE engine_core)

    # Three posed mannequins path-traced to a still (character-posing-plan P0).
    add_executable(pose_demo tools/pose_demo.cpp ${CORE_SOURCES})
    target_include_directories(pose_demo PRIVATE src)
    target_compile_options(pose_demo PRIVATE -Wall -Wextra)
    target_link_libraries(pose_demo PRIVATE engine_core)

    # Rigid vs CPU-skinned bend, side by side (character-posing-plan P2).
    add_executable(skin_demo tools/skin_demo.cpp ${CORE_SOURCES})
    target_include_directories(skin_demo PRIVATE src)
    target_compile_options(skin_demo PRIVATE -Wall -Wextra)
    target_link_libraries(skin_demo PRIVATE engine_core)

    # the low-poly people walking through the engine's skinning (ADR-0684)
    add_executable(character_demo tools/character_demo.cpp ${CORE_SOURCES})
    target_include_directories(character_demo PRIVATE src)
    target_compile_options(character_demo PRIVATE -Wall -Wextra)
    target_link_libraries(character_demo PRIVATE engine_core)

    if(RT_ENABLE_AUDIO AND NOT EMSCRIPTEN)
        add_executable(audio_demo tools/audio_demo.cpp)
        target_include_directories(audio_demo PRIVATE src)
        target_compile_options(audio_demo PRIVATE -Wall -Wextra)
        target_link_libraries(audio_demo PRIVATE engine_core)
    endif()
endif()

# The physics->sound chain, audible (ADR-0071): Jolt contacts -> EventBus ->
# procedural impact cues -> a WAV. Needs both physics and audio, so it is
# declared with the physics block below (after the Jolt target exists).

# ============================================================
# Physics (Jolt) — cross-platform C++, builds and runs headless (ADR-0012).
# Jolt's PUBLIC compile definitions propagate to anything linking the `Jolt`
# target, so the JPH_* config stays consistent automatically.
# ============================================================
option(RT_ENABLE_PHYSICS "Build Jolt physics and its headless tests" ON)
if(RT_ENABLE_PHYSICS)
    # The Jolt submodule isn't fetched by a plain clone/branch sync. If it's
    # missing, try to initialize it; otherwise fail with a clear instruction
    # rather than a cryptic add_subdirectory error.
    set(JOLT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/JoltPhysics)
    if(NOT EXISTS ${JOLT_DIR}/Build/CMakeLists.txt)
        find_package(Git QUIET)
        if(GIT_FOUND AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/.git)
            message(STATUS "Jolt submodule missing — running 'git submodule update --init'")
            execute_process(
                COMMAND ${GIT_EXECUTABLE} submodule update --init
                        third_party/JoltPhysics
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
        endif()
    endif()
    if(NOT EXISTS ${JOLT_DIR}/Build/CMakeLists.txt)
        message(FATAL_ERROR
            "Jolt physics submodule not found at third_party/JoltPhysics.\n"
            "Fetch it with:  git submodule update --init\n"
            "or configure with -DRT_ENABLE_PHYSICS=OFF to build without physics.")
    endif()

    # Configure Jolt before pulling it in. Keep it from clobbering global flags
    # or forcing LTO; single precision (ADR-0005 deferral); drop unused bits.
    set(OVERRIDE_CXX_FLAGS OFF CACHE BOOL "" FORCE)
    set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
    set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
    set(ENABLE_OBJECT_STREAM OFF CACHE BOOL "" FORCE)
    set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF CACHE BOOL "" FORCE)
    set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
    set(DOUBLE_PRECISION OFF CACHE BOOL "" FORCE)
    set(CROSS_PLATFORM_DETERMINISTIC ${RT_DETERMINISTIC_FP} CACHE BOOL "" FORCE)   # (RT_DETERMINISTIC_FP, above)
    add_subdirectory(third_party/JoltPhysics/Build ${CMAKE_BINARY_DIR}/jolt)

    # Jolt.cmake does `target_compile_options(Jolt PUBLIC -pthread)` on every
    # non-Windows platform, so the flag reaches EVERY language compiled in any
    # target that links Jolt. swiftc rejects it outright ("Driver threw unknown
    # argument: '-pthread'"), which breaks the visionOS app the moment its Swift
    # entry point shares a target with the engine.
    #
    # Re-scope Jolt's interface so the flag only reaches the C-family languages
    # it was meant for, rather than patching the submodule or dropping Swift into
    # a separate target to dodge it. C/C++/ObjC++ still get it exactly as before.
    get_target_property(_jolt_opts Jolt INTERFACE_COMPILE_OPTIONS)
    if(_jolt_opts)
        list(REMOVE_ITEM _jolt_opts "-pthread")
        list(APPEND _jolt_opts "$<$<COMPILE_LANGUAGE:C,CXX,OBJC,OBJCXX>:-pthread>")
        set_target_properties(Jolt PROPERTIES INTERFACE_COMPILE_OPTIONS "${_jolt_opts}")
    endif()

    # The physics-host source set every host target (viewer, editor_app,
    # viewer_web) compiles alongside engine_core: the Jolt world + job adapter,
    # the gameplay systems that need it, drivable vehicles, and the living-world
    # citysim bridges (ADR-0062/0063). Defined once so the three targets cannot
    # drift apart.
    set(RT_PHYSICS_HOST_SOURCES
        src/engine/physics/physics_world.cpp
        src/engine/physics/jolt_job_adapter.cpp
        src/engine/systems/physics_system.cpp
        src/engine/systems/rain_system.cpp     # the rain seen and heard round the camera (ADR-0618)
        src/engine/systems/player_system.cpp
        src/engine/player/player_body.cpp    # the player's body as a state machine of modes (ADR-0246)
        src/engine/player/player_modes_foot.cpp
        src/engine/player/player_modes_gear.cpp
        src/engine/player/player_hands.cpp
        src/engine/locomotion.cpp            # jump gate, ledges, mantle, climbing probes (tests/test_locomotion)
        src/engine/rope_line.cpp             # the grapple's rope as drawn: a Verlet chain that lies over things
        src/engine/riding.cpp                # a rider held in a carrier's frame: bus, car, cab, train (ADR-0243)
        src/engine/systems/player_arms_system.cpp   # the block arms in first person
        src/engine/systems/player_body_system.cpp   # the body posed in third person, and limp
        src/engine/systems/teleport_system.cpp
        src/engine/systems/vehicle_system.cpp
        src/engine/systems/carry_system.cpp
        src/engine/systems/nature_collider_system.cpp   # trunk + rock colliders round the player (#55)
        src/engine/systems/fire_escape_system.cpp   # the fire escapes near the player, solid
        src/engine/systems/footstep_system.cpp   # the player's feet, heard (#62/#63/#64)
        src/engine/systems/motion_audio_system.cpp   # the player's moves, heard: wind, grapple, canopy, boards
        src/apps/citysim/city_physics.cpp   # kinematic colliders for AI cars (needs Jolt)
        src/apps/citysim/city_vehicles.cpp  # NPC cars as real engine Vehicles (ADR-0062)
        src/apps/citysim/city_near.cpp      # the city's cars round the player: taking, giving back, struck (ADR-0716)
        src/apps/citysim/city_walkers.cpp   # NPC walkers as physics characters (ADR-0062)
        src/apps/citysim/walker_ragdolls.cpp   # the few walkers knocked flying, as ragdolls
        src/apps/citysim/train_system.cpp   # trains drawn, and the player aboard one
        src/apps/citysim/city_bus_ride.cpp   # the player aboard a bus (ADR-0486)
        src/apps/citysim/city_map_tool.cpp  # the map: tool slot 3, drawn with the game UI layer
        src/apps/citysim/city_possess.cpp   # the control channel's avatar (ADR-0079)
    )

    # Links citysim + engine_core (which provide world/components/event_bus/
    # motion_system) so the R5 physical-tier soak can run the real city brains
    # against real Jolt vehicles headlessly.
    add_executable(physics_tests
        tests/main.cpp
        tests/test_physics.cpp
        tests/test_locomotion.cpp
        tests/test_two_wheelers.cpp
        tests/test_drift.cpp
        tests/test_driver_seat.cpp      # the player at the wheel: the jolt, the sway, the seated pose (ADR-0252)
        tests/test_rollover.cpp         # every drivable car held at full lock: it may slide, not go over
        tests/test_driving_lab.cpp
        tests/test_vehicle_handling.cpp
        tests/test_vehicle_drivetrain.cpp
        tests/test_offroad_course.cpp
        tests/test_physics_system.cpp
        tests/test_prefab_physics.cpp   # a stamped crane's boom stops a falling box (#191 step 7)
        tests/test_character_capsule.cpp    # a dancing character's capsule goes where the hips go (ADR-0821)
        tests/test_loose.cpp            # what hangs from a character swings, and is met by nothing (ADR-0826)
        tests/test_solid_body.cpp       # a person as solid pieces, who falls when they go limp (ADR-0827)
        tests/test_prefab_motion_physics.cpp  # a crane's boom, swung, sweeps a box off a post (#191 step 8)
        tests/test_fleet_springs.cpp    # every fleet car put down on its own springs (spawnHeight)
        tests/test_near_tier.cpp        # the city's cars round the player: lane cars with boxes, taken and given back (ADR-0716)
        tests/test_bus_ride_level.cpp   # ci_town: the player walks onto a bus, rides it, walks off (ADR-0486)
        tests/test_city_map.cpp
        tests/test_building_collider.cpp
        tests/test_building_interior.cpp
    tests/test_elevator.cpp
        tests/test_player_trace.cpp   # the real PlayerSystem on movement_lab, scripted (ADR-0246)
        src/engine/physics/physics_world.cpp
        src/engine/physics/jolt_job_adapter.cpp
        src/engine/systems/physics_system.cpp
        src/engine/systems/fire_escape_system.cpp
        src/engine/locomotion.cpp
        src/engine/rope_line.cpp
        src/engine/riding.cpp
        src/apps/citysim/city_physics.cpp
        src/apps/citysim/city_near.cpp           # the city's cars round the player: taking, giving back, struck (ADR-0716)
        src/apps/citysim/city_vehicles.cpp       # E on a city car: a drivable one (ADR-0445)
        src/apps/citysim/city_walkers.cpp        # the walkers, a near LOD (ADR-0538)
        src/apps/citysim/walker_ragdolls.cpp     # ...which a walker knocked flying becomes
        src/apps/citysim/city_bus_ride.cpp       # the player aboard a bus (ADR-0486)
        src/engine/systems/vehicle_system.cpp    # ...which drives its cars through the real VehicleSystem
        src/apps/citysim/city_map_tool.cpp
        src/engine/systems/player_system.cpp
        src/engine/player/player_body.cpp
        src/engine/player/player_modes_foot.cpp
        src/engine/player/player_modes_gear.cpp
        src/engine/player/player_hands.cpp
        src/renderer/null_renderer.cpp   # Renderer::create for the level the trace loads
    )
    target_include_directories(physics_tests PRIVATE src)
    target_compile_options(physics_tests PRIVATE -Wall -Wextra)
    # Cars are CONTENT now (the built-in box fleet is gone), so the tier soak has
    # to read the shipped vehicle catalogue the way a level does — otherwise the
    # city it drives has no cars at all to collide with.
    target_compile_definitions(physics_tests PRIVATE RT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
    target_link_libraries(physics_tests PRIVATE citysim engine_core Jolt Threads::Threads)
    add_test(NAME physics_tests COMMAND physics_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})   # levels name their road graphs relative to the repo

    # The audible physics demo (see the demos block above for the rationale).
    if(RT_BUILD_DEMOS AND RT_ENABLE_AUDIO AND NOT EMSCRIPTEN)
        add_executable(impact_demo
            tools/impact_demo.cpp
            src/engine/physics/physics_world.cpp
            src/engine/physics/jolt_job_adapter.cpp
            src/engine/systems/physics_system.cpp
        )
        target_include_directories(impact_demo PRIVATE src)
        target_compile_options(impact_demo PRIVATE -Wall -Wextra)
        target_link_libraries(impact_demo PRIVATE engine_core Jolt Threads::Threads)
    endif()
endif()

# ============================================================
# Vulkan SPIR-V shaders (ADR-0057). Compile GLSL -> SPIR-V offline with glslc
# so the runtime stays dependency-free (no libshaderc). Shared by the viewer
# and the editor app, so build the target once (guard on NOT TARGET) and export
# VK_SHADER_OUT_DIR to the caller's scope. Requires find_package(Vulkan) first.
# ============================================================
function(rt_build_vulkan_shaders)
    set(VK_SHADER_OUT_DIR ${CMAKE_BINARY_DIR}/shaders/vulkan)
    set(VK_SHADER_OUT_DIR ${VK_SHADER_OUT_DIR} PARENT_SCOPE)
    if(TARGET vulkan_shaders)
        return()
    endif()
    if(NOT Vulkan_GLSLC_EXECUTABLE)
        message(FATAL_ERROR
            "glslc not found — the Vulkan SDK's GLSL compiler is required to "
            "build the Vulkan shaders. Install the Vulkan SDK or configure "
            "without the Vulkan targets.")
    endif()
    set(VK_SHADER_SRC_DIR ${CMAKE_SOURCE_DIR}/shaders/vulkan)
    file(MAKE_DIRECTORY ${VK_SHADER_OUT_DIR})
    set(VK_SHADERS mesh.vert mesh.frag mesh_wire.frag mesh_shadow.vert mesh_shadow_skin.vert mesh_shadow_alpha.vert mesh_shadow_alpha.frag mesh_shadow_glass.frag terrain.vert
                   sky.vert sky.frag probes.vert probes.frag composite.vert composite.frag bloom.frag
                   gtao.frag gtao_blur.frag ssr.frag taa.frag dof.frag brdf_lut.frag
                   clouds.frag clouds_composite.frag clouds_resolve.frag
                   ui.vert ui.frag occlusion_reduce.comp crowd.comp cluster_bin.comp sky_view.comp lum_histogram.comp aerial_volume.comp sky_cube.comp sky_prefilter.comp probe_relight.comp probe_prefilter.comp rain_cover.comp rain_light.comp
                   fsr2_inputs.comp)
    set(VK_SPV_FILES "")
    foreach(shader ${VK_SHADERS})
        add_custom_command(
            OUTPUT ${VK_SHADER_OUT_DIR}/${shader}.spv
            COMMAND ${Vulkan_GLSLC_EXECUTABLE}
                    ${VK_SHADER_SRC_DIR}/${shader}
                    -I ${VK_SHADER_SRC_DIR}
                    -o ${VK_SHADER_OUT_DIR}/${shader}.spv
            DEPENDS ${VK_SHADER_SRC_DIR}/${shader} ${VK_SHADER_SRC_DIR}/clouds_march.glsl ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/rain.glsl ${VK_SHADER_SRC_DIR}/rain_light.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl ${VK_SHADER_SRC_DIR}/occlusion_common.glsl ${VK_SHADER_SRC_DIR}/sea_caps.glsl ${VK_SHADER_SRC_DIR}/taa_common.glsl ${VK_SHADER_SRC_DIR}/sea_waves.glsl
            COMMENT "glslc ${shader} -> ${shader}.spv"
            VERBATIM)
        list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/${shader}.spv)
    endforeach()
    # the reflection rays (ADR-0376): ray queries need the Vulkan 1.2 target (SPIR-V 1.4+)
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/rt_reflect.comp.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 ${VK_SHADER_SRC_DIR}/rt_reflect.comp -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/rt_reflect.comp.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/rt_reflect.comp ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl
        COMMENT "glslc rt_reflect.comp (vulkan1.2) -> rt_reflect.comp.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/rt_reflect.comp.spv)
    # the light probes' update (ADR-0627): ray queries too
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/gi_update.comp.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 ${VK_SHADER_SRC_DIR}/gi_update.comp -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/gi_update.comp.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/gi_update.comp ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl
        COMMENT "glslc gi_update.comp (vulkan1.2) -> gi_update.comp.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/gi_update.comp.spv)
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/rt_denoise.comp.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 ${VK_SHADER_SRC_DIR}/rt_denoise.comp -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/rt_denoise.comp.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/rt_denoise.comp ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl
        COMMENT "glslc rt_denoise.comp (vulkan1.2) -> rt_denoise.comp.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/rt_denoise.comp.spv)
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/rt_apply.comp.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 ${VK_SHADER_SRC_DIR}/rt_apply.comp -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/rt_apply.comp.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/rt_apply.comp ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl
        COMMENT "glslc rt_apply.comp (vulkan1.2) -> rt_apply.comp.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/rt_apply.comp.spv)
    # the lamps' shadow rays (ADR-0667): ray queries too
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/lamp_shadow.comp.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 ${VK_SHADER_SRC_DIR}/lamp_shadow.comp -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/lamp_shadow.comp.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/lamp_shadow.comp ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl
        COMMENT "glslc lamp_shadow.comp (vulkan1.2) -> lamp_shadow.comp.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/lamp_shadow.comp.spv)
    # the reflection probes' capture (ADR-0372): mesh.frag again, writing the surface rather than its light
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/mesh_probe.frag.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} ${VK_SHADER_SRC_DIR}/mesh.frag -DPROBE_CAPTURE -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/mesh_probe.frag.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/mesh.frag ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/rain.glsl ${VK_SHADER_SRC_DIR}/rain_light.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl ${VK_SHADER_SRC_DIR}/occlusion_common.glsl ${VK_SHADER_SRC_DIR}/sea_caps.glsl
        COMMENT "glslc mesh.frag (PROBE_CAPTURE) -> mesh_probe.frag.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/mesh_probe.frag.spv)
    # the window glass's pre-pass (ADR-0649): mesh.frag again, writing a near pane into the glass targets
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/mesh_glass.frag.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} ${VK_SHADER_SRC_DIR}/mesh.frag -DGLASS_GBUF -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/mesh_glass.frag.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/mesh.frag ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/rain.glsl ${VK_SHADER_SRC_DIR}/rain_light.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl ${VK_SHADER_SRC_DIR}/occlusion_common.glsl ${VK_SHADER_SRC_DIR}/sea_caps.glsl
        COMMENT "glslc mesh.frag (GLASS_GBUF) -> mesh_glass.frag.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/mesh_glass.frag.spv)
    # the depth prepass (ADR-0651): mesh.frag again, making the scene pass's cuts and writing what the occlusion reads
    add_custom_command(
        OUTPUT ${VK_SHADER_OUT_DIR}/mesh_prepass.frag.spv
        COMMAND ${Vulkan_GLSLC_EXECUTABLE} ${VK_SHADER_SRC_DIR}/mesh.frag -DDEPTH_PREPASS -I ${VK_SHADER_SRC_DIR}
                -o ${VK_SHADER_OUT_DIR}/mesh_prepass.frag.spv
        DEPENDS ${VK_SHADER_SRC_DIR}/mesh.frag ${VK_SHADER_SRC_DIR}/sky_common.glsl ${VK_SHADER_SRC_DIR}/sky_physical.glsl ${VK_SHADER_SRC_DIR}/globals.glsl ${VK_SHADER_SRC_DIR}/globals_block.glsl ${VK_SHADER_SRC_DIR}/lighting_common.glsl ${VK_SHADER_SRC_DIR}/lamp_shadows.glsl ${VK_SHADER_SRC_DIR}/gbuffer.glsl ${VK_SHADER_SRC_DIR}/hash.glsl ${VK_SHADER_SRC_DIR}/cube_common.glsl ${VK_SHADER_SRC_DIR}/atmosphere_common.glsl ${VK_SHADER_SRC_DIR}/gi_common.glsl ${VK_SHADER_SRC_DIR}/int_math.glsl ${VK_SHADER_SRC_DIR}/rt_hit.glsl ${VK_SHADER_SRC_DIR}/terrain_albedo.glsl ${VK_SHADER_SRC_DIR}/surfaces.glsl ${VK_SHADER_SRC_DIR}/surface_ids.glsl ${VK_SHADER_SRC_DIR}/rain.glsl ${VK_SHADER_SRC_DIR}/rain_light.glsl ${VK_SHADER_SRC_DIR}/noise2.glsl ${VK_SHADER_SRC_DIR}/occlusion_common.glsl ${VK_SHADER_SRC_DIR}/sea_caps.glsl
        COMMENT "glslc mesh.frag (DEPTH_PREPASS) -> mesh_prepass.frag.spv"
        VERBATIM)
    list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/mesh_prepass.frag.spv)
    # the erosion bake's kernels (ADR-0122): one GLSL source, one SPIR-V module per kernel
    foreach(kernel thermal apply)
        string(TOUPPER ${kernel} KERNEL_UP)
        add_custom_command(
            OUTPUT ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv
            COMMAND ${Vulkan_GLSLC_EXECUTABLE} -DKERNEL_${KERNEL_UP}=1
                    ${VK_SHADER_SRC_DIR}/erosion.comp
                    -o ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv
            DEPENDS ${VK_SHADER_SRC_DIR}/erosion.comp
            COMMENT "glslc erosion.comp (${kernel}) -> erosion_${kernel}.comp.spv"
            VERBATIM)
        list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv)
    endforeach()
    # the water-and-sediment kernels (ADR-0123): erosion_water.comp, one module per kernel
    foreach(kernel w_flux w_water w_erode w_transport)
        string(TOUPPER ${kernel} KERNEL_UP)
        add_custom_command(
            OUTPUT ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv
            COMMAND ${Vulkan_GLSLC_EXECUTABLE} -DKERNEL_${KERNEL_UP}=1
                    ${VK_SHADER_SRC_DIR}/erosion_water.comp
                    -o ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv
            DEPENDS ${VK_SHADER_SRC_DIR}/erosion_water.comp
            COMMENT "glslc erosion_water.comp (${kernel}) -> erosion_${kernel}.comp.spv"
            VERBATIM)
        list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/erosion_${kernel}.comp.spv)
    endforeach()
    # FSR 2 (ADR-0664): AMD's upscaler, the pinned submodule's own GLSL compiled here, one permutation (HDR colour, motion
    # at render size, not jittered, reverse-Z, the reference Lanczos -- the lookup-table one came out soft on a still
    # camera, cause not tracked down); optimised (the interface then lists only what each pass uses -- a declared but
    # unused image would be bound twice in two layouts) with debug names kept (-g), which fsr2_shaders.cpp reads its
    # binding table from
    set(FSR2_DIR ${CMAKE_SOURCE_DIR}/third_party/FidelityFX-FSR2/src/ffx-fsr2-api)
    if(EXISTS ${FSR2_DIR}/shaders/ffx_fsr2_accumulate_pass.glsl)
        file(MAKE_DIRECTORY ${VK_SHADER_OUT_DIR}/fsr2)
        file(GLOB FSR2_SHADER_HEADERS ${FSR2_DIR}/shaders/*.h)
        set(FSR2_DEFS -DFFX_GPU=1 -DFFX_GLSL=1 -DFFX_HALF=0
            -DFFX_FSR2_OPTION_UPSAMPLE_SAMPLERS_USE_DATA_HALF=0 -DFFX_FSR2_OPTION_ACCUMULATE_SAMPLERS_USE_DATA_HALF=0
            -DFFX_FSR2_OPTION_REPROJECT_SAMPLERS_USE_DATA_HALF=0 -DFFX_FSR2_OPTION_POSTPROCESSLOCKSTATUS_SAMPLERS_USE_DATA_HALF=0
            -DFFX_FSR2_OPTION_UPSAMPLE_USE_LANCZOS_TYPE=2 -DFFX_FSR2_OPTION_REPROJECT_USE_LANCZOS_TYPE=0
            -DFFX_FSR2_OPTION_HDR_COLOR_INPUT=1 -DFFX_FSR2_OPTION_LOW_RESOLUTION_MOTION_VECTORS=1
            -DFFX_FSR2_OPTION_JITTERED_MOTION_VECTORS=0 -DFFX_FSR2_OPTION_INVERTED_DEPTH=1)
        foreach(fsrpass depth_clip reconstruct_previous_depth lock accumulate accumulate_sharpen rcas compute_luminance_pyramid
                        autogen_reactive tcr_autogen)
            set(fsrsrc ${fsrpass})
            set(fsrsharpen 0)
            if(fsrpass STREQUAL "accumulate_sharpen")
                set(fsrsrc accumulate)
                set(fsrsharpen 1)
            endif()
            add_custom_command(
                OUTPUT ${VK_SHADER_OUT_DIR}/fsr2/${fsrpass}.spv
                COMMAND ${Vulkan_GLSLC_EXECUTABLE} --target-env=vulkan1.2 -O -g -fshader-stage=compute ${FSR2_DEFS}
                        -DFFX_FSR2_OPTION_APPLY_SHARPENING=${fsrsharpen}
                        ${FSR2_DIR}/shaders/ffx_fsr2_${fsrsrc}_pass.glsl -I ${FSR2_DIR}/shaders
                        -o ${VK_SHADER_OUT_DIR}/fsr2/${fsrpass}.spv
                DEPENDS ${FSR2_DIR}/shaders/ffx_fsr2_${fsrsrc}_pass.glsl ${FSR2_SHADER_HEADERS}
                COMMENT "glslc FSR 2 ${fsrpass} -> fsr2/${fsrpass}.spv"
                VERBATIM)
            list(APPEND VK_SPV_FILES ${VK_SHADER_OUT_DIR}/fsr2/${fsrpass}.spv)
        endforeach()
        # the library: upstream's core and Vulkan backend as they are, our shims for the Windows-only parts
        add_library(rt_fsr2 STATIC
            ${FSR2_DIR}/ffx_fsr2.cpp
            ${FSR2_DIR}/vk/ffx_fsr2_vk.cpp
            ${CMAKE_SOURCE_DIR}/src/renderer/vulkan/fsr2/fsr2_shaders.cpp
            ${CMAKE_SOURCE_DIR}/src/renderer/vulkan/fsr2/fsr2_assert.cpp)
        target_include_directories(rt_fsr2 SYSTEM PUBLIC ${FSR2_DIR} ${FSR2_DIR}/vk)
        target_include_directories(rt_fsr2 PRIVATE ${CMAKE_SOURCE_DIR}/src)
        target_compile_definitions(rt_fsr2 PUBLIC FFX_GCC=1 RT_HAVE_FSR2=1 PRIVATE "RT_VULKAN_SHADER_DIR=\"${VK_SHADER_OUT_DIR}\"")
        target_compile_options(rt_fsr2 PRIVATE -include ${CMAKE_SOURCE_DIR}/src/renderer/vulkan/fsr2/fsr2_compat.h -w)
        target_link_libraries(rt_fsr2 PUBLIC Vulkan::Vulkan)
        # (C++17: upstream's own dialect; its std::wstring_convert is deprecated after it)
        set_target_properties(rt_fsr2 PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    endif()
    # DLSS (ADR-0665): NVIDIA's upscaler, only where tools/fetch_dlss.sh has put its SDK in third_party/dlss/ (ignored
    # by git: the SDK's licence forbids committing it). Without the folder nothing here exists and the build is FSR 2's.
    set(DLSS_DIR ${CMAKE_SOURCE_DIR}/third_party/dlss)
    file(GLOB DLSS_RUNTIME ${DLSS_DIR}/lib/Linux_x86_64/rel/libnvidia-ngx-dlss.so.*)
    if(EXISTS ${DLSS_DIR}/include/nvsdk_ngx_vk.h AND EXISTS ${DLSS_DIR}/lib/Linux_x86_64/libnvsdk_ngx.a AND DLSS_RUNTIME
       AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_library(rt_dlss STATIC ${CMAKE_SOURCE_DIR}/src/renderer/vulkan/dlss/dlss_ngx.cpp)
        target_include_directories(rt_dlss SYSTEM PRIVATE ${DLSS_DIR}/include)
        target_include_directories(rt_dlss PRIVATE ${CMAKE_SOURCE_DIR}/src)
        target_compile_definitions(rt_dlss PUBLIC RT_HAVE_DLSS=1)
        target_link_libraries(rt_dlss PUBLIC Vulkan::Vulkan ${DLSS_DIR}/lib/Linux_x86_64/libnvsdk_ngx.a ${CMAKE_DL_LIBS})
        set_target_properties(rt_dlss PROPERTIES POSITION_INDEPENDENT_CODE ON)
        set(RT_DLSS_RUNTIME ${DLSS_RUNTIME} PARENT_SCOPE)
        message(STATUS "DLSS SDK found in third_party/dlss -- building with DLSS (ADR-0665)")
    endif()
    add_custom_target(vulkan_shaders DEPENDS ${VK_SPV_FILES})
endfunction()

# GPU erosion bake on Vulkan (ADR-0122), compiled into
# engine_core when the SDK is present (every binary that bakes terrain -- viewer, city_plan, the tests
# -- gets it); without it the CPU sim runs, as before.
if(NOT APPLE)
    find_package(Vulkan QUIET)
    if(Vulkan_FOUND AND Vulkan_GLSLC_EXECUTABLE)
        rt_build_vulkan_shaders()
        target_sources(engine_core PRIVATE src/engine/procgen/erosion_gpu_vk.cpp)
        target_compile_definitions(engine_core PUBLIC RT_HAVE_VULKAN_EROSION=1
                                   "RT_VULKAN_SHADER_DIR=\"${VK_SHADER_OUT_DIR}\"")
        target_link_libraries(engine_core PUBLIC Vulkan::Vulkan)
        add_dependencies(engine_core vulkan_shaders)
    endif()
endif()

# ============================================================
# visionOS immersive app. Built ONLY when cross-compiling for visionOS, which
# is a separate configure from the host build:
#
#   cmake -S . -B build-visionos-sim -G Xcode \
#         -DCMAKE_SYSTEM_NAME=visionOS -DCMAKE_OSX_SYSROOT=xrsimulator
#   cmake --build build-visionos-sim --target VisionApp
#
# Deliberately a target in THIS file rather than a standalone project under
# src/visionos_app: it links engine_core, citysim and the physics sources, and a
# second project would have to duplicate those source lists. One source of truth
# for what the engine is made of.
#
# The Xcode generator is required, not preferred — no other generator produces a
# visionOS .app bundle with a Swift entry point.
# ============================================================
if(CMAKE_SYSTEM_NAME STREQUAL "visionOS")
    enable_language(Swift)
    enable_language(OBJCXX)   # the .mm sources below (the erosion bake's Metal port enabled it until ADR-0257)
    set(CMAKE_Swift_LANGUAGE_VERSION 5)

    set(VISION_SOURCES
        src/visionos_app/VisionSpikeApp.swift
        src/visionos_app/TemplateRenderer.swift
        src/visionos_app/vision_spike.mm
        src/renderer/gamepad_gc.mm
        src/visionos_app/vision_spike.h
        # The SAME Metal backend the macOS viewer uses. Presentation differs
        # (CompositorServices vs CAMetalLayer) and is handled behind
        # PresentationSurface inside this file — the pass graph is shared, not
        # forked. This is what replaced NullRenderer.
        src/renderer/metal/metal_renderer.mm
        src/game/arena_state.cpp
    )
    if(RT_ENABLE_PHYSICS)
        list(APPEND VISION_SOURCES ${RT_PHYSICS_HOST_SOURCES})
    endif()

    add_executable(VisionApp MACOSX_BUNDLE ${VISION_SOURCES})
    target_link_libraries(VisionApp PRIVATE
        engine_core
        citysim
        "-framework CompositorServices"
        "-framework GameController"
        "-framework Metal"
        "-framework MetalKit"
        "-framework ModelIO"
        "-framework SwiftUI"
        "-framework ARKit"
        "-framework Foundation"
    )
    if(RT_ENABLE_PHYSICS)
        target_link_libraries(VisionApp PRIVATE Jolt)
        target_compile_definitions(VisionApp PRIVATE RT_ENABLE_PHYSICS=1)
    endif()

    set_source_files_properties(src/visionos_app/vision_spike.mm
                                src/renderer/metal/metal_renderer.mm
                                PROPERTIES COMPILE_FLAGS "-fobjc-arc")

    # Assets are COPIED INTO the bundle, and the app points the engine's asset
    # root at them at startup (engine/asset_root.h). Nothing resolves relative to
    # the working directory inside a sandboxed bundle.
    #
    # Downloaded assets (*.glb models, *.hdr env maps) are gitignored — a fresh
    # worktree does not inherit them from the main checkout, and the bundle copy
    # silently ships without them (levels that reference them then fail to load
    # on device, where there is no fallback path outside the bundle).
    foreach(_dlAsset
            assets/models/DamagedHelmet.glb
            assets/env/tree_lined_driveway_1k.hdr
            assets/env/grasslands_sunset_1k.hdr)
        if(NOT EXISTS "${CMAKE_SOURCE_DIR}/${_dlAsset}")
            message(WARNING
                "${_dlAsset} is missing (gitignored, not shared into worktrees) "
                "— levels reference it and the app bundle will ship without it. "
                "Copy it from the main checkout.")
        endif()
    endforeach()
    target_sources(VisionApp PRIVATE
        ${CMAKE_SOURCE_DIR}/assets ${CMAKE_SOURCE_DIR}/shaders)
    set_source_files_properties(
        ${CMAKE_SOURCE_DIR}/assets ${CMAKE_SOURCE_DIR}/shaders
        PROPERTIES MACOSX_PACKAGE_LOCATION Resources)

    # The generated Info.plist (CMakeFiles/VisionApp.dir/Info.plist) is written
    # at cmake-generate time only. Without this, editing Info.plist.in and
    # rebuilding via xcodebuild ships the STALE plist — which is how the app
    # once reached the device without NSHandsTrackingUsageDescription and was
    # killed by ARKit at hand-tracking start. Registering the template as a
    # configure dependency makes ZERO_CHECK re-run cmake when it changes.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_SOURCE_DIR}/src/visionos_app/Info.plist.in")

    set_target_properties(VisionApp PROPERTIES
        MACOSX_BUNDLE_INFO_PLIST "${CMAKE_SOURCE_DIR}/src/visionos_app/Info.plist.in"
        MACOSX_BUNDLE_GUI_IDENTIFIER "com.glennsong.raytracer.visionspike"
        MACOSX_BUNDLE_BUNDLE_NAME "VisionApp"
        MACOSX_BUNDLE_BUNDLE_VERSION "1"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "1.0"
        XCODE_ATTRIBUTE_SWIFT_OBJC_BRIDGING_HEADER
            "${CMAKE_SOURCE_DIR}/src/visionos_app/VisionSpike-Bridging-Header.h"
        XCODE_ATTRIBUTE_SWIFT_VERSION "5.0"
        XCODE_ATTRIBUTE_CLANG_ENABLE_OBJC_ARC "YES"
        # Deployment target, NOT the SDK version. Xcode defaults these to match,
        # which silently makes the app require whatever visionOS the installed
        # Xcode shipped with — so a device one point release behind is refused
        # with "doesn't match VisionApp.app's deployment target", which reads
        # like a device problem rather than a build setting. Keep this ≤ the
        # headset's installed OS (26.3.1 at the time of writing).
        #
        # 26.0, not the 2.0 API floor: Apple frameworks gate behavior on
        # linked-on-or-after checks, and a 2.0-targeted CompositorServices
        # layer on a 26.x runtime is exactly the compatibility-shim territory
        # where frames run but never reach the display.
        XCODE_ATTRIBUTE_XROS_DEPLOYMENT_TARGET "26.0"
        # Link the Swift runtime. VisionApp is one .swift file among many .mm/.cpp,
        # so CMake picks C++ as the link language and omits Swift's runtime search
        # paths — the device link then fails on the autolink stubs Swift emits
        # (__swift_FORCE_LOAD_$_swiftARKit and friends) plus the stdlib itself.
        # The simulator link happens to get away with it; the device one does not.
        XCODE_ATTRIBUTE_LIBRARY_SEARCH_PATHS
            "$(inherited) $(SDKROOT)/usr/lib/swift $(TOOLCHAIN_DIR)/usr/lib/swift/$(PLATFORM_NAME)"
        XCODE_ATTRIBUTE_LD_RUNPATH_SEARCH_PATHS
            "$(inherited) /usr/lib/swift @executable_path/Frameworks"
        XCODE_ATTRIBUTE_ALWAYS_EMBED_SWIFT_STANDARD_LIBRARIES "NO"
    )

    # Signing. The simulator does not need it and cannot use it; a real Vision
    # Pro will not install an unsigned bundle. Pass a team to switch over:
    #
    #   cmake -S . -B build-visionos -G Xcode \
    #         -DCMAKE_SYSTEM_NAME=visionOS -DCMAKE_OSX_SYSROOT=xros \
    #         -DRT_VISIONOS_TEAM_ID=ABCDE12345
    #
    # The ten-character team id is the certificate's OU field:
    #   security find-certificate -c "Apple Development" -p | \
    #       openssl x509 -noout -subject
    # Beware: the parenthetical in the certificate NAME ("Apple Development:
    # you@example.com (XXXXXXXXXX)", as printed by `security find-identity`) is a
    # certificate id, NOT the team — using it fails with "No Account for Team".
    # `security find-identity -v -p codesigning` still tells you whether a usable
    # certificate exists at all — "0 valid identities found" until an Apple ID
    # is added to Xcode.
    set(RT_VISIONOS_TEAM_ID "" CACHE STRING
        "Apple Developer team id for signing the visionOS device build")
    if(RT_VISIONOS_TEAM_ID)
        set_target_properties(VisionApp PROPERTIES
            XCODE_ATTRIBUTE_DEVELOPMENT_TEAM "${RT_VISIONOS_TEAM_ID}"
            XCODE_ATTRIBUTE_CODE_SIGN_STYLE "Automatic")
        message(STATUS "visionOS: signing VisionApp with team ${RT_VISIONOS_TEAM_ID}")
    else()
        set_target_properties(VisionApp PROPERTIES
            XCODE_ATTRIBUTE_CODE_SIGNING_ALLOWED "NO"
            XCODE_ATTRIBUTE_CODE_SIGNING_REQUIRED "NO")
        message(STATUS
            "visionOS: VisionApp will be UNSIGNED (simulator only). "
            "Set -DRT_VISIONOS_TEAM_ID=<team> to build for a device.")
    endif()
endif()

# ============================================================
# Interactive viewer (GPU + windowing) — only when GLFW is available, so the
# rest of the project still configures on headless/CI machines.
# ============================================================
find_package(glfw3 QUIET)
if(glfw3_FOUND)
# Host-side only: the GLFW window backend, the game, and (per-platform) the
# render backend. Everything engine lives in engine_core.
set(VIEWER_SOURCES
    src/viewer_main.cpp
    src/renderer/window.cpp
    src/renderer/gamepad_glfw.cpp
    src/game/arena_state.cpp
)

if(RT_ENABLE_PHYSICS)
    list(APPEND VIEWER_SOURCES ${RT_PHYSICS_HOST_SOURCES})
endif()

# Platform-specific renderer backend
if(APPLE)
    enable_language(OBJCXX)
    list(APPEND VIEWER_SOURCES
        src/renderer/metal/metal_renderer.mm
        src/renderer/gamepad_gc.mm
    )
    set(PLATFORM_LIBS
        "-framework Metal"
        "-framework MetalFX"
        "-framework MetalKit"
        "-framework QuartzCore"
        "-framework Cocoa"
        "-framework IOKit"
        "-framework GameController"
    )
    set(PLATFORM_DEFINES USE_METAL=1)
else()
    # Non-Apple (Linux/Windows): use the Vulkan backend when the SDK is present,
    # else fall back to NullRenderer so the target still links (e.g. headless CI
    # with no Vulkan SDK). Exactly one of the two provides Renderer::create().
    # ADR-0057; see src/renderer/vulkan/AGENTS.md.
    find_package(Vulkan QUIET)
    if(Vulkan_FOUND)
        list(APPEND VIEWER_SOURCES src/renderer/vulkan/vulkan_renderer.cpp src/renderer/vulkan/vma_impl.cpp src/renderer/vulkan/rt_measure.cpp src/renderer/vulkan/rt_scene.cpp)
        set(PLATFORM_LIBS Vulkan::Vulkan)

        # Compile the SPIR-V shaders (shared target; sets VK_SHADER_OUT_DIR).
        rt_build_vulkan_shaders()
        if(TARGET rt_fsr2)
            list(APPEND PLATFORM_LIBS rt_fsr2)   # FSR 2 (ADR-0664)
        endif()
        if(TARGET rt_dlss)
            list(APPEND PLATFORM_LIBS rt_dlss)   # DLSS (ADR-0665), only with the fetched SDK
        endif()

        # RT_HAVE_VULKAN also gates the Vulkan surface code in window.cpp, so the
        # windowing seam (Window::createVulkanSurface) compiles only where the SDK
        # exists and macOS never pulls in vulkan.h. RT_VULKAN_SHADER_DIR is where
        # the backend loads the compiled .spv at runtime.
        set(PLATFORM_DEFINES RT_HAVE_VULKAN=1 "RT_VULKAN_SHADER_DIR=\"${VK_SHADER_OUT_DIR}\"")
        message(STATUS "Vulkan found — building the viewer with the Vulkan backend")
    else()
        list(APPEND VIEWER_SOURCES src/renderer/null_renderer.cpp)
        message(STATUS "Vulkan not found — viewer uses NullRenderer (no GPU output)")
    endif()
endif()

add_executable(viewer
    ${VIEWER_SOURCES}
)

target_compile_options(viewer PRIVATE -Wall -Wextra -Wpedantic)
# Vendored headers (tinygltf/stb/nlohmann) are SYSTEM so our strict warnings
# apply only to our own code, not to libraries we don't maintain.
target_include_directories(viewer SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/third_party ${CMAKE_SOURCE_DIR}/third_party/VulkanMemoryAllocator)
target_link_libraries(viewer PRIVATE citysim engine_core glfw Threads::Threads ${PLATFORM_LIBS})
target_compile_definitions(viewer PRIVATE ${PLATFORM_DEFINES})
# Build the SPIR-V shaders before the viewer that loads them (Vulkan builds only).
if(TARGET vulkan_shaders)
    add_dependencies(viewer vulkan_shaders)
endif()
# DLSS's runtime beside the viewer, where NGX looks for it (ADR-0665)
if(TARGET rt_dlss AND RT_DLSS_RUNTIME)
    add_custom_command(TARGET viewer POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different ${RT_DLSS_RUNTIME} $<TARGET_FILE_DIR:viewer>
        COMMENT "DLSS runtime -> beside the viewer")
endif()

if(RT_ENABLE_PHYSICS)
    target_link_libraries(viewer PRIVATE Jolt)
    target_compile_definitions(viewer PRIVATE RT_ENABLE_PHYSICS=1)
endif()

# Set Obj-C++ flags for .mm files
if(APPLE)
    set_source_files_properties(
        src/renderer/metal/metal_renderer.mm
        src/renderer/gamepad_gc.mm
        PROPERTIES COMPILE_FLAGS "-fobjc-arc"
    )
endif()

# ============================================================
# Dear ImGui debug UI (ADR-0011) — off by default.
# When ON: add the submodule at third_party/imgui, compile its core + the
# glfw/metal backends, and define RT_ENABLE_IMGUI. The seam in window.cpp /
# metal_renderer.mm / DebugOverlaySystem lights up; off, they are no-ops.
# ============================================================
if(RT_ENABLE_IMGUI)
    # Platform backends for the standalone viewer (GLFW + Metal). The hosted
    # editor needs neither: HostedWindow feeds ImGui's io directly and the
    # Metal backend submits the draw data either way.
    target_sources(viewer PRIVATE
        ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    )
    if(APPLE)
        target_sources(viewer PRIVATE ${IMGUI_DIR}/backends/imgui_impl_metal.mm)
        set_source_files_properties(
            ${IMGUI_DIR}/backends/imgui_impl_metal.mm
            PROPERTIES COMPILE_FLAGS "-fobjc-arc"
        )
    elseif(Vulkan_FOUND)
        # ImGui's Vulkan backend; vulkan_renderer.cpp drives it (ADR-0057).
        target_sources(viewer PRIVATE ${IMGUI_DIR}/backends/imgui_impl_vulkan.cpp)
        target_link_libraries(viewer PRIVATE Vulkan::Vulkan)
    endif()
    target_include_directories(viewer SYSTEM PRIVATE ${IMGUI_DIR}/backends)
endif()
else()
    message(STATUS "glfw3 not found — skipping the interactive viewer target")
endif()

# ============================================================
# Editor application (editor-app plan, Phase A2): a Qt shell hosting the
# engine through the HostedWindow seam. Builds wherever Qt6 is installed;
# the viewport renders on platforms with a GPU backend (Metal today) and is
# a NullRenderer elsewhere (UI still runs, e.g. for Linux development).
# ============================================================
find_package(Qt6 COMPONENTS Widgets QUIET)
if(Qt6_FOUND)
    add_executable(editor_app
        src/editor_app/editor_main.cpp
        src/editor_app/property_inspector.cpp
        src/editor_app/bake_dialog.cpp
        src/editor_app/level_cache_panel.cpp
        src/editor_app/model_studio.cpp      # the model studio: a script pane whose model the viewport shows (#191)
        src/game/arena_state.cpp
    )
    target_compile_options(editor_app PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(editor_app PRIVATE citysim engine_core Qt6::Widgets Threads::Threads)

    if(RT_ENABLE_PHYSICS)
        target_sources(editor_app PRIVATE ${RT_PHYSICS_HOST_SOURCES})
        target_link_libraries(editor_app PRIVATE Jolt)
        # arena_state.cpp gates its physics/player systems on this define;
        # without it the editor's Play mode silently loses the first-person
        # controller (the viewer always had it — see the viewer block above).
        target_compile_definitions(editor_app PRIVATE RT_ENABLE_PHYSICS=1)
    endif()

    if(APPLE)
        target_sources(editor_app PRIVATE
            src/renderer/metal/metal_renderer.mm
            src/renderer/gamepad_gc.mm
        )
        target_link_libraries(editor_app PRIVATE ${PLATFORM_LIBS})
        if(RT_ENABLE_IMGUI)
            # The Metal backend submits ImGui draw data; no GLFW backend here.
            target_sources(editor_app PRIVATE ${IMGUI_DIR}/backends/imgui_impl_metal.mm)
        endif()
    else()
        # Non-Apple: render the viewport with the Vulkan backend when the SDK is
        # present (ADR-0057), wiring the Qt viewport's native handle into a
        # VkSurfaceKHR via vulkan_viewport.cpp. Without Vulkan, fall back to the
        # NullRenderer so the shell (panels, document loop) still builds and runs.
        find_package(Vulkan QUIET)
        if(Vulkan_FOUND)
            rt_build_vulkan_shaders()   # shared target; sets VK_SHADER_OUT_DIR
            target_sources(editor_app PRIVATE
                src/renderer/vulkan/vulkan_renderer.cpp
                src/renderer/vulkan/vma_impl.cpp
                src/renderer/vulkan/rt_measure.cpp
                src/renderer/vulkan/rt_scene.cpp
                src/editor_app/vulkan_viewport.cpp
            )
            target_include_directories(editor_app SYSTEM PRIVATE third_party/VulkanMemoryAllocator)
            target_link_libraries(editor_app PRIVATE Vulkan::Vulkan)
            if(TARGET rt_fsr2)
                target_link_libraries(editor_app PRIVATE rt_fsr2)   # FSR 2 (ADR-0664)
            endif()
            if(TARGET rt_dlss)
                target_link_libraries(editor_app PRIVATE rt_dlss)   # DLSS (ADR-0665)
            endif()
            target_compile_definitions(editor_app PRIVATE
                RT_HAVE_VULKAN=1
                "RT_VULKAN_SHADER_DIR=\"${VK_SHADER_OUT_DIR}\"")
            add_dependencies(editor_app vulkan_shaders)
            if(RT_ENABLE_IMGUI)
                # The Vulkan backend submits ImGui draw data (no GLFW backend).
                target_sources(editor_app PRIVATE
                    ${IMGUI_DIR}/backends/imgui_impl_vulkan.cpp)
                target_include_directories(editor_app SYSTEM PRIVATE
                    ${IMGUI_DIR}/backends)
            endif()
            message(STATUS "Vulkan found — editor viewport uses the Vulkan backend")
        else()
            target_sources(editor_app PRIVATE src/renderer/null_renderer.cpp)
            message(STATUS "Vulkan not found — editor uses NullRenderer (no GPU output)")
        endif()
    endif()

    # Gamepads off macOS: the Qt host has no GLFW window, so it inits GLFW
    # windowless for its joystick API (gamepad_glfw.cpp). macOS keeps the
    # GCController path above.
    if(NOT APPLE)
        find_package(glfw3 QUIET)
        if(glfw3_FOUND)
            target_sources(editor_app PRIVATE src/renderer/gamepad_glfw.cpp)
            target_link_libraries(editor_app PRIVATE glfw)
            target_compile_definitions(editor_app PRIVATE RT_EDITOR_GLFW_GAMEPADS=1)
        endif()
    endif()

    # Deploy the Qt platform plugin next to editor_app so it launches
    # self-contained on Windows. vcpkg copies the Qt DLLs beside the exe but not
    # the plugins, and Qt searches <exe-dir>/platforms/ for the windowing
    # integration; without it the app aborts with "Could not find the Qt platform
    # plugin 'windows'". The imported target resolves to the config-matching
    # (debug/release) plugin. No-op on macOS/Linux (handled by frameworks/rpath).
    if(WIN32 AND TARGET Qt6::QWindowsIntegrationPlugin)
        add_custom_command(TARGET editor_app POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E make_directory
                    $<TARGET_FILE_DIR:editor_app>/platforms
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    $<TARGET_FILE:Qt6::QWindowsIntegrationPlugin>
                    $<TARGET_FILE_DIR:editor_app>/platforms/
            VERBATIM)
    endif()

    # Headless widget-interaction tests for the generated inspector (the
    # path that once crashed via a dangling visitor capture), the bake dialog and
    # the level cache panel. Offscreen Qt.
    add_executable(editor_qt_tests
        tests/test_property_inspector_qt.cpp
        tests/test_bake_dialog_qt.cpp
        tests/test_level_cache_panel_qt.cpp
        src/editor_app/property_inspector.cpp
        src/editor_app/bake_dialog.cpp
        src/editor_app/level_cache_panel.cpp
        src/renderer/null_renderer.cpp   # satisfies Renderer::create; never renders
    )
    target_compile_options(editor_qt_tests PRIVATE -Wall -Wextra)
    target_link_libraries(editor_qt_tests PRIVATE engine_core Qt6::Widgets Threads::Threads)
    add_test(NAME editor_qt_tests COMMAND editor_qt_tests)

    message(STATUS "Qt6 found — building the editor application")
else()
    message(STATUS "Qt6 not found — skipping the editor application")
endif()

# ============================================================
# Web target (WebGPU + WebAssembly) — built under the Emscripten toolchain
# (`emcmake cmake -S . -B build-web`). ADR-0058. The WebGPU backend
# (src/renderer/webgpu/webgpu_renderer.cpp) is the web implementation of the
# `Renderer` seam and provides Renderer::create(); the GLFW window backend is
# Emscripten's built-in GLFW3 shim (-sUSE_GLFW=3), so window.cpp is reused as-is.
# Single-threaded by design (Application forces JobSystem synchronous mode under
# __EMSCRIPTEN__), so the build needs no -pthread / SharedArrayBuffer / COOP-COEP.
# Physics/Qt/Vulkan paths above are skipped on this toolchain (their
# find_package calls don't resolve), so only this block needs adding.
# ============================================================
if(EMSCRIPTEN)
    set(WEB_SOURCES
        src/web_main.cpp
        src/renderer/window.cpp
        src/renderer/webgpu/webgpu_renderer.cpp
        src/game/arena_state.cpp
    )
    # engine_core's terrain_lod_system references PhysicsWorld, so the host must
    # bring the physics sources + Jolt (same as the desktop viewer). Jolt is
    # cross-platform C++ and compiles to wasm.
    if(RT_ENABLE_PHYSICS)
        # Same set as the desktop viewer — Jolt compiles to wasm.
        list(APPEND WEB_SOURCES ${RT_PHYSICS_HOST_SOURCES})
    endif()
    # WGSL sources live in shaders/webgpu/*.wgsl; a generated header embeds
    # them into the backend (no runtime fetch). Regenerates when any .wgsl or
    # the embed script changes.
    file(GLOB RT_WGSL_SOURCES ${CMAKE_SOURCE_DIR}/shaders/webgpu/*.wgsl)
    set(RT_WGSL_GEN ${CMAKE_BINARY_DIR}/generated/webgpu_shaders_gen.h)
    add_custom_command(OUTPUT ${RT_WGSL_GEN}
        COMMAND ${CMAKE_COMMAND}
                -DSHADER_DIR=${CMAKE_SOURCE_DIR}/shaders/webgpu
                -DOUT=${RT_WGSL_GEN}
                -P ${CMAKE_SOURCE_DIR}/cmake/embed_wgsl.cmake
        DEPENDS ${RT_WGSL_SOURCES} ${CMAKE_SOURCE_DIR}/cmake/embed_wgsl.cmake
        COMMENT "Embedding WGSL shaders")
    add_custom_target(webgpu_shaders DEPENDS ${RT_WGSL_GEN})

    add_executable(viewer_web ${WEB_SOURCES})
    add_dependencies(viewer_web webgpu_shaders)
    target_include_directories(viewer_web PRIVATE ${CMAKE_BINARY_DIR}/generated)
    if(RT_ENABLE_PHYSICS)
        target_link_libraries(viewer_web PRIVATE Jolt)
        target_compile_definitions(viewer_web PRIVATE RT_ENABLE_PHYSICS=1)
    endif()
    # WebGPU comes from the emdawnwebgpu port (Dawn's standardized webgpu.h) —
    # the legacy -sUSE_WEBGPU binding was removed in Emscripten 6.x. Default is
    # the remote port (auto-downloaded); override with a local emdawnwebgpu.port.py
    # path (-DRT_EMDAWN_PORT=...) for offline builds. The port flag is needed at
    # both compile (header include path) and link (JS glue).
    set(RT_EMDAWN_PORT "emdawnwebgpu" CACHE STRING
        "emdawnwebgpu port name, or path to a local emdawnwebgpu.port.py")
    target_compile_options(viewer_web PRIVATE -Wall -Wextra "--use-port=${RT_EMDAWN_PORT}")
    target_include_directories(viewer_web SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/third_party)
    target_link_libraries(viewer_web PRIVATE citysim engine_core)

    # The GLFW shim, a growable heap, and MODULARIZE so the page instantiates the
    # module by name (web/viewer.html). ASYNCIFY lets the backend await the async
    # WebGPU adapter/device request inside the synchronous Renderer::initialize().
    # The assets are baked into the virtual FS so the level/scripts load via FS.
    target_link_options(viewer_web PRIVATE
        "--use-port=${RT_EMDAWN_PORT}"
        "-sUSE_GLFW=3"
        "-sASYNCIFY=1"
        "-sALLOW_MEMORY_GROWTH=1"
        # Jolt's collision narrow-phase recurses deeply; the 64 KB Emscripten
        # default stack overflows the moment play mode steps physics (it
        # surfaces in -O2 as a corrupt "table index is out of bounds"). Match the
        # native 8 MB thread stack so gameplay has the headroom it expects.
        "-sSTACK_SIZE=8388608"
        "-sMODULARIZE=1"
        "-sEXPORT_NAME=createViewer"
        "-sENVIRONMENT=web"
        # Hooks the page calls (on-screen sticks/buttons + debug panel; keep _main).
        "-sEXPORTED_FUNCTIONS=_main,_rt_web_key,_rt_web_axis,_rt_web_button,_rt_web_look,_rt_web_camera,_rt_web_flag,_rt_web_stat,_rt_web_cam,_rt_web_play,_rt_web_env,_rt_web_sun,_rt_web_post,_rt_web_pause,_rt_web_city,_rt_web_planet,_rt_web_planet_generate"
        # web_main's EM_ASM uses stringToNewUTF8; Emscripten doesn't dependency-
        # scan EM_ASM bodies, so pin it explicitly or a toolchain bump can DCE it.
        "-sEXPORTED_RUNTIME_METHODS=stringToNewUTF8"
        "--preload-file" "${CMAKE_SOURCE_DIR}/assets@/assets"
    )
    # Emit viewer_web.js (+ .wasm + .data); web/viewer.html loads it.
    set_target_properties(viewer_web PROPERTIES OUTPUT_NAME "viewer_web")

    # Copy the hand-written shell + gallery next to the build output so the
    # directory is servable as-is (the MODULARIZE build has no auto-generated
    # HTML). index.html = scene gallery (landing), viewer.html = the renderer,
    # scenes.json = the gallery manifest, thumbs/ = baked scene thumbnails.
    add_custom_command(TARGET viewer_web POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/index.html
                $<TARGET_FILE_DIR:viewer_web>/index.html
        # viewer.html gets __RT_BUILD__ replaced with the wasm content hash so
        # its cache-busting ?v= changes exactly when the engine bytes do.
        COMMAND ${CMAKE_COMMAND}
                -DSRC=${CMAKE_SOURCE_DIR}/web/viewer.html
                -DDST=$<TARGET_FILE_DIR:viewer_web>/viewer.html
                -DWASM=$<TARGET_FILE_DIR:viewer_web>/viewer_web.wasm
                -DDATA=$<TARGET_FILE_DIR:viewer_web>/viewer_web.data
                -P ${CMAKE_SOURCE_DIR}/cmake/inject_build_id.cmake
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/about.html
                $<TARGET_FILE_DIR:viewer_web>/about.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/city-sim.html
                $<TARGET_FILE_DIR:viewer_web>/city-sim.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/city-build.html
                $<TARGET_FILE_DIR:viewer_web>/city-build.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/buildings.html
                $<TARGET_FILE_DIR:viewer_web>/buildings.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/procgen.html
                $<TARGET_FILE_DIR:viewer_web>/procgen.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/city-plan.html
                $<TARGET_FILE_DIR:viewer_web>/city-plan.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/retrospective.html
                $<TARGET_FILE_DIR:viewer_web>/retrospective.html
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                ${CMAKE_SOURCE_DIR}/web/scenes.json
                $<TARGET_FILE_DIR:viewer_web>/scenes.json
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                ${CMAKE_SOURCE_DIR}/web/thumbs
                $<TARGET_FILE_DIR:viewer_web>/thumbs
        # "How the engine works" (web/engine/AUTHORING.md): copied whole, so a new page needs no edit here
        COMMAND ${CMAKE_COMMAND} -E copy_directory
                ${CMAKE_SOURCE_DIR}/web/engine
                $<TARGET_FILE_DIR:viewer_web>/engine
        VERBATIM)

    message(STATUS "Emscripten toolchain — building the WebGPU/WASM viewer_web target")
endif()

# rt_trees (ADR-0129): the real-tree gallery -- impostor pictures + foliage textures per species
add_executable(rt_trees tools/rt_trees.cpp)
target_link_libraries(rt_trees PRIVATE engine_core Threads::Threads)
target_include_directories(rt_trees PRIVATE src)

# rt_model_sheet (#191 step 1): one Lua recipe -> four path-traced views in one PNG, with its size, counts and audit
if(RT_ENABLE_SCRIPTING)
    add_executable(rt_model_sheet tools/rt_model_sheet.cpp ${CORE_SOURCES})
    target_link_libraries(rt_model_sheet PRIVATE engine_core Threads::Threads)
    target_include_directories(rt_model_sheet PRIVATE src)
    target_compile_options(rt_model_sheet PRIVATE -Wall -Wextra)
endif()
