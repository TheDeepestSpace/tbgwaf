cmake_minimum_required(VERSION 3.16)
project(tbgwaf C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Build selection (native only; the Emscripten build is always the web client).
#   TBGWAF_BUILD_CLIENT: SDL2/GLES desktop app + GL-based tests. Needs the
#     SDL2/EGL/GLESv2 dev packages; turn OFF for a headless/server-only build.
#   TBGWAF_BUILD_SERVER: the authoritative WebSocket server (POSIX sockets).
option(TBGWAF_BUILD_CLIENT "Build the SDL2/GLES client app and its GL tests" ON)
option(TBGWAF_BUILD_SERVER "Build the WebSocket game server" ON)
# Default WebSocket server for the WASM page (empty = in-page two-canvas demo
# unless ?server=ws://host:port is given in the page URL).
set(TBGWAF_SERVER_URL "" CACHE STRING "Default server URL baked into the web page")

include(FetchContent)
FetchContent_Declare(
  glm
  GIT_REPOSITORY https://github.com/g-truc/glm.git
  GIT_TAG 1.0.1
)
FetchContent_MakeAvailable(glm)

if(EMSCRIPTEN OR TBGWAF_BUILD_CLIENT)
  FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG v1.91.9
  )
  FetchContent_MakeAvailable(imgui)
endif()

# App flow (Splash -> Map Select -> gameplay): flow/app_flow.yaml is the source
# of truth. Build-time only -- a host Python script emits the C++ state enum +
# transition table (so no YAML parser is linked into the app/WASM) and a
# Mermaid diagram, persisted as flow/app_flow.mmd (committed; plus .svg via
# mermaid-cli (mmdc) when available).
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(FLOW_YAML ${CMAKE_SOURCE_DIR}/flow/app_flow.yaml)
set(FLOW_TEMPLATES ${CMAKE_SOURCE_DIR}/flow/templates)
set(FLOW_GEN_DIR ${CMAKE_BINARY_DIR}/generated)
# The diagram is persisted next to the YAML that declares it (committed).
set(FLOW_MMD ${CMAKE_SOURCE_DIR}/flow/app_flow.mmd)
set(FLOW_SVG ${CMAKE_SOURCE_DIR}/flow/app_flow.svg)
add_custom_command(
  OUTPUT ${FLOW_GEN_DIR}/AppFlow.h ${FLOW_MMD}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${FLOW_GEN_DIR}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/gen_flow.py ${FLOW_YAML}
          --header ${FLOW_GEN_DIR}/AppFlow.h --mermaid ${FLOW_MMD}
          --templates ${FLOW_TEMPLATES}
  DEPENDS ${FLOW_YAML} ${CMAKE_SOURCE_DIR}/scripts/gen_flow.py
          ${FLOW_TEMPLATES}/AppFlow.h.j2 ${FLOW_TEMPLATES}/app_flow.mmd.j2
)
add_custom_target(app_flow_gen DEPENDS ${FLOW_GEN_DIR}/AppFlow.h ${FLOW_MMD})
find_program(MMDC_EXECUTABLE mmdc)
if(MMDC_EXECUTABLE)
  add_custom_command(
    OUTPUT ${FLOW_SVG}
    COMMAND ${MMDC_EXECUTABLE} -i ${FLOW_MMD} -o ${FLOW_SVG}
    DEPENDS ${FLOW_MMD}
  )
  add_custom_target(app_flow_diagram ALL DEPENDS ${FLOW_SVG})
else()
  message(STATUS "mmdc (mermaid-cli) not found: skipping app_flow.svg (Mermaid source still generated)")
endif()

# Pure game-logic sources: no SDL/GL/ImGui dependency, so they can be linked
# into both the playable app and the headless logic test binary.
set(GAME_LOGIC_SOURCES
  src/ai/JevPlanner.cpp
  src/game/Scene.cpp
  src/game/WorldChange.cpp
  src/game/Destruction.cpp
  src/game/FacadeTrim.cpp
  src/game/DebrisPhysics.cpp
  src/game/Support.cpp
  src/game/Collapse.cpp
  src/game/Geometry.cpp
  src/game/MapGenerator.cpp
  src/game/OilRig.cpp
  src/game/NavMesh.cpp
  src/game/Traversal.cpp
  src/game/Cover.cpp
  src/game/Raycast.cpp
  src/game/Visibility.cpp
  src/game/ActionChain.cpp
  src/game/GameLogic.cpp
  src/game/Throw.cpp
  src/game/TurnTimeline.cpp
  src/game/Json.cpp
  src/game/ReproLog.cpp
  src/game/DemoScenes.cpp
  src/game/BuilderScene.cpp
  src/game/VoxelOccupancy.cpp
)

# Repro logs (Builder and demo scenes) record which build made them. Resolved
# at configure time (git short hash, or "unknown" outside a checkout) and
# compiled into ReproLog.cpp only, so a new commit doesn't rebuild the world.
execute_process(
  COMMAND git rev-parse --short HEAD
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  OUTPUT_VARIABLE TBGWAF_BUILD_COMMIT
  OUTPUT_STRIP_TRAILING_WHITESPACE
  ERROR_QUIET
)
if(NOT TBGWAF_BUILD_COMMIT)
  set(TBGWAF_BUILD_COMMIT "unknown")
endif()
set_source_files_properties(src/game/ReproLog.cpp PROPERTIES
  COMPILE_DEFINITIONS "TBGWAF_BUILD_COMMIT=\"${TBGWAF_BUILD_COMMIT}\"")

add_library(tactics_logic STATIC ${GAME_LOGIC_SOURCES})
target_include_directories(tactics_logic PUBLIC src)
target_link_libraries(tactics_logic PUBLIC glm::glm)

# Wire protocol + client-side protocol logic (JSON, discrete actions, remote
# mirror): shared by the server, the WASM client, and the headless tests.
add_library(tactics_net STATIC
  src/net/Json.cpp
  src/net/Protocol.cpp
  src/net/ActionApply.cpp
  src/net/RemoteClient.cpp
  src/net/SceneSpec.cpp
  src/net/BuilderSceneSync.cpp
  src/net/GamesClient.cpp
  src/net/DebugBundle.cpp
)
target_include_directories(tactics_net PUBLIC src)
target_link_libraries(tactics_net PUBLIC tactics_logic glm::glm)

# Offline replay of an online game's debug bundle (issue #532, docs/debug-bundle.md).
if(NOT EMSCRIPTEN)
  add_executable(tactics_debug_bundle_replay src/tools/debug_bundle_replay_main.cpp)
  target_link_libraries(tactics_debug_bundle_replay PRIVATE tactics_net)
endif()

# CPU skeleton, skin and physics shared by both renderers and headless tests.
add_library(tactics_figure STATIC
  src/gfx/FigureRig.cpp
  src/gfx/FigureSkin.cpp
  src/gfx/Ragdoll.cpp
)
target_link_libraries(tactics_figure PUBLIC tactics_logic glm::glm)

set(APP_GFX_SOURCES
  src/main.cpp
  src/ui/Hud.cpp
  src/ui/Menu.cpp
  src/ui/BuilderPanel.cpp
  src/gfx/Shader.cpp
  src/gfx/Mesh.cpp
  src/gfx/Camera.cpp
  src/gfx/FrontierField.cpp
  src/gfx/FigureMesh.cpp
  src/gfx/AmbientOcclusion.cpp
  src/gfx/VoxelAo.cpp
  src/gfx/VisualPreset.cpp
  src/gfx/SceneRenderer.cpp
  src/gfx/MoveMarkerGeometry.cpp
  src/gfx/BuildingExterior.cpp
  src/gfx/StreetFixtureMesh.cpp
  src/gfx/Trees.cpp
)

if(EMSCRIPTEN)
  # Stage D: WASM/WebGL2 build, deployed to GitHub Pages. Emscripten ships
  # its own SDL2 "port" and GL emulation, so this skips the native
  # pkg-config SDL2/EGL/GLESV2 discovery entirely and instead compiles
  # ImGui's sources directly into the app (rather than reusing the native
  # `imgui` static-lib target, which is linked against those pkg-config
  # libraries).
  add_executable(tactics_app_web
    ${APP_GFX_SOURCES}
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl2.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
  )
  target_include_directories(tactics_app_web PRIVATE
    src
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
  )
  target_compile_definitions(tactics_app_web PRIVATE IMGUI_IMPL_OPENGL_ES3)
  target_include_directories(tactics_app_web PRIVATE ${FLOW_GEN_DIR})
  add_dependencies(tactics_app_web app_flow_gen)
  target_link_libraries(tactics_app_web PRIVATE tactics_figure tactics_logic tactics_net glm::glm)

  # -sUSE_SDL=2 must apply at compile time too (it changes where SDL
  # headers are found); the rest are link-only settings.
  target_compile_options(tactics_app_web PRIVATE -sUSE_SDL=2)
  # MODULARIZE: the page (web/index.html) instantiates the module twice --
  # one client per team, each with its own canvas -- so the output is a
  # factory-function .js instead of an emcc-generated HTML page.
  target_link_options(tactics_app_web PRIVATE
    -sUSE_SDL=2
    -sUSE_WEBGL2=1
    -sFULL_ES3=1
    -sALLOW_MEMORY_GROWTH=1
    -sNO_EXIT_RUNTIME=1
    -sMODULARIZE=1
    -sEXPORT_NAME=createTbgwafModule
  )
  set_target_properties(tactics_app_web PROPERTIES
    OUTPUT_NAME "tactics_app"
    SUFFIX ".js"
  )
  # Keep a copy of the page next to the build output so the build dir can be
  # served as-is for local testing. TBGWAF_SERVER_URL is substituted in.
  configure_file(${CMAKE_SOURCE_DIR}/web/index.html ${CMAKE_BINARY_DIR}/index.html @ONLY)

  # Asset & animation gallery (issue #126): a second, much smaller WASM
  # module for web/gallery.html. No ImGui and no game logic -- just the
  # shared figure/weapon rig and the gallery renderer; the page supplies
  # the item list and playback UI through the exported C API.
  add_executable(tactics_gallery_web
    src/gallery/gallery_main.cpp
    src/gallery/GalleryScene.cpp
    src/gallery/MapView.cpp
    src/gallery/BuildingShowcase.cpp
    src/gfx/Shader.cpp
    src/gfx/Mesh.cpp
    src/gfx/Camera.cpp
    src/gfx/AmbientOcclusion.cpp
    src/gfx/VoxelAo.cpp
    src/gfx/SceneRenderer.cpp
    src/gfx/MoveMarkerGeometry.cpp
    src/gfx/BuildingExterior.cpp
    src/gfx/StreetFixtureMesh.cpp
    src/gfx/Trees.cpp
    src/gfx/FrontierField.cpp
    src/gfx/FigureMesh.cpp
    src/game/Geometry.cpp
  )
  target_include_directories(tactics_gallery_web PRIVATE src)
  target_link_libraries(tactics_gallery_web PRIVATE tactics_figure tactics_logic glm::glm)
  target_compile_options(tactics_gallery_web PRIVATE -sUSE_SDL=2)
  target_link_options(tactics_gallery_web PRIVATE
    -sUSE_SDL=2
    -sUSE_WEBGL2=1
    -sFULL_ES3=1
    -sALLOW_MEMORY_GROWTH=1
    -sNO_EXIT_RUNTIME=1
    -sMODULARIZE=1
    -sEXPORT_NAME=createTbgwafGalleryModule
    -sEXPORTED_RUNTIME_METHODS=ccall
  )
  set_target_properties(tactics_gallery_web PROPERTIES
    OUTPUT_NAME "tactics_gallery"
    SUFFIX ".js"
  )
  configure_file(${CMAKE_SOURCE_DIR}/web/gallery.html ${CMAKE_BINARY_DIR}/gallery.html COPYONLY)
  configure_file(${CMAKE_SOURCE_DIR}/web/jev-preview.js ${CMAKE_BINARY_DIR}/jev-preview.js COPYONLY)
  configure_file(${CMAKE_SOURCE_DIR}/web/maps.js ${CMAKE_BINARY_DIR}/maps.js COPYONLY)
  # Map-seed goldens (issue #133): the gallery's "Map seeds" section is
  # driven by whatever PNGs sit under tests/map_goldens/. The script globs
  # at build time, so re-run it every build and a new golden shows up in
  # the gallery without touching the page.
  add_custom_target(gallery_map_seeds ALL
    COMMAND ${CMAKE_COMMAND}
            -DGOLDENS_DIR=${CMAKE_SOURCE_DIR}/tests/map_goldens
            -DBLASTS_DIR=${CMAKE_SOURCE_DIR}/tests/blast_gallery
            -DOUT_DIR=${CMAKE_BINARY_DIR}
            -P ${CMAKE_SOURCE_DIR}/scripts/gen_gallery_map_seeds.cmake
    COMMENT "Collecting map-seed goldens for the gallery")
else()
  enable_testing()

  # ---- Headless targets (no SDL2/EGL/GLESv2 needed) ----

  add_executable(tactics_logic_tests tests/logic_tests.cpp)
  target_include_directories(tactics_logic_tests PRIVATE src)
  target_link_libraries(tactics_logic_tests PRIVATE tactics_logic)
  add_test(NAME logic_tests COMMAND tactics_logic_tests)

  # Server-side move-apply profiler (PR #394 preview hang). Manual-run only,
  # like the render profilers, but headless: it times ApplyPlanAction (the
  # server's full click-flow replay of a relayed move) and facing-only
  # re-sends of the same move, in lazy (server) or eager frontier mode.
  add_executable(tactics_move_apply_profile tests/performance/move_apply_profile_main.cpp)
  target_include_directories(tactics_move_apply_profile PRIVATE src)
  target_link_libraries(tactics_move_apply_profile PRIVATE tactics_logic tactics_net)

  # Voxel-AO occupancy bake (issue #447): CPU-side, no GL.
  add_executable(tactics_voxel_occupancy_tests tests/voxel_occupancy_tests.cpp)
  target_include_directories(tactics_voxel_occupancy_tests PRIVATE src)
  target_link_libraries(tactics_voxel_occupancy_tests PRIVATE tactics_logic)
  add_test(NAME voxel_occupancy_tests COMMAND tactics_voxel_occupancy_tests)

  add_executable(tactics_cover_tests tests/cover_tests.cpp)
  target_include_directories(tactics_cover_tests PRIVATE src)
  target_link_libraries(tactics_cover_tests PRIVATE tactics_logic)
  add_test(NAME cover_tests COMMAND tactics_cover_tests)

  add_executable(tactics_figure_skin_tests tests/figure_skin_tests.cpp)
  target_link_libraries(tactics_figure_skin_tests PRIVATE tactics_figure)
  add_test(NAME figure_skin_tests COMMAND tactics_figure_skin_tests)

  add_executable(tactics_cover_pose_tests tests/cover_pose_tests.cpp)
  target_link_libraries(tactics_cover_pose_tests PRIVATE tactics_figure)
  add_test(NAME cover_pose_tests COMMAND tactics_cover_pose_tests)

  add_executable(tactics_jev_planner_tests tests/jev_planner_tests.cpp)
  target_include_directories(tactics_jev_planner_tests PRIVATE src)
  target_link_libraries(tactics_jev_planner_tests PRIVATE tactics_logic)
  add_test(NAME jev_planner_tests COMMAND tactics_jev_planner_tests)

  add_executable(tactics_map_generator_tests tests/map_generator_tests.cpp)
  target_include_directories(tactics_map_generator_tests PRIVATE src)
  target_link_libraries(tactics_map_generator_tests PRIVATE tactics_logic)
  add_test(NAME map_generator_tests COMMAND tactics_map_generator_tests)

  add_executable(tactics_oil_rig_tests tests/oil_rig_tests.cpp)
  target_link_libraries(tactics_oil_rig_tests PRIVATE tactics_logic)
  add_test(NAME oil_rig_tests COMMAND tactics_oil_rig_tests)

  add_executable(tactics_urban_terrain_tests tests/urban_terrain_tests.cpp)
  target_link_libraries(tactics_urban_terrain_tests PRIVATE tactics_logic)
  add_test(NAME urban_terrain_tests COMMAND tactics_urban_terrain_tests)

  add_executable(tactics_camera_tests tests/camera_tests.cpp src/gfx/Camera.cpp)
  target_include_directories(tactics_camera_tests PRIVATE src)
  target_link_libraries(tactics_camera_tests PRIVATE glm::glm)
  add_test(NAME camera_tests COMMAND tactics_camera_tests)

  add_executable(tactics_frontier_field_tests tests/frontier_field_tests.cpp
                 src/gfx/FrontierField.cpp)
  target_include_directories(tactics_frontier_field_tests PRIVATE src)
  target_link_libraries(tactics_frontier_field_tests PRIVATE tactics_logic)
  add_test(NAME frontier_field_tests COMMAND tactics_frontier_field_tests)

  add_executable(tactics_move_marker_tests tests/move_marker_tests.cpp
                 src/gfx/MoveMarkerGeometry.cpp)
  target_include_directories(tactics_move_marker_tests PRIVATE src)
  target_link_libraries(tactics_move_marker_tests PRIVATE tactics_logic)
  add_test(NAME move_marker_tests COMMAND tactics_move_marker_tests)

  add_executable(tactics_ragdoll_tests tests/ragdoll_tests.cpp)
  target_link_libraries(tactics_ragdoll_tests PRIVATE tactics_figure)
  add_test(NAME ragdoll_tests COMMAND tactics_ragdoll_tests)

  # Demo-scene repro logs (issue #240): record -> replay equality, log
  # format round-trip, and the headless replay CLI.
  add_executable(tactics_repro_log_tests tests/repro_log_tests.cpp)
  target_include_directories(tactics_repro_log_tests PRIVATE src)
  target_link_libraries(tactics_repro_log_tests PRIVATE tactics_logic)
  add_test(NAME repro_log_tests COMMAND tactics_repro_log_tests)

  # Builder scenes: BuildScene, SurfaceHeightAt, JSON form, and builder logs
  # (embedded scene) replaying through both replay paths.
  add_executable(tactics_builder_scene_tests tests/builder_scene_tests.cpp)
  target_include_directories(tactics_builder_scene_tests PRIVATE src)
  target_link_libraries(tactics_builder_scene_tests PRIVATE tactics_logic)
  add_test(NAME builder_scene_tests COMMAND tactics_builder_scene_tests)

  add_executable(tactics_repro_replay src/tools/repro_replay_main.cpp)
  target_include_directories(tactics_repro_replay PRIVATE src)
  target_link_libraries(tactics_repro_replay PRIVATE tactics_logic)

  # YAML gameplay scenarios (issue #14): a native-only, test-only dependency,
  # so it's kept out of tactics_logic (which the WASM build also links) to
  # avoid cross-compiling yaml-cpp for Emscripten.
  set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
  set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    yaml-cpp
    GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
    GIT_TAG 0.8.0
  )
  FetchContent_MakeAvailable(yaml-cpp)

  add_library(tactics_scenario STATIC tests/scenario/Scenario.cpp)
  target_include_directories(tactics_scenario PUBLIC src tests)
  target_link_libraries(tactics_scenario PUBLIC tactics_logic tactics_net tactics_figure yaml-cpp::yaml-cpp)

  add_executable(tactics_scenario_tests tests/scenario_tests.cpp)
  target_include_directories(tactics_scenario_tests PRIVATE src tests)
  target_link_libraries(tactics_scenario_tests PRIVATE tactics_scenario)
  add_test(
    NAME scenario_tests
    COMMAND tactics_scenario_tests
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  )

  # Multi-action turns (issue #399): budget, freeze/carry-over, protocol, Jev.
  add_executable(tactics_action_chain_tests tests/action_chain_tests.cpp)
  target_include_directories(tactics_action_chain_tests PRIVATE src tests)
  target_link_libraries(tactics_action_chain_tests PRIVATE tactics_net tactics_logic)
  add_test(NAME action_chain_tests COMMAND tactics_action_chain_tests)

  # Beta tester L0 (issue #458): helpers of the no-LLM game fuzzer (built
  # with the server below) and their unit tests.
  add_library(tactics_beta_fuzz STATIC tests/beta/Fuzzer.cpp)
  target_include_directories(tactics_beta_fuzz PUBLIC src tests)
  target_link_libraries(tactics_beta_fuzz PUBLIC tactics_scenario)

  add_executable(tactics_beta_fuzzer_tests tests/beta_fuzzer_tests.cpp)
  target_include_directories(tactics_beta_fuzzer_tests PRIVATE src tests)
  target_link_libraries(tactics_beta_fuzzer_tests PRIVATE tactics_beta_fuzz)
  add_test(NAME beta_fuzzer_tests COMMAND tactics_beta_fuzzer_tests)

  add_executable(tactics_net_tests tests/net_tests.cpp)
  target_link_libraries(tactics_net_tests PRIVATE tactics_net)
  add_test(NAME net_tests COMMAND tactics_net_tests)

  if(TBGWAF_BUILD_SERVER)
    # SQLite (public-domain amalgamation, compiled in: no system package, and
    # the runtime image needs no libsqlite3) backs the game store (src/server/GameStore).
    FetchContent_Declare(
      sqlite_amalgamation
      URL https://www.sqlite.org/2024/sqlite-amalgamation-3450100.zip
      URL_HASH SHA256=5592243caf28b2cdef41e6ab58d25d653dfc53deded8450eb66072c929f030c4
    )
    FetchContent_MakeAvailable(sqlite_amalgamation)
    add_library(sqlite3_static STATIC ${sqlite_amalgamation_SOURCE_DIR}/sqlite3.c)
    target_include_directories(sqlite3_static PUBLIC ${sqlite_amalgamation_SOURCE_DIR})
    target_compile_definitions(sqlite3_static PRIVATE SQLITE_OMIT_LOAD_EXTENSION SQLITE_THREADSAFE=1)
    set_target_properties(sqlite3_static PROPERTIES C_STANDARD 99)
    target_link_libraries(sqlite3_static PUBLIC ${CMAKE_DL_LIBS} pthread)

    add_library(tactics_server_lib STATIC
      src/server/GameStore.cpp
      src/server/GameSession.cpp
      src/server/HttpClient.cpp
      src/server/JevBot.cpp
      src/server/Lobby.cpp
      src/server/SceneStore.cpp
      src/server/WebSocket.cpp
      src/server/Server.cpp
    )
    target_include_directories(tactics_server_lib PUBLIC src)
    target_link_libraries(tactics_server_lib PUBLIC tactics_net tactics_logic sqlite3_static)

    add_executable(tbgwaf_server src/server/server_main.cpp)
    target_link_libraries(tbgwaf_server PRIVATE tactics_server_lib)

    # Same server with the loopback-only test control tap compiled in (never
    # shipped): drives the networked scenario tests.
    add_executable(tbgwaf_server_testctl src/server/server_main.cpp)
    target_compile_definitions(tbgwaf_server_testctl PRIVATE TBGWAF_TEST_CONTROL)
    target_link_libraries(tbgwaf_server_testctl PRIVATE tactics_server_lib)

    add_executable(tactics_net_scenario_tests tests/net_scenario_tests.cpp tests/net/WsClient.cpp)
    target_include_directories(tactics_net_scenario_tests PRIVATE src tests tests/net)
    target_link_libraries(tactics_net_scenario_tests PRIVATE tactics_scenario tactics_server_lib)
    add_dependencies(tactics_net_scenario_tests tbgwaf_server_testctl)
    add_test(
      NAME net_scenario_tests
      COMMAND tactics_net_scenario_tests $<TARGET_FILE:tbgwaf_server_testctl> tests/scenarios
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )

    add_executable(tactics_traversal_tests tests/traversal_tests.cpp)
    target_link_libraries(tactics_traversal_tests PRIVATE tactics_server_lib)
    add_test(NAME traversal_tests COMMAND tactics_traversal_tests)

    add_executable(tactics_move_boundary_tests tests/move_boundary_tests.cpp)
    target_link_libraries(tactics_move_boundary_tests PRIVATE tactics_server_lib)
    add_test(NAME move_boundary_tests COMMAND tactics_move_boundary_tests)

    # "integration" suite: headless apps (menu flow + RemoteClient + GamesClient)
    # against a real test-control server with a temp SQLite DB, including
    # server restarts and killed clients. Scenarios: tests/integration/*.yaml.
    add_executable(tactics_integration_tests tests/integration_tests.cpp
      tests/net/IntegrationRunner.cpp tests/net/WsClient.cpp)
    target_include_directories(tactics_integration_tests PRIVATE src tests tests/net ${FLOW_GEN_DIR})
    target_link_libraries(tactics_integration_tests PRIVATE tactics_scenario tactics_server_lib)
    add_dependencies(tactics_integration_tests tbgwaf_server_testctl app_flow_gen)
    add_test(
      NAME integration_tests
      COMMAND tactics_integration_tests --server $<TARGET_FILE:tbgwaf_server_testctl>
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(integration_tests PROPERTIES TIMEOUT 900)

    # Beta tester L1 (issue #459): structured play API (MCP) over the test
    # server for an LLM agent; see docs/beta-tester.md.
    add_library(tactics_beta STATIC tests/beta/BetaPlay.cpp tests/net/WsClient.cpp)
    target_include_directories(tactics_beta PUBLIC src tests tests/net tests/beta)
    target_link_libraries(tactics_beta PUBLIC tactics_scenario tactics_server_lib)
    add_executable(tactics_beta_play tests/beta/beta_play_main.cpp)
    target_link_libraries(tactics_beta_play PRIVATE tactics_beta)
    add_dependencies(tactics_beta_play tbgwaf_server_testctl)
    add_executable(tactics_beta_play_tests tests/beta_play_tests.cpp)
    target_link_libraries(tactics_beta_play_tests PRIVATE tactics_beta)
    add_dependencies(tactics_beta_play_tests tbgwaf_server_testctl)
    add_test(
      NAME beta_play_tests
      COMMAND tactics_beta_play_tests $<TARGET_FILE:tbgwaf_server_testctl> ${CMAKE_BINARY_DIR}/beta_play_tests_out
    )

    # Beta tester L0 (issue #458): the scheduled no-LLM game fuzzer, run by
    # .github/workflows/beta-tester.yml (not ctest). -rdynamic exports the
    # game's symbols so crash backtraces -- and so finding signatures -- name
    # functions instead of raw offsets.
    add_executable(tactics_beta_fuzzer tests/beta/beta_fuzzer_main.cpp tests/net/WsClient.cpp)
    target_include_directories(tactics_beta_fuzzer PRIVATE src tests tests/net)
    target_link_libraries(tactics_beta_fuzzer PRIVATE tactics_beta_fuzz tactics_server_lib)
    target_link_options(tactics_beta_fuzzer PRIVATE -rdynamic)
    add_dependencies(tactics_beta_fuzzer tbgwaf_server_testctl)

    add_executable(tactics_server_tests tests/server_tests.cpp)
    target_link_libraries(tactics_server_tests PRIVATE tactics_server_lib)
    add_test(NAME server_tests COMMAND tactics_server_tests)
  endif()

  if(TBGWAF_BUILD_CLIENT)
    # ---- Client app + GL-dependent tests ----
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(SDL2 REQUIRED IMPORTED_TARGET sdl2)
    pkg_check_modules(EGL REQUIRED IMPORTED_TARGET egl)
    pkg_check_modules(GLESV2 REQUIRED IMPORTED_TARGET glesv2)

    add_library(imgui STATIC
      ${imgui_SOURCE_DIR}/imgui.cpp
      ${imgui_SOURCE_DIR}/imgui_draw.cpp
      ${imgui_SOURCE_DIR}/imgui_tables.cpp
      ${imgui_SOURCE_DIR}/imgui_widgets.cpp
      ${imgui_SOURCE_DIR}/backends/imgui_impl_sdl2.cpp
      ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui PUBLIC
      ${imgui_SOURCE_DIR}
      ${imgui_SOURCE_DIR}/backends
    )
    target_compile_definitions(imgui PUBLIC IMGUI_IMPL_OPENGL_ES3)
    target_link_libraries(imgui PUBLIC PkgConfig::SDL2 PkgConfig::GLESV2)

    # SDL-free GL rendering code (issue #14 stage 2): shared between the
    # interactive app and the headless visual scenario runner so both draw the
    # per-team fog-of-war panes through the exact same code path.
    add_library(tactics_gfx STATIC
      src/gfx/Shader.cpp
      src/gfx/Mesh.cpp
      src/gfx/Camera.cpp
      src/gfx/FigureMesh.cpp
      src/gfx/AmbientOcclusion.cpp
      src/gfx/VoxelAo.cpp
      src/gfx/VisualPreset.cpp
      src/gfx/SceneRenderer.cpp
      src/gfx/MoveMarkerGeometry.cpp
      src/gfx/BuildingExterior.cpp
      src/gfx/StreetFixtureMesh.cpp
      src/gfx/Trees.cpp
      src/gfx/FrontierField.cpp
    )
    target_include_directories(tactics_gfx PUBLIC src)
    target_link_libraries(tactics_gfx PUBLIC tactics_figure tactics_logic PkgConfig::GLESV2 glm::glm)

    add_executable(tactics_building_exterior_tests tests/building_exterior_tests.cpp)
    target_link_libraries(tactics_building_exterior_tests PRIVATE tactics_gfx)
    add_test(NAME building_exterior_tests COMMAND tactics_building_exterior_tests)

    # Visual presets (issue #515): each preset's values and lossless
    # Dark/Light round trips, GL-free.
    add_executable(tactics_visual_preset_tests tests/visual_preset_tests.cpp)
    target_include_directories(tactics_visual_preset_tests PRIVATE tests)
    target_link_libraries(tactics_visual_preset_tests PRIVATE tactics_gfx)
    add_test(NAME visual_preset_tests COMMAND tactics_visual_preset_tests)

    # Per-team HUD (Turn panel, action menu, team label), shared by the
    # interactive app and the visual scenario runner.
    add_library(tactics_ui STATIC src/ui/Hud.cpp src/ui/Menu.cpp src/ui/BuilderPanel.cpp)
    target_include_directories(tactics_ui PUBLIC src ${FLOW_GEN_DIR})
    add_dependencies(tactics_ui app_flow_gen)
    target_link_libraries(tactics_ui PUBLIC tactics_logic tactics_gfx imgui glm::glm)

    # Asset & animation gallery (issue #126): shared catalog/renderer, a
    # native interactive viewer.
    add_library(tactics_gallery STATIC src/gallery/GalleryScene.cpp src/gallery/MapView.cpp
      src/gallery/BuildingShowcase.cpp)
    target_include_directories(tactics_gallery PUBLIC src)
    target_link_libraries(tactics_gallery PUBLIC tactics_gfx tactics_logic glm::glm)

    add_executable(tactics_gallery_app src/gallery/gallery_main.cpp)
    target_include_directories(tactics_gallery_app PRIVATE src)
    target_link_libraries(tactics_gallery_app PRIVATE
      tactics_gallery
      PkgConfig::SDL2
      PkgConfig::EGL
      PkgConfig::GLESV2
    )

    add_executable(tactics_app src/main.cpp src/tools/HudTestDriver.cpp)
    target_include_directories(tactics_app PRIVATE src ${FLOW_GEN_DIR})
    add_dependencies(tactics_app app_flow_gen)
    target_link_libraries(tactics_app PRIVATE
      tactics_logic
      tactics_net
      tactics_gfx
      tactics_ui
      imgui
      PkgConfig::SDL2
      PkgConfig::EGL
      PkgConfig::GLESV2
      glm::glm
    )


    # HUD unit tests (PR #426): tracker/card symbology and squad panel
    # layout against a real ImGui context, headless (no GL). Registered as
    # ctest hud_tests; its own suite with the hud_input_* app-driver tests
    # below (CI runs them in a dedicated job via `ctest -R '^hud_'`).
    add_executable(tactics_hud_tests tests/hud_tests.cpp)
    target_include_directories(tactics_hud_tests PRIVATE src tests)
    target_link_libraries(tactics_hud_tests PRIVATE
      tactics_ui
      tactics_gfx
      imgui
      glm::glm
    )

    # Visual scenario runner (issue #14 stages 2+3): PNG golden capture/diff
    # and per-team scenario videos. stb supplies single-header PNG read/write;
    # header-only, so only its source dir is needed (no CMakeLists to add).
    FetchContent_Declare(
      stb
      GIT_REPOSITORY https://github.com/nothings/stb.git
      GIT_TAG 2c980bb59875b0d32144a71867fbdebb2f77cd20
    )
    FetchContent_MakeAvailable(stb)

    add_executable(tactics_visual_tests tests/visual/visual_main.cpp tests/net/WsClient.cpp)
    target_include_directories(tactics_visual_tests PRIVATE src tests tests/net ${stb_SOURCE_DIR})
    target_link_libraries(tactics_visual_tests PRIVATE
      tactics_scenario
      tactics_gfx
      tactics_ui
      imgui
      PkgConfig::SDL2
      PkgConfig::EGL
    )
    if(TBGWAF_BUILD_SERVER)
      # --server mode films scenarios through the test-control server build.
      add_dependencies(tactics_visual_tests tbgwaf_server_testctl)
      target_link_libraries(tactics_visual_tests PRIVATE tactics_server_lib)
    endif()

    if(TBGWAF_BUILD_SERVER)
      # Filmed integration scenarios (one video per app) for the PR review
      # page; same Runner as tactics_integration_tests. The pass/fail gate is
      # integration_tests; integration_visual_tests checks its screenshots.
      add_executable(tactics_integration_visual tests/visual/integration_visual_main.cpp
        tests/net/IntegrationRunner.cpp tests/net/WsClient.cpp)
      target_include_directories(tactics_integration_visual PRIVATE
        src tests tests/net ${FLOW_GEN_DIR} ${stb_SOURCE_DIR})
      target_link_libraries(tactics_integration_visual PRIVATE
        tactics_scenario tactics_server_lib tactics_gfx tactics_ui imgui PkgConfig::SDL2 PkgConfig::EGL)
      add_dependencies(tactics_integration_visual tbgwaf_server_testctl app_flow_gen)
    endif()

    # Map-only golden renders of seeded generated cities (no units/teams).
    add_executable(tactics_map_visual_tests tests/visual/map_visual_main.cpp)
    target_include_directories(tactics_map_visual_tests PRIVATE src tests ${stb_SOURCE_DIR})
    target_link_libraries(tactics_map_visual_tests PRIVATE
      tactics_gallery
      tactics_logic
      tactics_gfx
      PkgConfig::SDL2
      PkgConfig::EGL
    )

    # Observational renderer benchmark (issue #202). Kept out of ctest: it
    # intentionally samples hosted-runner timing and is dispatched manually,
    # while normal CI remains deterministic and pass/fail.
    add_executable(tactics_performance_suite tests/performance/performance_main.cpp)
    target_include_directories(tactics_performance_suite PRIVATE src)
    target_link_libraries(tactics_performance_suite PRIVATE
      tactics_logic
      tactics_gfx
      PkgConfig::SDL2
      PkgConfig::EGL
    )

    # Planning-phase frame profiler (issue #400 follow-up). Manual-run only:
    # it prices the planning state as plans accumulate (move ghosts and their
    # FOV mask passes, planned shot cones) against the empty-plan baseline.
    add_executable(tactics_planning_profile tests/performance/planning_profile_main.cpp)
    target_include_directories(tactics_planning_profile PRIVATE src)
    target_link_libraries(tactics_planning_profile PRIVATE
      tactics_logic
      tactics_gfx
      PkgConfig::SDL2
      PkgConfig::EGL
    )

    # Move-planning frame/click profiler (issue #256). Also manual-run only:
    # it times the frontier-open planning state (frontier raycast fade, move
    # click latency) on a seed of choice, with and without occlusion fade.
    add_executable(tactics_frontier_profile tests/performance/frontier_profile_main.cpp)
    target_include_directories(tactics_frontier_profile PRIVATE src)
    target_link_libraries(tactics_frontier_profile PRIVATE
      tactics_logic
      tactics_gfx
      PkgConfig::SDL2
      PkgConfig::EGL
    )

    # Renders the gallery's blast-in-building frames (tests/blast_gallery/);
    # run under xvfb-run, see tests/visual/blast_gallery_main.cpp.
    add_executable(tactics_blast_gallery tests/visual/blast_gallery_main.cpp)
    target_include_directories(tactics_blast_gallery PRIVATE tests ${stb_SOURCE_DIR})
    target_link_libraries(tactics_blast_gallery PRIVATE tactics_gfx tactics_logic PkgConfig::SDL2
                                                        PkgConfig::EGL)

    find_program(XVFB_RUN_EXECUTABLE xvfb-run)
    if(XVFB_RUN_EXECUTABLE)
      add_executable(tactics_tree_render_tests tests/visual/tree_render_tests.cpp)
      target_include_directories(tactics_tree_render_tests PRIVATE tests ${stb_SOURCE_DIR})
      target_link_libraries(tactics_tree_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                              PkgConfig::EGL)
      add_test(NAME tree_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum $<TARGET_FILE:tactics_tree_render_tests>)
      set_tests_properties(tree_render_tests PROPERTIES
        TIMEOUT 120
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11")
      add_executable(tactics_thermal_render_tests tests/visual/thermal_render_tests.cpp)
      target_link_libraries(tactics_thermal_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                              PkgConfig::EGL)
      add_test(
        NAME thermal_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum $<TARGET_FILE:tactics_thermal_render_tests>
      )
      set_tests_properties(thermal_render_tests PROPERTIES
        TIMEOUT 120
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      add_executable(tactics_npr_render_tests tests/visual/npr_render_tests.cpp)
      target_link_libraries(tactics_npr_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                          PkgConfig::EGL)
      add_test(
        NAME npr_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum $<TARGET_FILE:tactics_npr_render_tests>
      )
      set_tests_properties(npr_render_tests PROPERTIES
        TIMEOUT 120
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      # Issue #519: sun shadow edges follow the casting roof edge at any map size.
      add_executable(tactics_shadow_bias_render_tests tests/visual/shadow_bias_render_tests.cpp)
      target_link_libraries(tactics_shadow_bias_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                                  PkgConfig::EGL)
      add_test(
        NAME shadow_bias_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum
                $<TARGET_FILE:tactics_shadow_bias_render_tests>
      )
      set_tests_properties(shadow_bias_render_tests PROPERTIES
        TIMEOUT 240
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      add_executable(tactics_diorama_render_tests tests/visual/diorama_render_tests.cpp)
      target_link_libraries(tactics_diorama_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                               PkgConfig::EGL)
      add_test(NAME diorama_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum $<TARGET_FILE:tactics_diorama_render_tests>)
      set_tests_properties(diorama_render_tests PROPERTIES
        TIMEOUT 120
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11")
      # Voxel AO hybrid (issue #447): toggle/determinism/bounce/re-bake
      # assertions without goldens.
      add_executable(tactics_voxel_ao_render_tests tests/visual/voxel_ao_render_tests.cpp)
      target_link_libraries(tactics_voxel_ao_render_tests PRIVATE tactics_gfx PkgConfig::SDL2
                                                               PkgConfig::EGL)
      add_test(
        NAME voxel_ao_render_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum
                $<TARGET_FILE:tactics_voxel_ao_render_tests>
      )
      set_tests_properties(voxel_ao_render_tests PROPERTIES
        TIMEOUT 240
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      # Issue #461: see-through occluder set for a roof-standing figure in
      # move mode (loads tests/scenarios, so it runs from the source dir).
      add_executable(tactics_see_through_roof_tests tests/visual/see_through_roof_tests.cpp)
      target_link_libraries(tactics_see_through_roof_tests PRIVATE tactics_gfx tactics_scenario
                                                                PkgConfig::SDL2 PkgConfig::EGL)
      add_test(
        NAME see_through_roof_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum $<TARGET_FILE:tactics_see_through_roof_tests>
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      )
      set_tests_properties(see_through_roof_tests PROPERTIES
        TIMEOUT 300
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      # Golden-screenshot regression run (no --video: ffmpeg isn't needed for
      # the ctest pass, only for the PR review page built in CI).
      add_test(
        NAME visual_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                $<TARGET_FILE:tactics_visual_tests> --out-dir ${CMAKE_BINARY_DIR}/visual_out
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      )
      # 83 scenarios take ~230 s on the CI runner and the suite grows with
      # each PR that pins a new rendering behaviour; 300 s left no headroom
      # (PR #304's two see-through scenarios tipped it over).
      # Runs alongside other heavy ctest jobs; wall time varies 230-510+ s, so
      # 600 s flaked (cover scenarios now also settle their pose blend).
      # Whole ctest step already takes ~28 min on CI; 1800 s timed out once
      # the roof-shooter scenario was added. 3600 s timed out at 142 scenarios;
      # CI now runs them sharded (ci.yml), so this only bounds a local ctest.
      set_tests_properties(visual_tests PROPERTIES
        TIMEOUT 7200
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      if(TBGWAF_BUILD_SERVER)
        # Same scenarios, rendered per team from a real server's RemoteClients.
        add_test(
          NAME visual_server_tests
          COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                  $<TARGET_FILE:tactics_visual_tests> --skip-goldens
                  --server $<TARGET_FILE:tbgwaf_server_testctl>
                  --out-dir ${CMAKE_BINARY_DIR}/visual_server_out
          WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
        set_tests_properties(visual_server_tests PROPERTIES
          TIMEOUT 1200
          ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
        )
      endif()
      add_test(
        NAME map_visual_tests
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                $<TARGET_FILE:tactics_map_visual_tests> --out-dir ${CMAKE_BINARY_DIR}/map_visual_out
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      )
      set_tests_properties(map_visual_tests PROPERTIES
        TIMEOUT 900
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
      )
      if(TBGWAF_BUILD_SERVER)
        # `screenshot:` steps of tests/integration/*.yaml vs
        # tests/integration_goldens/ (low tolerance; no video, no ffmpeg).
        add_test(
          NAME integration_visual_tests
          COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                  $<TARGET_FILE:tactics_integration_visual> --strict --no-video
                  --server $<TARGET_FILE:tbgwaf_server_testctl>
                  --out ${CMAKE_BINARY_DIR}/integration_visual_out
          WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
        set_tests_properties(integration_visual_tests PROPERTIES
          TIMEOUT 1800
          ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
        )
        # Issue #529: a deliberately failing assert and golden diff
        # (tests/integration_selftest*) must fail both runners, and the review
        # page must mark exactly those scenarios failed.
        add_test(
          NAME integration_gate_selftest
          COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                  ${Python3_EXECUTABLE} -B tests/scripts/integration_gate_selftest.py
                  --headless $<TARGET_FILE:tactics_integration_tests>
                  --visual $<TARGET_FILE:tactics_integration_visual>
                  --server $<TARGET_FILE:tbgwaf_server_testctl>
                  --out ${CMAKE_BINARY_DIR}/integration_gate_selftest_out
          WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
        set_tests_properties(integration_gate_selftest PROPERTIES
          TIMEOUT 300
          ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11"
        )
      endif()
    endif()
    if(XVFB_RUN_EXECUTABLE)
      add_test(
        NAME smoke_test
        COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                $<TARGET_FILE:tactics_app>
      )
    else()
      add_test(NAME smoke_test COMMAND tactics_app)
    endif()
    # The smoke tests pin the mobile AO preset: the native default (desktop)
    # costs ~4x per frame under software GL (issue #447); mobile still runs
    # the voxel path at about the SSAO-only cost.
    set_tests_properties(smoke_test PROPERTIES
      TIMEOUT 600
      ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11;TBGWAF_SMOKE_TEST=1;TBGWAF_AO_PRESET=mobile"
    )
    # HUD input tests (PR #426): the real app frame loop driven by real SDL
    # input -- mouse taps, and mobile-style touch taps (finger events plus
    # the emulated touch-mouse events a mobile browser's SDL port
    # synthesizes) -- aimed at where the HUD drew the squad cards and
    # figures, alternating between them, with selection asserts and a
    # frames-keep-advancing freeze watchdog (src/tools/HudTestDriver.cpp).
    # Their own suite with ctest hud_tests (unit); CI runs `ctest -R '^hud_'`
    # in a dedicated job, and the other jobs exclude them.
    add_test(NAME hud_tests COMMAND tactics_hud_tests)
    set_tests_properties(hud_tests PROPERTIES TIMEOUT 600)
    if(XVFB_RUN_EXECUTABLE)
      foreach(hud_script mouse touch throw_aim)
        add_test(
          NAME hud_input_${hud_script}
          COMMAND ${XVFB_RUN_EXECUTABLE} --auto-servernum --server-args=-screen\ 0\ 1280x1024x24
                  $<TARGET_FILE:tactics_app>
        )
        # Single pane (Blue only) and HUD-only render: the taps exercise the
        # HUD and the camera projection, not the 3D scene.
        set_tests_properties(hud_input_${hud_script} PROPERTIES
          TIMEOUT 180
          ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11;TBGWAF_HUD_TEST=${hud_script};TBGWAF_MAP_SEED=7;TBGWAF_SINGLE_PANE=1;TBGWAF_HUD_ONLY=1"
        )
      endforeach()
    endif()
    # Builder smoke: the app walks Splash -> Game Mode -> Builder (rendering
    # the card thumbnails) -> the editor -> a hotseat game on its hardcoded
    # smoke scene, plays a scripted round, records the session and writes the
    # log on exit; the headless CLI then replays it and checks every recorded
    # state hash.
    if(XVFB_RUN_EXECUTABLE)
      add_test(
        NAME builder_smoke_test
        COMMAND ${CMAKE_COMMAND}
                -DXVFB=${XVFB_RUN_EXECUTABLE}
                -DAPP=$<TARGET_FILE:tactics_app>
                -DREPLAY=$<TARGET_FILE:tactics_repro_replay>
                -DLOG=${CMAKE_BINARY_DIR}/builder_smoke_repro.jsonl
                -P ${CMAKE_SOURCE_DIR}/scripts/builder_smoke_test.cmake
      )
      set_tests_properties(builder_smoke_test PROPERTIES
        TIMEOUT 600
        ENVIRONMENT "LIBGL_ALWAYS_SOFTWARE=1;SDL_VIDEODRIVER=x11;TBGWAF_SMOKE_TEST=1;TBGWAF_SMOKE_BUILDER=1;TBGWAF_AO_PRESET=mobile;TBGWAF_REPRO_OUT=${CMAKE_BINARY_DIR}/builder_smoke_repro.jsonl"
      )
    endif()
  endif()
endif()
