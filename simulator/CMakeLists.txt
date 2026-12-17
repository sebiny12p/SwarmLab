cmake_minimum_required(VERSION 3.20)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
project(SwarmLab LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if (EMSCRIPTEN)
    set(PLATFORM "Web" CACHE STRING "" FORCE)
    set(GRAPHICS "GRAPHICS_API_OPENGL_ES2" CACHE STRING "" FORCE)
endif()

# Reuse cached Raylib 5.0 source if already fetched in simulator/build/_deps/raylib-src
set(LOCAL_RAYLIB_CACHE "${CMAKE_CURRENT_SOURCE_DIR}/build/_deps/raylib-src")
if (EXISTS "${LOCAL_RAYLIB_CACHE}/CMakeLists.txt")
    set(FETCHCONTENT_SOURCE_DIR_RAYLIB "${LOCAL_RAYLIB_CACHE}" CACHE PATH "" FORCE)
endif()

# Fetch and build Raylib 5.0
include(FetchContent)
FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.0
    GIT_SHALLOW TRUE
)

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(raylib)

# Core simulation library shared by app and automated regression tests
set(CORE_SOURCES
    src/Drone.cpp
    src/Aerodynamics.cpp
    src/Swarm.cpp
    src/LiveBridge.cpp
    src/ExperimentRunner.cpp
    src/SettingsManager.cpp
    src/MissionManager.cpp
    src/FlightReplay.cpp
)

add_library(swarm_core STATIC ${CORE_SOURCES})
target_include_directories(swarm_core PUBLIC include)
if (WIN32)
    target_compile_definitions(swarm_core PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
endif()
target_link_libraries(swarm_core PUBLIC raylib)

if (WIN32)
    target_link_libraries(swarm_core PUBLIC winmm gdi32 opengl32 ws2_32)
endif()

add_executable(SwarmLab
    src/main.cpp
    src/Renderer3D.cpp
    src/Win32Utils.cpp
)
set_target_properties(SwarmLab PROPERTIES OUTPUT_NAME "SwarmLab")
target_link_libraries(SwarmLab PRIVATE swarm_core)

if (WIN32)
    target_sources(SwarmLab PRIVATE assets/swarmlab.rc)
    target_link_libraries(SwarmLab PRIVATE dwmapi)
    if (MINGW)
        target_link_options(SwarmLab PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
elseif (EMSCRIPTEN)
    set_target_properties(SwarmLab PROPERTIES SUFFIX ".html")
    target_link_options(SwarmLab PRIVATE
        "-sUSE_GLFW=3"
        "-sALLOW_MEMORY_GROWTH=1"
        "-sINITIAL_MEMORY=134217728"
        "-sTOTAL_STACK=4MB"
        "--preload-file" "${CMAKE_CURRENT_SOURCE_DIR}/assets@/assets"
        "SHELL:--exclude-file *.rc"
        "SHELL:--exclude-file *.ico"
        "--shell-file" "${CMAKE_CURRENT_SOURCE_DIR}/web_shell.html"
    )
endif()

if (NOT EMSCRIPTEN)
    enable_testing()
    add_executable(swarmlab_tests tests/test_suite.cpp)
    target_link_libraries(swarmlab_tests PRIVATE swarm_core)
    if (WIN32 AND MINGW)
        target_link_options(swarmlab_tests PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
    add_test(NAME swarmlab_unit_tests COMMAND swarmlab_tests)

    # Headless real-time live runner (SwarmLab core + LiveBridge, no window) for end-to-end HIL bridge tests
    add_executable(swarmlab_live_headless tools/live_headless.cpp)
    target_link_libraries(swarmlab_live_headless PRIVATE swarm_core)
    if (WIN32 AND MINGW)
        target_link_options(swarmlab_live_headless PRIVATE -static -static-libgcc -static-libstdc++)
    endif()
endif()
