cmake_minimum_required(VERSION 3.20)
project(mannequin VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

# ── mannequin_core -- proportions, skeleton, pose, IK, scene, files. NO GTK. ──
# The seam is enforced by the build graph: a gtkmm include under core/ fails
# to compile, so the core stays headless-testable.
find_package(nlohmann_json 3.9 REQUIRED)   # header-only; used by the file formats

add_library(mannequin_core STATIC
    src/core/Body.cpp
    src/core/Skeleton.cpp
    src/core/Pose.cpp
    src/core/IK.cpp
    src/core/Scene.cpp
    src/core/Files.cpp
    src/core/Mesh.cpp
    src/core/ActionFigure.cpp
    src/core/FigureData.cpp
    src/core/Camera.cpp
    src/core/Edit.cpp
    src/core/Storyboard.cpp
    src/core/Lighting.cpp
    src/core/Print.cpp
)
target_include_directories(mannequin_core PUBLIC include)
target_link_libraries(mannequin_core PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(mannequin_core PRIVATE -Wall -Wextra)

add_executable(mannequin_selftest src/selftest.cpp)
target_link_libraries(mannequin_selftest PRIVATE mannequin_core)

enable_testing()
add_test(NAME selftest COMMAND mannequin_selftest)

# ── mannequin -- the GTK app ─────────────────────────────────────────────────
# Skipped (loudly) when the toolkit is missing, so the core still builds and
# tests anywhere.
find_package(PkgConfig REQUIRED)
pkg_check_modules(GTKMM gtkmm-4.0>=4.10)
pkg_check_modules(ADW libadwaita-1>=1.5)
pkg_check_modules(EPOXY epoxy)
find_program(GLIB_COMPILE_RESOURCES glib-compile-resources)

if(GTKMM_FOUND AND ADW_FOUND AND EPOXY_FOUND AND GLIB_COMPILE_RESOURCES)
    set(GRES_C ${CMAKE_CURRENT_BINARY_DIR}/mannequin_resources.c)
    add_custom_command(
        OUTPUT  ${GRES_C}
        COMMAND ${GLIB_COMPILE_RESOURCES} --target=${GRES_C}
                --sourcedir=${CMAKE_CURRENT_SOURCE_DIR} --generate-source
                ${CMAKE_CURRENT_SOURCE_DIR}/data/mannequin.gresource.xml
        DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/data/mannequin.gresource.xml
                ${CMAKE_CURRENT_SOURCE_DIR}/data/io.github.scott8420.Mannequin.svg
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/body.vert
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/body.frag
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/floor.vert
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/floor.frag
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/overlay.vert
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/overlay.frag
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/shadow.frag
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/ink.vert
                ${CMAKE_CURRENT_SOURCE_DIR}/shaders/ink.frag
        VERBATIM)
    enable_language(C)

    add_executable(mannequin
        src/main.cpp
        src/ui/App.cpp
        src/ui/Shell.cpp
        src/ui/Document.cpp
        src/ui/Progress.cpp
        src/ui/Viewport.cpp
        ${GRES_C}
    )
    target_compile_definitions(mannequin PRIVATE MANNEQUIN_VERSION="${PROJECT_VERSION}")
    target_include_directories(mannequin PRIVATE include
        ${GTKMM_INCLUDE_DIRS} ${ADW_INCLUDE_DIRS} ${EPOXY_INCLUDE_DIRS})
    target_link_directories(mannequin PRIVATE
        ${GTKMM_LIBRARY_DIRS} ${ADW_LIBRARY_DIRS} ${EPOXY_LIBRARY_DIRS})
    target_link_libraries(mannequin PRIVATE mannequin_core
        ${GTKMM_LIBRARIES} ${ADW_LIBRARIES} ${EPOXY_LIBRARIES})
    target_compile_options(mannequin PRIVATE -Wall -Wextra
        ${GTKMM_CFLAGS_OTHER} ${ADW_CFLAGS_OTHER} ${EPOXY_CFLAGS_OTHER})
    message(STATUS "mannequin: GTK app target ENABLED")
else()
    message(STATUS "mannequin: GTK app target SKIPPED -- needs gtkmm-4.0 >= 4.10, libadwaita-1 >= 1.5, epoxy, glib-compile-resources.")
    message(STATUS "mannequin: the GTK-free core and its selftest still build and run.")
endif()
