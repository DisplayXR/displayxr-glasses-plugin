# Copyright 2026, The DisplayXR Project
# SPDX-License-Identifier: Apache-2.0
#
# XR-glasses NAVIGATION provider: DisplayXR-XRGlassesNav.dll / .so.
#
# An input provider (not a display plug-in) that publishes the glasses
# wearer's head orientation as the runtime's rig (navigation) pose, so an SR
# panel's camera follows the wearer in every hosted app: a spectator view.
# It reuses the display plug-in's IMU backends (../src/drv_glasses/imu/) as
# they are, and, like displayxr-input-template, builds against the runtime's
# public C headers only: no runtime build, no aux libraries, no import lib.
#
#   cmake -S nav-provider -B build-nav -G Ninja -DCMAKE_BUILD_TYPE=Release
#   cmake --build build-nav && ctest --test-dir build-nav

cmake_minimum_required(VERSION 3.22)

project(
    DisplayXR-XRGlassesNav
    VERSION 0.1.0
    LANGUAGES C
    DESCRIPTION "DisplayXR navigation (rig) input provider for XR glasses"
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

option(GLASSES_NAV_BUILD_TESTS "Build the headless tests (ctest)" ON)

# --------------------------------------------------------------------------
# Runtime headers. The navigation role (XRT_DEVICE_TYPE_NAVIGATION and the
# NAVIGATION_POSE / NAVIGATION_RECENTER inputs) is in every release we target;
# v2.75.0 is the first with net_input NAV (runtime PR #2971), the same
# navigation semantics this provider follows. `struct xrt_device` is not
# covered by the input ABI version: rebuild against the release you ship on.
# Keep this a plain literal.
# --------------------------------------------------------------------------
set(DXR_RUNTIME_GIT_TAG "v2.75.0" CACHE STRING
    "displayxr-runtime tag whose public headers this provider builds against.")
set(DXR_RUNTIME_SOURCE_DIR "" CACHE PATH
    "Optional local displayxr-runtime checkout (or extracted src/xrt/include tree) to use instead of downloading.")

if(DXR_RUNTIME_SOURCE_DIR)
    get_filename_component(_dxr_rt "${DXR_RUNTIME_SOURCE_DIR}" ABSOLUTE)
    message(STATUS "Using runtime headers from: ${_dxr_rt}")
else()
    include(FetchContent)
    message(STATUS "Fetching displayxr-runtime headers @ ${DXR_RUNTIME_GIT_TAG}")
    FetchContent_Declare(
        displayxr_runtime_headers
        URL "https://github.com/DisplayXR/displayxr-runtime/archive/refs/tags/${DXR_RUNTIME_GIT_TAG}.tar.gz"
        SOURCE_SUBDIR "_headers_only_no_cmake_"
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(displayxr_runtime_headers)
    set(_dxr_rt "${displayxr_runtime_headers_SOURCE_DIR}")
endif()

set(DXR_RUNTIME_INCLUDE_DIR "${_dxr_rt}/src/xrt/include")
if(NOT EXISTS "${DXR_RUNTIME_INCLUDE_DIR}/xrt/xrt_input_plugin.h")
    message(FATAL_ERROR "No xrt/xrt_input_plugin.h under ${DXR_RUNTIME_INCLUDE_DIR}")
endif()
file(STRINGS "${DXR_RUNTIME_INCLUDE_DIR}/xrt/xrt_defines.h" _dxr_has_nav REGEX "XRT_INPUT_GENERIC_NAVIGATION_RECENTER")
if(NOT _dxr_has_nav)
    message(FATAL_ERROR "The runtime headers at ${DXR_RUNTIME_INCLUDE_DIR} predate the navigation role.")
endif()

set(GLASSES_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../src/drv_glasses")

add_library(DisplayXR-XRGlassesNav SHARED
    src/nav.h
    src/nav_os.h
    src/nav_device.c
    src/nav_fusion.c
    src/nav_imu_stubs.c
    src/nav_plugin.c
    src/nav_transport.c
    # Reused from the display plug-in, unchanged.
    ${GLASSES_SRC}/glasses_geometry.c
    ${GLASSES_SRC}/imu/imu_backend.c
    ${GLASSES_SRC}/imu/imu_xreal_one.c
)
# shim/ first: it stands in for the runtime's aux os_time.h / u_logging.h,
# which the reused backends include.
target_include_directories(DisplayXR-XRGlassesNav PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/shim"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${DXR_RUNTIME_INCLUDE_DIR}"
)
target_compile_definitions(DisplayXR-XRGlassesNav PRIVATE NAV_VERSION="${PROJECT_VERSION}")
if(MSVC)
    target_compile_definitions(DisplayXR-XRGlassesNav PRIVATE _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES)
    target_compile_options(DisplayXR-XRGlassesNav PRIVATE /W3)
else()
    target_compile_options(DisplayXR-XRGlassesNav PRIVATE -Wall -Wextra)
endif()
if(WIN32)
    target_link_libraries(DisplayXR-XRGlassesNav PRIVATE ws2_32)
else()
    find_package(Threads REQUIRED)
    target_link_libraries(DisplayXR-XRGlassesNav PRIVATE Threads::Threads m)
endif()

# One exported symbol: xrtInputPluginNegotiate.
set_target_properties(DisplayXR-XRGlassesNav PROPERTIES
    OUTPUT_NAME "DisplayXR-XRGlassesNav"
    PREFIX ""
    C_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
)
if(APPLE)
    target_link_options(DisplayXR-XRGlassesNav PRIVATE "LINKER:-exported_symbol,_xrtInputPluginNegotiate")
elseif(UNIX)
    target_link_options(DisplayXR-XRGlassesNav PRIVATE
        "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/src/exports.version"
        "LINKER:--no-undefined")
endif()

install(TARGETS DisplayXR-XRGlassesNav
    RUNTIME DESTINATION bin/plugins
    LIBRARY DESTINATION lib/displayxr/plugins)

if(GLASSES_NAV_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
