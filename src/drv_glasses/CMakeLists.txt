# Copyright 2026, The DisplayXR Project
# SPDX-License-Identifier: Apache-2.0
#
# The XR-glasses plug-in DLL / .so. Builds against the runtime tree added by the
# top-level CMakeLists (local checkout or FetchContent). Structure and link
# discipline follow displayxr-vendor-template's src/drv_example.

if(ANDROID)
    message(WARNING "drv_glasses: Android is Phase 5 — not built yet.")
    return()
endif()

# --- hidapi (USB detection now, IMU backends in Phase 2) ------------------
# Static, so the plug-in stays one self-contained binary.
include(FetchContent)
set(HIDAPI_WITH_LIBUSB OFF CACHE BOOL "" FORCE) # hidraw on Linux, native on Win/macOS
set(BUILD_SHARED_LIBS_SAVED ${BUILD_SHARED_LIBS})
set(BUILD_SHARED_LIBS OFF)
FetchContent_Declare(
    hidapi
    GIT_REPOSITORY https://github.com/libusb/hidapi.git
    GIT_TAG hidapi-0.14.0
)
# hidapi 0.14.0 declares cmake_minimum_required < 3.5, which CMake 4.x rejects;
# raise the policy floor for this subproject only.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
FetchContent_MakeAvailable(hidapi)
unset(CMAKE_POLICY_VERSION_MINIMUM)
set(BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS_SAVED})

# --- Sources -------------------------------------------------------------
set(GLASSES_SOURCES
    glasses_interface.h
    glasses_geometry.c
    glasses_geometry.h
    glasses_models.h
    glasses_pose.c
    glasses_pose.h
    glasses_settings.c
    glasses_usb.c
    glasses_device.c
    glasses_dp_common.c
    glasses_plugin.c
    imu/imu_backend.c
    imu/imu_backend.h
    imu/imu_xreal_air.c
    imu/imu_rokid.c
    imu/imu_xreal_one.c
    imu/glasses_libusb.c
    imu/glasses_libusb.h
)

if(XRT_HAVE_VULKAN)
    # GLSL -> SPIR-V headers with the runtime's spirv_shaders() (cmake/SPIR-V.cmake),
    # the same path sim_display uses. Emits shaders/<name>.h in the binary dir.
    spirv_shaders(GLASSES_SHADER_HEADERS
        SOURCES
        shaders/fullscreen.vert
        shaders/glasses_warp.frag
    )
    list(APPEND GLASSES_SOURCES glasses_dp_vk.c ${GLASSES_SHADER_HEADERS})
endif()
if(WIN32)
    list(APPEND GLASSES_SOURCES glasses_hlsl.h glasses_dp_d3d11.cpp glasses_dp_d3d12.cpp glasses_dp_gl.c glasses_debug_win.c)
endif()
if(APPLE)
    # Metal (+ GL via the system gl3.h). glasses_dp_metal.m is manual
    # retain/release, like the runtime's sim_display Metal DP: no -fobjc-arc.
    enable_language(OBJC)
    list(APPEND GLASSES_SOURCES glasses_dp_metal.m glasses_dp_gl.c)
endif()

add_library(DisplayXR-XRGlasses SHARED ${GLASSES_SOURCES})
target_include_directories(DisplayXR-XRGlasses PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(DisplayXR-XRGlasses PRIVATE GLASSES_HAVE_HIDAPI)
target_link_libraries(DisplayXR-XRGlasses PRIVATE hidapi::hidapi)
# dlopen() for the optional run-time libusb (empty on Windows).
target_link_libraries(DisplayXR-XRGlasses PRIVATE ${CMAKE_DL_LIBS})

# --- Link against the runtime ABI (same boundary as the template) --------
if(WIN32)
    target_compile_definitions(DisplayXR-XRGlasses PRIVATE XRT_USING_RUNTIME_DLL)
    target_link_libraries(DisplayXR-XRGlasses PRIVATE
        $<TARGET_LINKER_FILE:${RUNTIME_TARGET}>
        xrt-interfaces
        aux_util
        aux_os
        aux_math
        drv_includes
        d3d11 d3d12 d3dcompiler dxgi
        ws2_32 # XREAL One IMU over the USB network link
        # OpenGL DP: GLAD (loaded per module, see glasses_dp_gl.c) + opengl32.
        aux_ogl opengl32
    )
    add_dependencies(DisplayXR-XRGlasses ${RUNTIME_TARGET})
    # Linker map + PDB so DEBUG_CRASH offsets resolve to functions.
    target_link_options(DisplayXR-XRGlasses PRIVATE /MAP /DEBUG)
else()
    target_link_libraries(DisplayXR-XRGlasses PRIVATE
        xrt-interfaces
        aux_util
        aux_os
        aux_math
        drv_includes
    )
endif()
if(APPLE)
    target_link_libraries(DisplayXR-XRGlasses PRIVATE "-framework Metal" "-framework Foundation" "-framework OpenGL")
endif()

if(XRT_HAVE_VULKAN)
    target_link_libraries(DisplayXR-XRGlasses PRIVATE aux_vk)
    target_include_directories(DisplayXR-XRGlasses PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
endif()

# --- One-symbol export discipline ---------------------------------------
set_target_properties(DisplayXR-XRGlasses PROPERTIES
    OUTPUT_NAME "DisplayXR-XRGlasses"
    PREFIX ""
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
)

# Unresolved symbols are link errors, not dlopen surprises (see the template).
if(UNIX AND NOT APPLE)
    target_link_options(DisplayXR-XRGlasses PRIVATE "LINKER:--no-undefined")
endif()

install(
    TARGETS DisplayXR-XRGlasses
    RUNTIME DESTINATION bin/plugins
    LIBRARY DESTINATION bin/plugins
)
