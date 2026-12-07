# Copyright 2026, The DisplayXR Project
# SPDX-License-Identifier: Apache-2.0

# Fusion against synthetic IMU data (no device).
add_executable(test_nav_fusion test_nav_fusion.c ../src/nav_fusion.c)
target_include_directories(test_nav_fusion PRIVATE ../src "${DXR_RUNTIME_INCLUDE_DIR}")
if(MSVC)
    target_compile_definitions(test_nav_fusion PRIVATE _USE_MATH_DEFINES)
endif()
if(UNIX)
    target_link_libraries(test_nav_fusion PRIVATE m)
endif()
add_test(NAME nav_fusion COMMAND test_nav_fusion)

# Load the provider the way the runtime's loader does, against a fake host.
add_executable(smoke_nav smoke_nav.c)
target_include_directories(smoke_nav PRIVATE "${DXR_RUNTIME_INCLUDE_DIR}")
if(MSVC)
    target_compile_definitions(smoke_nav PRIVATE _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES)
endif()
if(UNIX)
    target_link_libraries(smoke_nav PRIVATE ${CMAKE_DL_LIBS} m)
endif()
add_dependencies(smoke_nav DisplayXR-XRGlassesNav)
set(_bin "$<TARGET_FILE:DisplayXR-XRGlassesNav>")
add_test(NAME smoke_sim_full COMMAND smoke_nav "${_bin}" sim full)
add_test(NAME smoke_sim_yaw COMMAND smoke_nav "${_bin}" sim yaw)
# No glasses: ABSENT and an invalid pose. With an XREAL One plugged in this
# test checks a live pose instead.
add_test(NAME smoke_xreal_one COMMAND smoke_nav "${_bin}" xreal-one full)
