# Copyright 2026, The DisplayXR Project
# SPDX-License-Identifier: Apache-2.0
#
# Dependency-free unit tests: no runtime, no GPU, no hidapi.

add_executable(test_geometry
    test_geometry.c
    ${PROJECT_SOURCE_DIR}/src/drv_glasses/glasses_geometry.c
)
target_include_directories(test_geometry PRIVATE ${PROJECT_SOURCE_DIR}/src/drv_glasses)
if(NOT MSVC)
    target_link_libraries(test_geometry PRIVATE m)
endif()
add_test(NAME test_geometry COMMAND test_geometry)
