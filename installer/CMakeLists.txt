# Copyright 2026, The DisplayXR Project
# SPDX-License-Identifier: Apache-2.0
#
# NSIS installer for the XR-glasses plug-in (Windows): registers it so the
# runtime's registry discovery finds it.

if(NOT WIN32)
    return()
endif()

find_program(NSIS_EXECUTABLE makensis
    PATHS
        "$ENV{PROGRAMFILES}/NSIS"
        "$ENV{PROGRAMFILES\(X86\)}/NSIS"
        "C:/Program Files/NSIS"
        "C:/Program Files (x86)/NSIS"
)

if(NOT NSIS_EXECUTABLE)
    message(WARNING "NSIS not found — the 'installer' target will not be available. "
                    "Install NSIS (https://nsis.sourceforge.io) to build the plug-in installer.")
    return()
endif()

message(STATUS "Found NSIS: ${NSIS_EXECUTABLE}")

set(GLASSES_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(GLASSES_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(GLASSES_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(GLASSES_VERSION "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}.${PROJECT_VERSION_PATCH}")

# The DLL lands in <install-prefix>/bin/plugins/ (see src/drv_glasses install()).
set(GLASSES_BIN_DIR "${CMAKE_INSTALL_PREFIX}/bin")

# Optional code-signing command from the SIGN_CMD env var (empty = unsigned).
# No cert/secret lives in this repo — mirrors the runtime + Leia plug-in.
set(SIGN_CMD "$ENV{SIGN_CMD}" CACHE STRING "Code-signing command for installer/uninstaller (empty = unsigned)")

# ADR-054 N4b: the provenance allowlist row for the shipped DLL, hashed from the
# exact bytes in the install prefix right before makensis runs (see
# gen_allowlist_nsh.cmake). Like the runtime's installer target, this packs what
# `cmake --build ... --target install` last put in the prefix — build that first
# (scripts/build-windows.bat does).
set(GLASSES_ALLOWLIST_NSH "${CMAKE_CURRENT_BINARY_DIR}/Allowlist.nsh")
# makensis resolves `!include` against a native (backslash) path only.
file(TO_NATIVE_PATH "${GLASSES_ALLOWLIST_NSH}" GLASSES_ALLOWLIST_NSH_NATIVE)

add_custom_target(installer
    COMMAND "${CMAKE_COMMAND}"
        "-DBIN_DIR=${GLASSES_BIN_DIR}"
        "-DVERSION=${GLASSES_VERSION}"
        "-DOUT=${GLASSES_ALLOWLIST_NSH}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/gen_allowlist_nsh.cmake"
    COMMAND "${NSIS_EXECUTABLE}"
        "/DALLOWLIST_NSH=${GLASSES_ALLOWLIST_NSH_NATIVE}"
        "/DVERSION=${GLASSES_VERSION}"
        "/DVERSION_MAJOR=${GLASSES_VERSION_MAJOR}"
        "/DVERSION_MINOR=${GLASSES_VERSION_MINOR}"
        "/DVERSION_PATCH=${GLASSES_VERSION_PATCH}"
        "/DBUILD_NUM=${BUILD_NUM}"
        "/DBIN_DIR=${GLASSES_BIN_DIR}"
        "/DSOURCE_DIR=${CMAKE_SOURCE_DIR}"
        "/DOUTPUT_DIR=${CMAKE_INSTALL_PREFIX}"
        "/DSIGN_CMD=${SIGN_CMD}"
        "${CMAKE_CURRENT_SOURCE_DIR}/DisplayXRXRGlassesInstaller.nsi"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Building DisplayXR XR Glasses plug-in installer..."
    VERBATIM
)
add_dependencies(installer DisplayXR-XRGlasses)
