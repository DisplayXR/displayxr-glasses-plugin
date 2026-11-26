// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Known XR-glasses models: optics, USB identity, IMU backend.
 *
 * Data-only, like the Leia plug-in's leia_edid_table.h. Optical values are
 * nominal figures from vendor spec sheets (diagonal FOV, stated virtual-image
 * distance) and are the *defaults* — every one is overridable by a setting.
 *
 * MONITOR IDENTIFICATION: glasses' EDID manufacturer/product codes are not in
 * this table yet. They must be read off real units (Phase 0c spike) rather than
 * guessed. Until then a glasses monitor is recognised by
 * (a) its USB device being present AND (b) a monitor whose current mode has a
 * glasses resolution signature (see glasses_plugin.c), or explicitly via the
 * `MONITOR_EDID` setting ("MRG:1234"-style, PNP id + product code).
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum glasses_imu_kind
{
	GLASSES_IMU_NONE = 0,     //!< No IMU support yet → head-locked only.
	GLASSES_IMU_XREAL_AIR = 1, //!< XREAL Air / Air 2 / Air 2 Pro / Air 2 Ultra HID protocol.
	GLASSES_IMU_SIM = 99,     //!< Scripted yaw sweep, for testing without hardware.
};

struct glasses_model
{
	const char *id;          //!< kebab-case, used in logs and the MODEL setting.
	const char *name;        //!< Human-readable.
	uint16_t usb_vid;        //!< 0 = not identifiable over USB.
	uint16_t usb_pid;
	float diagonal_fov_deg;  //!< Optical diagonal FOV of one eye's image.
	float virtual_distance_m; //!< Stated virtual-image distance.
	uint32_t panel_width;    //!< Per-eye panel pixels.
	uint32_t panel_height;
	enum glasses_imu_kind imu;
};

// clang-format off
/*!
 * USB ids for the XREAL Air family match upstream Monado's xreal_air driver
 * (BSL-1.0), which is also the protocol reference for GLASSES_IMU_XREAL_AIR.
 * Models with usb_vid = 0 are recognised by monitor signature / settings only
 * and run head-locked until an IMU backend lands (Phase 4).
 */
static const struct glasses_model glasses_models[] = {
	// id                  name                     vid     pid     fov    dist  panel        imu
	{"xreal-air",          "XREAL Air",             0x3318, 0x0424, 46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2",        "XREAL Air 2",           0x3318, 0x0428, 46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2-pro",    "XREAL Air 2 Pro",       0x3318, 0x0432, 46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2-ultra",  "XREAL Air 2 Ultra",     0x3318, 0x0426, 52.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	// Generic fallback: any glasses that accept 3840x1080 SBS. Head-locked.
	{"generic-sbs",        "Generic SBS glasses",   0,      0,      46.0f, 4.0f, 1920, 1080, GLASSES_IMU_NONE},
};
// clang-format on

#define GLASSES_MODEL_COUNT (sizeof(glasses_models) / sizeof(glasses_models[0]))
#define GLASSES_MODEL_GENERIC_INDEX (GLASSES_MODEL_COUNT - 1)

#ifdef __cplusplus
}
#endif
