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
	GLASSES_IMU_ROKID = 2,     //!< Rokid Air / Max (interrupt endpoint 0x82 on interface 2).
	GLASSES_IMU_XREAL_ONE = 3, //!< XREAL One / One Pro: IMU over the USB NCM network link (TCP 52998).
	GLASSES_IMU_SIM = 99,     //!< Scripted yaw sweep, for testing without hardware.
};

struct glasses_model
{
	const char *id;          //!< kebab-case, used in logs and the MODEL setting.
	const char *name;        //!< Human-readable.
	uint16_t usb_vid;        //!< 0 = not identifiable over USB.
	uint16_t usb_pid;
	const char *usb_product; //!< Substring of the USB product string, or NULL (for models sharing a PID).
	float diagonal_fov_deg;  //!< Optical diagonal FOV of one eye's image.
	float virtual_distance_m; //!< Stated virtual-image distance.
	uint32_t panel_width;    //!< Per-eye panel pixels.
	uint32_t panel_height;
	enum glasses_imu_kind imu;
};

// clang-format off
/*!
 * USB ids match upstream Monado's xreal_air and rokid drivers (BSL-1.0), which
 * are also the protocol references for the XREAL and Rokid IMU backends.
 * Models with usb_vid = 0 are recognised by monitor signature / settings only
 * and run head-locked until an IMU backend lands (Phase 4).
 */
static const struct glasses_model glasses_models[] = {
	// id                  name                     vid     pid     product  fov    dist  panel        imu
	{"xreal-air",          "XREAL Air",             0x3318, 0x0424, NULL,    46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2",        "XREAL Air 2",           0x3318, 0x0428, NULL,    46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2-pro",    "XREAL Air 2 Pro",       0x3318, 0x0432, NULL,    46.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	{"xreal-air-2-ultra",  "XREAL Air 2 Ultra",     0x3318, 0x0426, NULL,    52.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_AIR},
	// XREAL One: PID read off a real unit (2026-12-06). It also exposes HID
	// interfaces, which is how it is detected; the IMU itself is on the network
	// link. One Pro: PID unconfirmed - set MODEL=xreal-one to use this backend.
	{"xreal-one",          "XREAL One",             0x3318, 0x0438, NULL,    50.0f, 4.0f, 1920, 1080, GLASSES_IMU_XREAL_ONE},
	// Rokid: one PID for Air and Max, told apart by the USB product string
	// (upstream Monado rokid driver / ar-drivers). FOV = the vendor's stated
	// diagonal; the virtual distance is not verified - tune VIRTUAL_DISTANCE_M.
	// The Max entry must precede the Air entry: first match wins.
	{"rokid-max",          "Rokid Max",             0x04d2, 0x162f, "Max",   50.0f, 4.0f, 1920, 1080, GLASSES_IMU_ROKID},
	{"rokid-air",          "Rokid Air",             0x04d2, 0x162f, NULL,    43.0f, 4.0f, 1920, 1080, GLASSES_IMU_ROKID},
	// Generic fallback: any glasses that accept 3840x1080 SBS. Head-locked.
	{"generic-sbs",        "Generic SBS glasses",   0,      0,      NULL,    46.0f, 4.0f, 1920, 1080, GLASSES_IMU_NONE},
};
// clang-format on

#define GLASSES_MODEL_COUNT (sizeof(glasses_models) / sizeof(glasses_models[0]))
#define GLASSES_MODEL_GENERIC_INDEX (GLASSES_MODEL_COUNT - 1)

#ifdef __cplusplus
}
#endif
