// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  XREAL Air family IMU backend — NOT YET PORTED (Phase 2).
 *
 * PORTING NOTES. The protocol reference is upstream Monado's
 * `src/xrt/drivers/xreal_air/` (BSL-1.0, removed from the DisplayXR fork),
 * which covers:
 *  - the IMU HID interface of VID 0x3318 (PIDs in glasses_models.h),
 *  - the command that starts the IMU stream, and the packet layout
 *    (timestamp, gyro, accel, magnetometer, with per-unit calibration read
 *    from the device's JSON config blob),
 *  - the MCU interface command that sets the display mode (2D 1920x1080 ↔
 *    SBS 3840x1080), which glasses_device's request_display_mode will use.
 *
 * Port it over hidapi (FetchContent'd; works on Windows/Linux/macOS, and on
 * Android through libusb with the UsbManager fd). Emit has_raw samples in the
 * body frame documented in imu_backend.h; glasses_pose.c fuses them.
 *
 * Do not reconstruct the byte layout from memory — copy it from the upstream
 * source and keep its attribution, then validate against a real unit with
 * recorded packets checked into tests/data/.
 */

#include "imu_backend.h"

#include "util/u_logging.h"

#include <stddef.h>

struct glasses_imu_backend *
glasses_imu_xreal_air_create(void)
{
	U_LOG_W("glasses: XREAL Air IMU backend not ported yet — running head-locked (see imu_xreal_air.c)");
	return NULL;
}
