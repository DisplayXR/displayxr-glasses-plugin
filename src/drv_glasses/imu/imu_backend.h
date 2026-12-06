// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  IMU backend interface: one implementation per glasses protocol.
 *
 * A backend owns its transport (HID, vendor SDK, ...) and produces samples on
 * the pose thread's demand. A backend either delivers raw accel+gyro (fused by
 * glasses_pose.c with the runtime's m_imu_3dof filter) or a ready orientation
 * (glasses that fuse on-device, and the sim backend).
 */

#pragma once

#include "../glasses_geometry.h"
#include "../glasses_models.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct glasses_imu_sample
{
	int64_t timestamp_ns; //!< os_monotonic_get_ns() clock.
	bool has_raw;         //!< accel/gyro valid → fuse.
	bool has_orientation; //!< orientation valid → use as-is.
	float accel[3];       //!< m/s², glasses body frame (X right, Y up, Z back).
	float gyro[3];        //!< rad/s, glasses body frame.
	struct glasses_quat orientation; //!< Body → world, Y up, -Z forward.
};

struct glasses_imu_backend
{
	const char *name;

	/*!
	 * Block until the next sample or @p timeout_ms. Returns 1 for a sample, 0
	 * for a timeout, -1 when the device is gone (the pose thread then drops
	 * to head-locked and retries opening later).
	 */
	int (*read)(struct glasses_imu_backend *b, struct glasses_imu_sample *out, int timeout_ms);

	void (*destroy)(struct glasses_imu_backend *b);
};

//! Open the backend for @p kind. NULL when unavailable (device absent, not ported, ...).
struct glasses_imu_backend *
glasses_imu_open(enum glasses_imu_kind kind);

struct glasses_imu_backend *
glasses_imu_sim_create(void);

struct glasses_imu_backend *
glasses_imu_xreal_air_create(void);

struct glasses_imu_backend *
glasses_imu_rokid_create(void);

struct glasses_imu_backend *
glasses_imu_xreal_one_create(void);

/*!
 * Ask the glasses to switch to 3D side-by-side (3840x1080) or back to 2D
 * (1920x1080). Any thread; applied by the IMU thread, which owns the control
 * channel. No-op for glasses without one.
 */
void
glasses_imu_request_sbs(bool sbs);

//! Glasses' reported mode: 1 = SBS, 0 = 2D, -1 = unknown / no control channel.
int
glasses_imu_get_sbs_state(void);

/*
 * For backends (IMU thread only).
 */

//! Pending request, consumed: 1 = SBS, 0 = 2D, -1 = none.
int
glasses_imu_take_sbs_request(void);

//! Report the glasses' actual mode: 1 = SBS, 0 = 2D, -1 = unknown.
void
glasses_imu_set_sbs_state(int state);

#ifdef __cplusplus
}
#endif
