// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Head-orientation source for the glasses: IMU thread → 3DoF fusion →
 *         predicted, recentred orientation. Process singleton shared by the
 *         device and every per-API DP.
 */

#pragma once

#include "glasses_geometry.h"
#include "glasses_models.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum glasses_lock_mode
{
	GLASSES_LOCK_HEAD = 0,  //!< Screen fixed in front of the eyes.
	GLASSES_LOCK_WORLD = 1, //!< Screen pinned in space by the IMU.
};

//! Start the pose source (idempotent; refcounted). @p imu NONE → head-locked only.
void
glasses_pose_start(enum glasses_imu_kind imu, enum glasses_lock_mode mode);

//! Drop one reference; the IMU thread stops with the last one.
void
glasses_pose_stop(void);

//! Change the lock mode at run time (recentres when entering world mode).
void
glasses_pose_set_mode(enum glasses_lock_mode mode);

enum glasses_lock_mode
glasses_pose_get_mode(void);

//! Make the current head heading "straight ahead" (yaw only; gravity stays level).
void
glasses_pose_recenter(void);

/*!
 * Head orientation (screen space) predicted to @p target_ns. Identity when
 * head-locked or when no IMU sample is available. Returns true when the value
 * comes from live IMU data.
 */
bool
glasses_pose_get(int64_t target_ns, struct glasses_quat *out);

#ifdef __cplusplus
}
#endif
