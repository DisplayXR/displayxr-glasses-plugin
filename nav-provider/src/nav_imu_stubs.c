// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  The HID backends (XREAL Air, Rokid) need hidapi and are not built into
 *         the navigation provider yet; imu_backend.c's dispatch still names
 *         them, so they resolve to "unavailable" here.
 */

#include "../../src/drv_glasses/imu/imu_backend.h"

#include <stddef.h>

struct glasses_imu_backend *
glasses_imu_xreal_air_create(void)
{
	return NULL;
}

struct glasses_imu_backend *
glasses_imu_rokid_create(void)
{
	return NULL;
}
