// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Stand-in for the runtime's os/os_time.h, so the glasses plug-in's IMU
 *         backends (src/drv_glasses/imu/) compile unchanged into the
 *         navigation provider, which links no runtime library. Same clock.
 */

#pragma once

#include "../../src/nav_os.h"

static inline int64_t
os_monotonic_get_ns(void)
{
	return nav_now_ns();
}

static inline void
os_nanosleep(int64_t ns)
{
	nav_sleep_ns(ns);
}
