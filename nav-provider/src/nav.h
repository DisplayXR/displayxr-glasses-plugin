// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  XR-glasses navigation provider: internal interfaces.
 *
 * The provider publishes ONE device, of type XRT_DEVICE_TYPE_NAVIGATION: the
 * glasses wearer's head orientation as the runtime's rig pose N(t), so the SR
 * panel's camera follows the wearer in every hosted app (a spectator view).
 * Contract: runtime docs/specs/runtime/input-provider-discovery.md §4b.
 */

#pragma once

#include "xrt/xrt_component_settings.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_input_plugin.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_ID "glasses-nav"

#ifndef NAV_VERSION
#define NAV_VERSION "0.0.0"
#endif


/*
 *
 * Fusion (nav_fusion.c): gyro + accelerometer -> head orientation, frame F
 * (+Y up, -Z forward, gravity-aligned). Mahony filter: tilt corrected toward
 * gravity, yaw gyro-only; gyro bias measured while still at start and
 * re-learned slowly whenever still. A C port of displayxr-xreal-live's bridge,
 * whose axes a wearer verified.
 *
 */

struct nav_fusion
{
	double q[4]; //!< w, x, y, z: head -> world (F)
	double bias[3];
	double calib_g[3], calib_a[3], calib_gmin[3], calib_gmax[3];
	int calib_n;
	bool ready;
	int64_t last_ns;
	int64_t still_since_ns;
	double omega_world[3]; //!< bias-corrected angular velocity, F, rad/s
};

void
nav_fusion_reset(struct nav_fusion *f);

//! @p gyro rad/s and @p accel m/s^2 in the head frame (X right, Y up, Z back).
void
nav_fusion_update(struct nav_fusion *f, int64_t t_ns, const float gyro[3], const float accel[3]);


/*
 *
 * Transport (nav_transport.c): a process-scoped thread that opens the glasses,
 * fuses, and keeps one latched publication.
 *
 */

enum nav_source
{
	NAV_SOURCE_XREAL_ONE,
	NAV_SOURCE_SIM,
};

enum nav_rotation
{
	NAV_ROTATION_FULL, //!< yaw, pitch and roll
	NAV_ROTATION_YAW,  //!< yaw only: the panel's horizon stays level
};

//! One latched publication: everything a pose query or update_inputs needs.
struct nav_snapshot
{
	bool have;            //!< at least one orientation since the glasses connected
	int64_t ts_ns;        //!< sample time of @ref q
	float q[4];           //!< x, y, z, w: head -> F
	float omega[3];       //!< angular velocity in F, rad/s
	int64_t recenter_ns;  //!< time of the most recent recenter, 0 = never
	bool connected;       //!< the glasses' stream is open
};

void
nav_transport_start(enum nav_source source, enum nav_rotation rotation);

void
nav_transport_snapshot(struct nav_snapshot *out);

enum xrt_input_provider_presence
nav_transport_presence(void);


/*
 *
 * Device (nav_device.c) and settings (nav_plugin.c).
 *
 */

struct xrt_device *
nav_device_create(void);

uint32_t
nav_describe_settings(const struct xrt_component_setting_desc **out_descs);

#ifdef __cplusplus
}
#endif
