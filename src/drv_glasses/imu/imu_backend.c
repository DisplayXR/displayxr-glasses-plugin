// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  IMU backend dispatch + the scripted "sim" backend.
 */

#include "imu_backend.h"

#include "os/os_time.h"

#include <math.h>
#include <stdlib.h>


/*
 *
 * Sim backend: a slow ±25° yaw sweep with a little pitch, at 500 Hz. Lets the
 * world-locked warp be exercised on any monitor with no glasses attached
 * (IMU_BACKEND=sim).
 *
 */

struct imu_sim
{
	struct glasses_imu_backend base;
	int64_t start_ns;
	int64_t next_ns;
};

static int
imu_sim_read(struct glasses_imu_backend *b, struct glasses_imu_sample *out, int timeout_ms)
{
	(void)timeout_ms;
	struct imu_sim *s = (struct imu_sim *)b;
	const int64_t period_ns = 2 * 1000 * 1000; // 500 Hz

	int64_t now = os_monotonic_get_ns();
	if (now < s->next_ns) {
		os_nanosleep(s->next_ns - now);
		now = s->next_ns;
	}
	s->next_ns = now + period_ns;

	double t = (double)(now - s->start_ns) * 1e-9;
	float yaw = (float)(0.436 * sin(t * 0.6));   // ±25°, ~10 s period
	float pitch = (float)(0.10 * sin(t * 0.37)); // ±6°
	struct glasses_quat qy = glasses_quat_from_axis_angle(0, 1, 0, yaw);
	struct glasses_quat qp = glasses_quat_from_axis_angle(1, 0, 0, pitch);

	out->timestamp_ns = now;
	out->has_raw = false;
	out->has_orientation = true;
	out->orientation = glasses_quat_mul(&qy, &qp);
	return 1;
}

static void
imu_sim_destroy(struct glasses_imu_backend *b)
{
	free(b);
}

struct glasses_imu_backend *
glasses_imu_sim_create(void)
{
	struct imu_sim *s = calloc(1, sizeof(*s));
	if (s == NULL) {
		return NULL;
	}
	s->base.name = "sim";
	s->base.read = imu_sim_read;
	s->base.destroy = imu_sim_destroy;
	s->start_ns = os_monotonic_get_ns();
	s->next_ns = s->start_ns;
	return &s->base;
}


/*
 *
 * Display-mode requests: written by the DP (any thread), consumed by the IMU
 * thread, which owns the glasses' control channel. Single word each, so plain
 * volatile is enough: the latest request wins.
 *
 */

static volatile int g_sbs_request = -1; // -1 none, 0 2D, 1 SBS
static volatile int g_sbs_state = -1;   // -1 unknown, 0 2D, 1 SBS

void
glasses_imu_request_sbs(bool sbs)
{
	g_sbs_request = sbs ? 1 : 0;
}

int
glasses_imu_get_sbs_state(void)
{
	return g_sbs_state;
}

int
glasses_imu_take_sbs_request(void)
{
	int r = g_sbs_request;
	g_sbs_request = -1;
	return r;
}

void
glasses_imu_set_sbs_state(int state)
{
	g_sbs_state = state;
}


/*
 *
 * Dispatch.
 *
 */

struct glasses_imu_backend *
glasses_imu_open(enum glasses_imu_kind kind)
{
	switch (kind) {
	case GLASSES_IMU_SIM: return glasses_imu_sim_create();
	case GLASSES_IMU_XREAL_AIR: return glasses_imu_xreal_air_create();
	case GLASSES_IMU_ROKID: return glasses_imu_rokid_create();
	case GLASSES_IMU_XREAL_ONE: return glasses_imu_xreal_one_create();
	case GLASSES_IMU_NONE:
	default: return NULL;
	}
}
