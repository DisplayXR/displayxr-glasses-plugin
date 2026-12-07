// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Head-orientation fusion for the navigation provider (see nav.h).
 *
 * A port of the Mahony filter in displayxr-xreal-live/bridge/xreal_bridge.py,
 * with the same constants. The XREAL One's in-frame magnetometer is unset, so
 * yaw is gyro-only and the bias handling is what keeps it from drifting.
 */

#include "nav.h"

#include <math.h>
#include <string.h>

#define NAV_KP 1.2              // proportional gain toward gravity
#define NAV_CALIB_SAMPLES 600   // ~0.6 s at 1 kHz
#define NAV_CALIB_MAX_SPREAD 0.05
#define NAV_STILL_GYRO 0.03     // rad/s
#define NAV_STILL_NS 1500000000LL
#define NAV_BIAS_RATE 0.002

static void
qmul(const double a[4], const double b[4], double out[4])
{
	double r[4] = {
	    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
	    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
	    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
	    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
	};
	memcpy(out, r, sizeof(r));
}

static void
qnorm(double q[4])
{
	double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	if (n <= 0.0) {
		q[0] = 1.0, q[1] = q[2] = q[3] = 0.0;
		return;
	}
	for (int i = 0; i < 4; i++) {
		q[i] /= n;
	}
}

//! Rotate v by q.
static void
qrot(const double q[4], const double v[3], double out[3])
{
	double p[4] = {0.0, v[0], v[1], v[2]};
	double qc[4] = {q[0], -q[1], -q[2], -q[3]};
	double t[4], r[4];
	qmul(q, p, t);
	qmul(t, qc, r);
	out[0] = r[1], out[1] = r[2], out[2] = r[3];
}

//! Shortest rotation taking unit u to unit v.
static void
q_from_two(const double u[3], const double v[3], double out[4])
{
	double d = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
	if (d < -0.999999) {
		if (fabs(u[0]) < 0.9) {
			out[0] = 0.0, out[1] = 1.0, out[2] = 0.0, out[3] = 0.0;
		} else {
			out[0] = 0.0, out[1] = 0.0, out[2] = 1.0, out[3] = 0.0;
		}
		return;
	}
	out[0] = 1.0 + d;
	out[1] = u[1] * v[2] - u[2] * v[1];
	out[2] = u[2] * v[0] - u[0] * v[2];
	out[3] = u[0] * v[1] - u[1] * v[0];
	qnorm(out);
}

void
nav_fusion_reset(struct nav_fusion *f)
{
	memset(f, 0, sizeof(*f));
	f->q[0] = 1.0;
	for (int i = 0; i < 3; i++) {
		f->calib_gmin[i] = 1e9;
		f->calib_gmax[i] = -1e9;
	}
}

void
nav_fusion_update(struct nav_fusion *f, int64_t t_ns, const float gyro[3], const float accel[3])
{
	const double g_raw[3] = {gyro[0], gyro[1], gyro[2]};
	const double a[3] = {accel[0], accel[1], accel[2]};

	if (!f->ready) {
		for (int i = 0; i < 3; i++) {
			f->calib_g[i] += g_raw[i];
			f->calib_a[i] += a[i];
			if (g_raw[i] < f->calib_gmin[i]) f->calib_gmin[i] = g_raw[i];
			if (g_raw[i] > f->calib_gmax[i]) f->calib_gmax[i] = g_raw[i];
		}
		if (++f->calib_n < NAV_CALIB_SAMPLES) {
			return;
		}
		double spread = 0.0;
		double mean[3], am[3];
		for (int i = 0; i < 3; i++) {
			mean[i] = f->calib_g[i] / f->calib_n;
			am[i] = f->calib_a[i] / f->calib_n;
			double s = fmax(f->calib_gmax[i] - mean[i], mean[i] - f->calib_gmin[i]);
			spread = fmax(spread, s);
		}
		if (spread < NAV_CALIB_MAX_SPREAD) { // still enough to trust as the bias
			memcpy(f->bias, mean, sizeof(mean));
		}
		// Start level: world up (0, 1, 0) == the measured up.
		double n = sqrt(am[0] * am[0] + am[1] * am[1] + am[2] * am[2]);
		if (n <= 0.0) {
			n = 1.0;
		}
		const double up_head[3] = {am[0] / n, am[1] / n, am[2] / n};
		const double up_world[3] = {0.0, 1.0, 0.0};
		q_from_two(up_head, up_world, f->q);
		f->ready = true;
		f->last_ns = t_ns;
		return;
	}

	double dt = (double)(t_ns - f->last_ns) * 1e-9;
	f->last_ns = t_ns;
	if (!(dt > 0.0 && dt < 0.05)) {
		return;
	}

	double g[3] = {g_raw[0] - f->bias[0], g_raw[1] - f->bias[1], g_raw[2] - f->bias[2]};
	const double omega_head[3] = {g[0], g[1], g[2]};

	double an = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	if (an > 7.0 && an < 12.5) { // trust the accelerometer only near 1 g
		double ax = a[0] / an, ay = a[1] / an, az = a[2] / an;
		// World up in the head frame.
		const double qc[4] = {f->q[0], -f->q[1], -f->q[2], -f->q[3]};
		const double up[3] = {0.0, 1.0, 0.0};
		double u[3];
		qrot(qc, up, u);
		double ex = ay * u[2] - az * u[1];
		double ey = az * u[0] - ax * u[2];
		double ez = ax * u[1] - ay * u[0];
		g[0] += NAV_KP * ex;
		g[1] += NAV_KP * ey;
		g[2] += NAV_KP * ez;
	}

	// Slow bias learning while still.
	double gm = sqrt(g_raw[0] * g_raw[0] + g_raw[1] * g_raw[1] + g_raw[2] * g_raw[2]);
	if (gm < NAV_STILL_GYRO && an > 9.3 && an < 10.3) {
		if (f->still_since_ns == 0) {
			f->still_since_ns = t_ns;
		}
		if (t_ns - f->still_since_ns > NAV_STILL_NS) {
			for (int i = 0; i < 3; i++) {
				f->bias[i] += (g_raw[i] - f->bias[i]) * NAV_BIAS_RATE;
			}
		}
	} else {
		f->still_since_ns = 0;
	}

	const double h = 0.5 * dt;
	const double dq[4] = {1.0, g[0] * h, g[1] * h, g[2] * h};
	qmul(f->q, dq, f->q);
	qnorm(f->q);

	qrot(f->q, omega_head, f->omega_world);
}
