// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  The navigation provider's fusion against synthetic 1 kHz IMU data:
 *         start-up bias, level start, yaw integration, tilt correction.
 */

#include "nav.h"

#include <math.h>
#include <stdio.h>

static int g_fail = 0;
#define CHECK(c, ...)                                                                                                  \
	do {                                                                                                           \
		if (!(c)) {                                                                                            \
			fprintf(stderr, "FAIL %s:%d: %s  ", __FILE__, __LINE__, #c);                                   \
			fprintf(stderr, __VA_ARGS__);                                                                  \
			fprintf(stderr, "\n");                                                                         \
			g_fail++;                                                                                      \
		}                                                                                                      \
	} while (0)

//! Yaw (about +Y) of q = (w, x, y, z), right-handed: + turns -Z toward -X (left).
static double
yaw_of(const double q[4])
{
	double w = q[0], x = q[1], y = q[2], z = q[3];
	// forward = q * (0,0,-1)
	double fx = -(2 * (x * z + w * y));
	double fz = -(1 - 2 * (x * x + y * y));
	return atan2(-fx, -fz);
}

//! Pitch: + = looking up.
static double
pitch_of(const double q[4])
{
	double w = q[0], x = q[1], y = q[2], z = q[3];
	double fy = -(2 * (y * z - w * x));
	return asin(fy > 1 ? 1 : (fy < -1 ? -1 : fy));
}

int
main(void)
{
	const double G = 9.81;
	const float bias[3] = {0.010f, -0.020f, 0.015f};
	int64_t t = 1000000000LL;
	const int64_t dt = 1000000LL; // 1 kHz

	// 1. Still and level: bias measured, start level, yaw 0.
	struct nav_fusion f;
	nav_fusion_reset(&f);
	const float acc_level[3] = {0.0f, (float)G, 0.0f};
	for (int i = 0; i < 600; i++, t += dt) {
		nav_fusion_update(&f, t, bias, acc_level);
	}
	CHECK(f.ready, "not ready after 600 samples");
	for (int i = 0; i < 3; i++) {
		CHECK(fabs(f.bias[i] - bias[i]) < 1e-5, "bias[%d] %.5f", i, f.bias[i]);
	}
	CHECK(fabs(f.q[0] - 1.0) < 1e-6, "level start q.w %.6f", f.q[0]);

	// 2. Hold still 2 s: no drift (the bias is removed).
	for (int i = 0; i < 2000; i++, t += dt) {
		nav_fusion_update(&f, t, bias, acc_level);
	}
	CHECK(fabs(yaw_of(f.q)) < 0.002, "drift while still: yaw %.4f rad", yaw_of(f.q));

	// 3. Turn left at 1 rad/s for 1 s: yaw +1 rad, omega (0, 1, 0) in F.
	for (int i = 0; i < 1000; i++, t += dt) {
		const float g[3] = {bias[0], 1.0f + bias[1], bias[2]};
		nav_fusion_update(&f, t, g, acc_level);
	}
	CHECK(fabs(yaw_of(f.q) - 1.0) < 0.01, "yaw after 1 s at 1 rad/s: %.4f", yaw_of(f.q));
	CHECK(fabs(f.omega_world[1] - 1.0) < 1e-3 && fabs(f.omega_world[0]) < 1e-3 && fabs(f.omega_world[2]) < 1e-3,
	      "omega_world (%.3f %.3f %.3f)", f.omega_world[0], f.omega_world[1], f.omega_world[2]);

	// 4. Start tilted 20 deg nose-up: gravity in the head frame has a -Z
	//    component (up tilts toward the back). Start pitch = +20 deg.
	nav_fusion_reset(&f);
	const double p = 20.0 * M_PI / 180.0;
	const float acc_up[3] = {0.0f, (float)(G * cos(p)), (float)(-G * sin(p))};
	for (int i = 0; i < 600; i++, t += dt) {
		nav_fusion_update(&f, t, bias, acc_up);
	}
	CHECK(fabs(pitch_of(f.q) - p) < 0.01, "start pitch %.4f, want %.4f", pitch_of(f.q), p);

	// 5. Tilt correction: a wrong start pitch converges back to gravity.
	f.q[0] = 1.0, f.q[1] = f.q[2] = f.q[3] = 0.0; // claims level, truth is 20 deg up
	for (int i = 0; i < 5000; i++, t += dt) {
		nav_fusion_update(&f, t, bias, acc_up);
	}
	CHECK(fabs(pitch_of(f.q) - p) < 0.01, "pitch after 5 s of correction %.4f, want %.4f", pitch_of(f.q), p);

	if (g_fail == 0) {
		printf("nav_fusion: all checks passed\n");
	}
	return g_fail == 0 ? 0 : 1;
}
