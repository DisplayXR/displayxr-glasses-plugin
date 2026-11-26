// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Unit tests for glasses_geometry (no runtime, no GPU).
 */

#include "glasses_geometry.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_failures = 0;

#define CHECK_NEAR(a, b, tol)                                                                                          \
	do {                                                                                                           \
		double _a = (a), _b = (b);                                                                             \
		if (fabs(_a - _b) > (tol)) {                                                                           \
			fprintf(stderr, "%s:%d: %s = %.6f, expected %.6f (tol %.1e)\n", __FILE__, __LINE__, #a, _a,    \
			        _b, (double)(tol));                                                                    \
			g_failures++;                                                                                  \
		}                                                                                                      \
	} while (0)

#define CHECK(cond)                                                                                                    \
	do {                                                                                                           \
		if (!(cond)) {                                                                                         \
			fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond);                       \
			g_failures++;                                                                                  \
		}                                                                                                      \
	} while (0)

static struct glasses_geometry
xreal_air_like(bool neck)
{
	struct glasses_geometry g;
	glasses_geometry_from_fov(&g, 46.0f, 16.0f / 9.0f, 4.0f, 1.0f, 0.063f, neck);
	return g;
}

static void
test_fov_sizing(void)
{
	struct glasses_geometry g = xreal_air_like(false);
	// diag = 2*4*tan(23°) = 3.3958 m; 16:9 → w = diag*16/sqrt(337), h = diag*9/sqrt(337)
	double diag = 2.0 * 4.0 * tan(23.0 * M_PI / 180.0);
	CHECK_NEAR(g.width_m, diag * 16.0 / sqrt(337.0), 1e-4);
	CHECK_NEAR(g.height_m, diag * 9.0 / sqrt(337.0), 1e-4);
	CHECK_NEAR(g.width_m / g.height_m, 16.0 / 9.0, 1e-4);
}

static void
test_rest_eyes(void)
{
	struct glasses_geometry g = xreal_air_like(true);
	struct glasses_quat id = glasses_quat_identity();
	struct glasses_vec3 l = glasses_eye_position(&g, &id, 0);
	struct glasses_vec3 r = glasses_eye_position(&g, &id, 1);
	struct glasses_vec3 c = glasses_eye_position(&g, &id, 2);
	CHECK_NEAR(l.x, -0.0315, 1e-6);
	CHECK_NEAR(r.x, 0.0315, 1e-6);
	CHECK_NEAR(c.x, 0.0, 1e-6);
	CHECK_NEAR(l.z, 4.0, 1e-6);
	CHECK_NEAR(l.y, 0.0, 1e-6);
}

//! Head-locked / rest pose: every eye's warp is the identity.
static void
test_identity_at_rest(void)
{
	struct glasses_geometry g = xreal_air_like(true);
	struct glasses_quat id = glasses_quat_identity();
	for (int eye = 0; eye < 3; eye++) {
		struct glasses_mat3 h;
		glasses_homography(&g, &id, eye, &h);
		const float pts[5][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}, {0.3f, 0.7f}};
		for (int i = 0; i < 5; i++) {
			float su = -1, sv = -1;
			CHECK(glasses_homography_apply(&h, pts[i][0], pts[i][1], &su, &sv));
			CHECK_NEAR(su, pts[i][0], 1e-5);
			CHECK_NEAR(sv, pts[i][1], 1e-5);
		}
	}
}

//! Turning the head left by a (yaw about +Y) moves the screen right in view:
//! the panel centre now looks at x = -d·tan(a) on the screen.
static void
test_yaw_centre(void)
{
	struct glasses_geometry g = xreal_air_like(false);
	const float a = (float)(10.0 * M_PI / 180.0);
	struct glasses_quat r = glasses_quat_from_axis_angle(0, 1, 0, a);
	struct glasses_mat3 h;
	glasses_homography(&g, &r, 2, &h);
	float su, sv;
	CHECK(glasses_homography_apply(&h, 0.5f, 0.5f, &su, &sv));
	CHECK_NEAR(su, 0.5 - g.distance_m * tan(a) / g.width_m, 1e-5);
	CHECK_NEAR(sv, 0.5, 1e-5);
}

//! Turning around: the screen is behind you, nothing is valid.
static void
test_looking_away(void)
{
	struct glasses_geometry g = xreal_air_like(false);
	struct glasses_quat r = glasses_quat_from_axis_angle(0, 1, 0, (float)M_PI);
	struct glasses_mat3 h;
	glasses_homography(&g, &r, 0, &h);
	float su, sv;
	CHECK(!glasses_homography_apply(&h, 0.5f, 0.5f, &su, &sv));
}

/*!
 * Independent check: brute-force ray/plane intersection, written directly from
 * the model (no shared code with glasses_homography beyond the public helpers).
 */
static bool
reference_map(const struct glasses_geometry *g,
              const struct glasses_quat *r,
              int eye,
              float u,
              float v,
              float *su,
              float *sv)
{
	struct glasses_vec3 p = glasses_pivot(g);
	struct glasses_vec3 e = glasses_eye_position(g, r, eye);
	struct glasses_vec3 q_rest = {(u - 0.5f) * g->width_m, (0.5f - v) * g->height_m, 0.0f};
	struct glasses_vec3 rel = {q_rest.x - p.x, q_rest.y - p.y, q_rest.z - p.z};
	struct glasses_vec3 rr = glasses_quat_rotate(r, rel);
	struct glasses_vec3 q = {p.x + rr.x, p.y + rr.y, p.z + rr.z};
	struct glasses_vec3 d = {q.x - e.x, q.y - e.y, q.z - e.z};
	if (d.z >= -1e-9f) {
		return false;
	}
	float t = -e.z / d.z;
	float x = e.x + t * d.x;
	float y = e.y + t * d.y;
	*su = x / g->width_m + 0.5f;
	*sv = 0.5f - y / g->height_m;
	return true;
}

static float
frand(float lo, float hi)
{
	return lo + (hi - lo) * ((float)rand() / (float)RAND_MAX);
}

static void
test_matches_reference(void)
{
	srand(1234);
	for (int neck = 0; neck < 2; neck++) {
		struct glasses_geometry g = xreal_air_like(neck != 0);
		for (int trial = 0; trial < 500; trial++) {
			struct glasses_quat r = glasses_quat_from_axis_angle(frand(-1, 1), frand(-1, 1), frand(-1, 1),
			                                                     frand(-0.8f, 0.8f));
			int eye = trial % 3;
			struct glasses_mat3 h;
			glasses_homography(&g, &r, eye, &h);
			float u = frand(0, 1), v = frand(0, 1);
			float su_h, sv_h, su_r, sv_r;
			bool ok_h = glasses_homography_apply(&h, u, v, &su_h, &sv_h);
			bool ok_r = reference_map(&g, &r, eye, u, v, &su_r, &sv_r);
			CHECK(ok_h == ok_r);
			// Near the horizon (huge su/sv) float error grows; those pixels
			// are far outside the screen and render black either way.
			if (ok_h && ok_r && fabsf(su_r) < 10.0f && fabsf(sv_r) < 10.0f) {
				CHECK_NEAR(su_h, su_r, 1e-3);
				CHECK_NEAR(sv_h, sv_r, 1e-3);
			}
		}
	}
}

static void
test_yaw_only(void)
{
	const float yaw = 0.6f;
	struct glasses_quat qy = glasses_quat_from_axis_angle(0, 1, 0, yaw);
	struct glasses_quat qp = glasses_quat_from_axis_angle(1, 0, 0, 0.3f); // pitch
	struct glasses_quat q = glasses_quat_mul(&qy, &qp);                   // yaw then pitch (intrinsic)
	struct glasses_quat y = glasses_quat_yaw_only(&q);
	CHECK_NEAR(fabs(y.y), fabs(qy.y), 1e-5);
	CHECK_NEAR(fabs(y.w), fabs(qy.w), 1e-5);
	CHECK_NEAR(y.x, 0.0, 1e-6);
	CHECK_NEAR(y.z, 0.0, 1e-6);
}

int
main(void)
{
	test_fov_sizing();
	test_rest_eyes();
	test_identity_at_rest();
	test_yaw_centre();
	test_looking_away();
	test_matches_reference();
	test_yaw_only();
	if (g_failures != 0) {
		fprintf(stderr, "test_geometry: %d failure(s)\n", g_failures);
		return 1;
	}
	printf("test_geometry: all passed\n");
	return 0;
}
