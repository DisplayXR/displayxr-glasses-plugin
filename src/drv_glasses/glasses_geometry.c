// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Pure-math core of the XR-glasses plug-in. See glasses_geometry.h.
 *
 * ## Homography derivation
 * Panel image of one eye at rest: top-left corner `Q00r = (-W/2, H/2, 0)`, axes
 * `Qu_r = (W,0,0)` and `Qv_r = (0,-H,0)` (v runs down). Rotated rigidly about
 * the pivot `p` by `R`:
 *
 *     Q00 = p + R(Q00r - p),  Qu = R Qu_r,  Qv = R Qv_r,  e = p + R(e_r - p)
 *
 * The ray from the eye through panel uv has direction
 * `d(u,v) = u Qu + v Qv + (Q00 - e) = A (u, v, 1)`, with A's columns
 * `[Qu, Qv, Q00 - e]`. It meets the screen plane z = 0 at
 * `X = e - (e.z / d.z) d`, so
 *
 *     x = (e.x d.z - e.z d.x) / d.z,   y = (e.y d.z - e.z d.y) / d.z
 *     su = x / W + 1/2,                sv = 1/2 - y / H
 *
 * Every numerator and the denominator `d.z` is linear in (u, v, 1), so the map is a
 * homography with rows
 *
 *     Hu = (e.x Az - e.z Ax) / W + Az / 2
 *     Hv = Az / 2 - (e.y Az - e.z Ay) / H
 *     Hw = Az
 *
 * where Ax/Ay/Az are A's rows. The hit is in front of the eye (t = -e.z / d.z > 0)
 * when d.z < 0, so the whole matrix is negated to make "valid ⟺ w > 0".
 */

#include "glasses_geometry.h"

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


/*
 *
 * Vector / quaternion helpers.
 *
 */

static struct glasses_vec3
v3(float x, float y, float z)
{
	struct glasses_vec3 r = {x, y, z};
	return r;
}

static struct glasses_vec3
v3_add(struct glasses_vec3 a, struct glasses_vec3 b)
{
	return v3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static struct glasses_vec3
v3_sub(struct glasses_vec3 a, struct glasses_vec3 b)
{
	return v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

struct glasses_quat
glasses_quat_identity(void)
{
	struct glasses_quat q = {0.0f, 0.0f, 0.0f, 1.0f};
	return q;
}

struct glasses_quat
glasses_quat_mul(const struct glasses_quat *a, const struct glasses_quat *b)
{
	struct glasses_quat r;
	r.w = a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z;
	r.x = a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y;
	r.y = a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x;
	r.z = a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w;
	return r;
}

struct glasses_quat
glasses_quat_conj(const struct glasses_quat *q)
{
	struct glasses_quat r = {-q->x, -q->y, -q->z, q->w};
	return r;
}

static struct glasses_quat
quat_normalize(struct glasses_quat q)
{
	float n = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	if (n < 1e-12f) {
		return glasses_quat_identity();
	}
	q.x /= n;
	q.y /= n;
	q.z /= n;
	q.w /= n;
	return q;
}

struct glasses_quat
glasses_quat_from_axis_angle(float ax, float ay, float az, float angle_rad)
{
	float n = sqrtf(ax * ax + ay * ay + az * az);
	if (n < 1e-12f) {
		return glasses_quat_identity();
	}
	float s = sinf(angle_rad * 0.5f) / n;
	struct glasses_quat q = {ax * s, ay * s, az * s, cosf(angle_rad * 0.5f)};
	return q;
}

struct glasses_vec3
glasses_quat_rotate(const struct glasses_quat *q, struct glasses_vec3 v)
{
	// v' = v + 2w (u x v) + 2 u x (u x v), u = q.xyz
	struct glasses_vec3 u = v3(q->x, q->y, q->z);
	struct glasses_vec3 t = v3(2.0f * (u.y * v.z - u.z * v.y), //
	                           2.0f * (u.z * v.x - u.x * v.z), //
	                           2.0f * (u.x * v.y - u.y * v.x));
	struct glasses_vec3 uxt = v3(u.y * t.z - u.z * t.y, //
	                             u.z * t.x - u.x * t.z, //
	                             u.x * t.y - u.y * t.x);
	return v3(v.x + q->w * t.x + uxt.x, v.y + q->w * t.y + uxt.y, v.z + q->w * t.z + uxt.z);
}

struct glasses_quat
glasses_quat_yaw_only(const struct glasses_quat *q)
{
	// Heading of the rotated forward vector (-Z), projected on the XZ plane.
	struct glasses_vec3 f = glasses_quat_rotate(q, v3(0.0f, 0.0f, -1.0f));
	if (fabsf(f.x) < 1e-6f && fabsf(f.z) < 1e-6f) {
		// Looking straight up/down: heading undefined, keep none.
		return glasses_quat_identity();
	}
	float yaw = atan2f(-f.x, -f.z);
	return glasses_quat_from_axis_angle(0.0f, 1.0f, 0.0f, yaw);
}

struct glasses_quat
glasses_quat_nlerp(const struct glasses_quat *a, const struct glasses_quat *b, float t)
{
	float dot = a->x * b->x + a->y * b->y + a->z * b->z + a->w * b->w;
	float s = dot < 0.0f ? -1.0f : 1.0f; // shortest path
	struct glasses_quat r = {
	    a->x + (s * b->x - a->x) * t,
	    a->y + (s * b->y - a->y) * t,
	    a->z + (s * b->z - a->z) * t,
	    a->w + (s * b->w - a->w) * t,
	};
	return quat_normalize(r);
}


/*
 *
 * Geometry.
 *
 */

void
glasses_geometry_from_fov(struct glasses_geometry *g,
                          float diagonal_fov_deg,
                          float aspect_w_over_h,
                          float distance_m,
                          float scale,
                          float ipd_m,
                          bool neck_model)
{
	if (aspect_w_over_h <= 0.0f) {
		aspect_w_over_h = 16.0f / 9.0f;
	}
	if (scale <= 0.0f) {
		scale = 1.0f;
	}
	float diag = 2.0f * distance_m * tanf((float)(diagonal_fov_deg * M_PI / 360.0));
	float k = sqrtf(1.0f + aspect_w_over_h * aspect_w_over_h);
	g->width_m = diag * aspect_w_over_h / k * scale;
	g->height_m = diag / k * scale;
	g->distance_m = distance_m;
	g->ipd_m = ipd_m;
	// Typical neck model: pivot ~7.5 cm below and ~8 cm behind the eyes.
	g->neck_down_m = neck_model ? 0.075f : 0.0f;
	g->neck_back_m = neck_model ? 0.080f : 0.0f;
}

struct glasses_vec3
glasses_pivot(const struct glasses_geometry *g)
{
	return v3(0.0f, -g->neck_down_m, g->distance_m + g->neck_back_m);
}

static struct glasses_vec3
eye_at_rest(const struct glasses_geometry *g, int eye)
{
	float x = 0.0f;
	if (eye == 0) {
		x = -0.5f * g->ipd_m;
	} else if (eye == 1) {
		x = 0.5f * g->ipd_m;
	}
	return v3(x, 0.0f, g->distance_m);
}

//! Rotate a rest-pose point rigidly about the pivot.
static struct glasses_vec3
about_pivot(const struct glasses_geometry *g, const struct glasses_quat *r, struct glasses_vec3 p_rest)
{
	struct glasses_vec3 p = glasses_pivot(g);
	return v3_add(p, glasses_quat_rotate(r, v3_sub(p_rest, p)));
}

struct glasses_vec3
glasses_eye_position(const struct glasses_geometry *g, const struct glasses_quat *r, int eye)
{
	return about_pivot(g, r, eye_at_rest(g, eye));
}

void
glasses_homography(const struct glasses_geometry *g,
                   const struct glasses_quat *r,
                   int eye,
                   struct glasses_mat3 *out_h)
{
	const float W = g->width_m;
	const float H = g->height_m;

	struct glasses_vec3 e = glasses_eye_position(g, r, eye);
	struct glasses_vec3 q00 = about_pivot(g, r, v3(-0.5f * W, 0.5f * H, 0.0f));
	struct glasses_vec3 qu = glasses_quat_rotate(r, v3(W, 0.0f, 0.0f));
	struct glasses_vec3 qv = glasses_quat_rotate(r, v3(0.0f, -H, 0.0f));
	struct glasses_vec3 c = v3_sub(q00, e);

	// Rows of A = [qu qv c].
	const float ax[3] = {qu.x, qv.x, c.x};
	const float ay[3] = {qu.y, qv.y, c.y};
	const float az[3] = {qu.z, qv.z, c.z};

	if (e.z <= 1e-6f) {
		// Eye on/behind the screen plane: nothing is visible. Make every
		// sample invalid (w = -1).
		for (int i = 0; i < 9; i++) {
			out_h->m[i] = 0.0f;
		}
		out_h->m[8] = -1.0f;
		return;
	}

	for (int k = 0; k < 3; k++) {
		float hu = (e.x * az[k] - e.z * ax[k]) / W + 0.5f * az[k];
		float hv = 0.5f * az[k] - (e.y * az[k] - e.z * ay[k]) / H;
		float hw = az[k];
		// Negate so that "in front of the eye" ⟺ w > 0.
		out_h->m[0 + k] = -hu;
		out_h->m[3 + k] = -hv;
		out_h->m[6 + k] = -hw;
	}
}

bool
glasses_homography_apply(const struct glasses_mat3 *h, float u, float v, float *out_su, float *out_sv)
{
	const float *m = h->m;
	float x = m[0] * u + m[1] * v + m[2];
	float y = m[3] * u + m[4] * v + m[5];
	float w = m[6] * u + m[7] * v + m[8];
	if (w <= 1e-9f) {
		return false;
	}
	*out_su = x / w;
	*out_sv = y / w;
	return true;
}
