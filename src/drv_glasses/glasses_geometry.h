// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Pure-math core of the XR-glasses plug-in. No runtime dependencies, so
 *         it unit-tests on any machine (tests/test_geometry.c).
 *
 * ## Frames
 * Everything is in DisplayXR **display space** of the *virtual screen*: metres,
 * origin at the virtual screen's centre, +X right, +Y up, +Z out of the screen
 * toward the viewer (the same frame `get_predicted_eye_positions` reports in).
 *
 * ## Model
 * Glasses show each eye a flat virtual image ("panel image") that is fixed to
 * the head. At rest (head orientation = identity) both panel images coincide
 * with the virtual screen: centred at the origin, `width_m x height_m`, with
 * the eyes at `(±ipd/2, 0, distance_m)`.
 *
 * The head rotates about a pivot (the eye midpoint, or a neck point behind and
 * below it when the neck model is on). Rotating by `R` moves both the eyes and
 * the panel images rigidly about that pivot.
 *
 *  - **Head-locked:** `R` is always identity → eyes fixed, warp = identity.
 *  - **World-locked:** the virtual screen stays put and `R` comes from the IMU.
 *    The DP reports the rotated eyes to the runtime, which renders each eye's
 *    exact Kooima off-axis view of the *virtual screen*. A Kooima image is a
 *    parameterisation of the screen plane, so the DP then re-projects it onto
 *    the eye's current panel image with a 3x3 homography (`glasses_homography`).
 *    That is exact for content at any depth whenever the render eye equals the
 *    present eye. Using the latest pose at present time makes the same warp a
 *    rotational timewarp.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct glasses_vec3
{
	float x, y, z;
};

//! Unit quaternion, xyzw, same convention as xrt_quat.
struct glasses_quat
{
	float x, y, z, w;
};

//! Row-major 3x3 matrix. Maps homogeneous panel uv (u, v, 1) → homogeneous
//! screen uv. Both uv spaces are [0,1]², origin top-left, v down.
struct glasses_mat3
{
	float m[9];
};

struct glasses_geometry
{
	float width_m;    //!< Virtual screen width (the size of the image at distance_m).
	float height_m;   //!< Virtual screen height.
	float distance_m; //!< Eye midpoint → virtual screen, at rest.
	float ipd_m;      //!< Inter-pupillary distance.
	float neck_down_m; //!< Pivot below the eye midpoint (0 = rotate about the eyes).
	float neck_back_m; //!< Pivot behind the eye midpoint (0 = rotate about the eyes).
};

/*!
 * Fill a geometry from the glasses' optical diagonal FOV and aspect ratio.
 * `scale` enlarges or shrinks the virtual screen at the same distance (1 = native).
 */
void
glasses_geometry_from_fov(struct glasses_geometry *g,
                          float diagonal_fov_deg,
                          float aspect_w_over_h,
                          float distance_m,
                          float scale,
                          float ipd_m,
                          bool neck_model);

//! Rotation pivot in screen space.
struct glasses_vec3
glasses_pivot(const struct glasses_geometry *g);

/*!
 * Eye position in screen space for head orientation @p r.
 * @param eye  0 = left, 1 = right, 2 = cyclops (eye midpoint).
 */
struct glasses_vec3
glasses_eye_position(const struct glasses_geometry *g, const struct glasses_quat *r, int eye);

/*!
 * Homography from the eye's panel-image uv to virtual-screen uv, for head
 * orientation @p r. Normalised so that a sample is valid only where the
 * homogeneous w is > 0 (`glasses_homography_apply` returns false otherwise:
 * the ray from the eye through that panel pixel never hits the screen plane).
 * The screen uv may still fall outside [0,1] — that pixel shows black.
 */
void
glasses_homography(const struct glasses_geometry *g,
                   const struct glasses_quat *r,
                   int eye,
                   struct glasses_mat3 *out_h);

//! Apply @p h to panel uv. Returns false when the sample is invalid (w <= 0).
bool
glasses_homography_apply(const struct glasses_mat3 *h, float u, float v, float *out_su, float *out_sv);

/*
 * Small quaternion helpers (shared with glasses_pose.c and the tests).
 */
struct glasses_quat
glasses_quat_identity(void);

struct glasses_quat
glasses_quat_mul(const struct glasses_quat *a, const struct glasses_quat *b);

struct glasses_quat
glasses_quat_conj(const struct glasses_quat *q);

struct glasses_quat
glasses_quat_from_axis_angle(float ax, float ay, float az, float angle_rad);

struct glasses_vec3
glasses_quat_rotate(const struct glasses_quat *q, struct glasses_vec3 v);

//! Rotation about +Y (yaw) component of @p q, as a quaternion. Used by recenter.
struct glasses_quat
glasses_quat_yaw_only(const struct glasses_quat *q);

//! Normalised linear interpolation (fine for the small angles between samples).
struct glasses_quat
glasses_quat_nlerp(const struct glasses_quat *a, const struct glasses_quat *b, float t);

#ifdef __cplusplus
}
#endif
