// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Graphics-API-independent DP logic shared by every per-API DP:
 *         eye positions for the runtime, and the per-frame warp constants.
 *
 * Note the two sides only meet through the virtual screen:
 *  - the runtime renders each eye's Kooima view of the virtual screen from the
 *    eye positions returned here (sampled at the frame's display time);
 *  - the DP re-projects that screen-plane image onto the eye's panel using the
 *    head pose predicted to scan-out. A Kooima image is a parameterisation of
 *    the screen plane, so the DP never needs to know which pose the frame was
 *    rendered with; the two poses differ only by the rendering latency, which
 *    is exactly what the warp corrects for (rotational timewarp).
 */

#include "glasses_interface.h"

#include "xrt/xrt_display_metrics.h"

#include "os/os_time.h"

#include <string.h>

void
glasses_dp_fill_eye_positions(int64_t target_ns, struct xrt_eye_positions *out)
{
	struct glasses_quat r;
	glasses_pose_get(target_ns, &r);

	memset(out, 0, sizeof(*out));
	for (int eye = 0; eye < 2; eye++) {
		struct glasses_vec3 p = glasses_eye_position(&g_glasses.geometry, &r, eye);
		out->eyes[eye].x = p.x;
		out->eyes[eye].y = p.y;
		out->eyes[eye].z = p.z;
	}
	out->count = 2;
	out->timestamp_ns = os_monotonic_get_ns();
	out->valid = true;
	// The eyes are known exactly whether head- or world-locked: there is no
	// "lost the face" state on glasses.
	out->is_tracking = true;
}

void
glasses_dp_compute_warp(uint32_t view_count,
                        uint32_t tile_columns,
                        uint32_t tile_rows,
                        uint32_t target_width,
                        uint32_t target_height,
                        struct glasses_warp_constants *out)
{
	memset(out, 0, sizeof(*out));

	int64_t present_ns = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	struct glasses_quat r;
	glasses_pose_get(present_ns, &r);

	// A 1920x1080-ish target means the glasses are in 2D mode: one image for
	// both eyes, warped for the eye midpoint — unless SBS_LAYOUT=half says
	// they are in Half SBS, where the same 16:9 signal carries both eyes.
	bool mono = !g_glasses.settings.half_sbs &&
	            (target_height == 0 || (float)target_width / (float)target_height < 2.5f);

	for (int eye = 0; eye < 2; eye++) {
		struct glasses_mat3 h;
		glasses_homography(&g_glasses.geometry, &r, mono ? 2 : eye, &h);
		for (int row = 0; row < 3; row++) {
			out->h[eye][row][0] = h.m[row * 3 + 0];
			out->h[eye][row][1] = h.m[row * 3 + 1];
			out->h[eye][row][2] = h.m[row * 3 + 2];
			out->h[eye][row][3] = 0.0f;
		}
	}
	out->tile_cols = (float)(tile_columns ? tile_columns : 1);
	out->tile_rows = (float)(tile_rows ? tile_rows : 1);
	out->view_count = (float)(view_count ? view_count : 1);
	out->mono = mono ? 1.0f : 0.0f;
}
