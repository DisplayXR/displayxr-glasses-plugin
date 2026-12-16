// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  XR-glasses xrt_device: the virtual image is the display.
 *
 * Based on the vendor template's example_device.c. Differences:
 *  - Geometry is the glasses' *virtual image* (g_glasses.geometry), not a
 *    physical panel, and the nominal viewer sits at the virtual distance.
 *  - Pixel size is the 3840x1080 SBS frame, so each 1920 px view spans the
 *    whole virtual width (metres-per-pixel is width_m / pixel_width).
 *  - Both modes carry HAS_TRACKING: the DP always owns the eye positions
 *    (fixed when head-locked, IMU-rotated when world-locked), in 2D too, so a
 *    world-locked 2D frame is rendered from the eye the warp assumes.
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"

#include "xrt/xrt_device.h"

#include "math/m_api.h"
#include "math/m_mathinclude.h"

#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_logging.h"
#include "util/u_var.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GLASSES_SERIAL "xr_glasses_0"

struct glasses_hmd
{
	struct xrt_device base;
	struct xrt_pose pose;
	struct xrt_device *pose_source;
};

static inline struct glasses_hmd *
glasses_hmd(struct xrt_device *xdev)
{
	return (struct glasses_hmd *)xdev;
}

static xrt_result_t
glasses_hmd_get_tracked_pose(struct xrt_device *xdev,
                             enum xrt_input_name name,
                             int64_t at_timestamp_ns,
                             struct xrt_space_relation *out_relation)
{
	struct glasses_hmd *hmd = glasses_hmd(xdev);
	if (name != XRT_INPUT_GENERIC_HEAD_POSE) {
		U_LOG_E("glasses: unknown input name 0x%08x", name);
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	// The "head pose" in DisplayXR is the display plane's pose in the world
	// (the rig). The glasses' head rotation is NOT applied here — it enters
	// through the DP's eye positions, which every app class honours. Keep the
	// template's qwerty delegation so WASD/mouse rig navigation still works.
	if (hmd->pose_source != NULL) {
		struct xrt_space_relation src;
		hmd->pose_source->get_tracked_pose(hmd->pose_source, name, at_timestamp_ns, &src);
		out_relation->pose = src.pose;
	} else {
		out_relation->pose = hmd->pose;
	}
	out_relation->relation_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT);
	return XRT_SUCCESS;
}

static void
glasses_hmd_destroy(struct xrt_device *xdev)
{
	struct glasses_hmd *hmd = glasses_hmd(xdev);
	glasses_pose_stop();
	u_var_remove_root(hmd);
	u_device_free(&hmd->base);
}

void
glasses_hmd_set_pose_source(struct xrt_device *xdev, struct xrt_device *source)
{
	glasses_hmd(xdev)->pose_source = source;
}

bool
glasses_hmd_is_ours(struct xrt_device *xdev)
{
	return xdev != NULL && strcmp(xdev->serial, GLASSES_SERIAL) == 0;
}

static void
set_mode(struct xrt_rendering_mode *m, uint32_t index, const char *name, uint32_t views, float sx, float sy,
         bool hw3d, uint32_t cols, uint32_t rows)
{
	m->mode_index = index;
	snprintf(m->mode_name, XRT_DEVICE_NAME_LEN, "%s", name);
	m->view_count = views;
	m->view_scale_x = sx;
	m->view_scale_y = sy;
	m->hardware_display_3d = hw3d;
	m->tile_columns = cols;
	m->tile_rows = rows;
	m->mode_flags = XRT_RENDERING_MODE_FLAG_HAS_TRACKING;
}

struct xrt_device *
glasses_hmd_create(void)
{
	const struct glasses_geometry *g = &g_glasses.geometry;
	const struct glasses_settings *s = &g_glasses.settings;
	// The claimed monitor's current mode (3840x1080 when the glasses are in
	// SBS); the SBS frame size until probe_displays has seen the monitor.
	const int pixel_w = (int)glasses_panel_width();
	const int pixel_h = (int)glasses_panel_height();

	enum u_device_alloc_flags flags =
	    (enum u_device_alloc_flags)(U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE);
	struct glasses_hmd *hmd = U_DEVICE_ALLOCATE(struct glasses_hmd, flags, 1, 0);
	if (hmd == NULL) {
		return NULL;
	}

	hmd->base.update_inputs = u_device_noop_update_inputs;
	hmd->base.get_tracked_pose = glasses_hmd_get_tracked_pose;
	hmd->base.get_view_poses = u_device_get_view_poses;
	hmd->base.get_visibility_mask = u_device_get_visibility_mask;
	hmd->base.destroy = glasses_hmd_destroy;
	hmd->base.name = XRT_DEVICE_GENERIC_HMD;
	hmd->base.device_type = XRT_DEVICE_TYPE_HMD;
	hmd->base.tracking_origin->type = XRT_TRACKING_TYPE_OTHER;

	hmd->pose.orientation.w = 1.0f;
	hmd->pose.position.z = -g->distance_m;

	hmd->base.hmd->view_count = 2;
	snprintf(hmd->base.str, XRT_DEVICE_NAME_LEN, "%s", glasses_models[s->model_index].name);
	snprintf(hmd->base.serial, XRT_DEVICE_NAME_LEN, GLASSES_SERIAL);

	// ADR-065: mode 0 = 2D, mode 1 = the 3D kind. 1x1 @ 1.0 + 2x1 @ 0.5,1.0
	// is the zero-copy-eligible pair (ADR-030) and 2x1 @ 0.5,1.0 IS the SBS
	// frame. Mode 0 is shown inside SBS too (the DP duplicates the view to
	// both eyes) so the glasses never change timing mid-session.
	hmd->base.rendering_mode_count = 2;
	set_mode(&hmd->base.rendering_modes[0], 0, "2D", 1, 1.0f, 1.0f, false, 1, 1);
	set_mode(&hmd->base.rendering_modes[1], 1, "Glasses SBS", 2, 0.5f, 1.0f, true, 2, 1);
	hmd->base.hmd->active_rendering_mode_index = 1;

	hmd->base.inputs[0].name = XRT_INPUT_GENERIC_HEAD_POSE;

	struct u_device_simple_info info;
	info.display.w_pixels = pixel_w;
	info.display.h_pixels = pixel_h;
	info.display.w_meters = g->width_m;
	info.display.h_meters = g->height_m;
	info.lens_horizontal_separation_meters = g->ipd_m;
	info.lens_vertical_position_meters = g->height_m / 2.0f;

	const float half_ipd = g->ipd_m / 2.0f;
	hmd->base.hmd->view_eye_offsets[0] = (struct xrt_vec3){-half_ipd, 0.0f, g->distance_m};
	hmd->base.hmd->view_eye_offsets[1] = (struct xrt_vec3){half_ipd, 0.0f, g->distance_m};
	for (uint32_t v = 2; v < XRT_MAX_VIEWS; v++) {
		hmd->base.hmd->view_eye_offsets[v] = (struct xrt_vec3){0.0f, 0.0f, g->distance_m};
	}

	float half_fov_h = atanf((g->width_m / 2.0f) / g->distance_m);
	info.fov[0] = half_fov_h * 2.0f;
	info.fov[1] = half_fov_h * 2.0f;

	if (!u_device_setup_split_side_by_side(&hmd->base, &info)) {
		U_LOG_E("glasses: failed to set up display device info");
		u_device_free(&hmd->base);
		return NULL;
	}
	u_distortion_mesh_set_none(&hmd->base);

	// The glasses are optical see-through: black is transparent. Advertise
	// ADDITIVE and ALPHA_BLEND next to the default OPAQUE the helper above just
	// installed (it resets the list, so this must come after it). Without them,
	// a transparent app (e.g. the Avatar demo, environmentBlendMode 3) has every
	// xrEndFrame rejected with XR_ERROR_ENVIRONMENT_BLEND_MODE_UNSUPPORTED.
	hmd->base.hmd->blend_modes[hmd->base.hmd->blend_mode_count++] = XRT_BLEND_MODE_ADDITIVE;
	hmd->base.hmd->blend_modes[hmd->base.hmd->blend_mode_count++] = XRT_BLEND_MODE_ALPHA_BLEND;

	// Start the head-orientation source (no-op thread for IMU-less models).
	glasses_pose_start(s->imu, s->lock_mode);

	u_var_add_root(hmd, "DisplayXR Glasses", true);
	u_var_add_pose(hmd, &hmd->pose, "pose");

	U_LOG_W("glasses: created %s — virtual screen %.2f x %.2f m at %.2f m, %s-locked",
	        glasses_models[s->model_index].name, g->width_m, g->height_m, g->distance_m,
	        s->lock_mode == GLASSES_LOCK_WORLD ? "world" : "head");
	return &hmd->base;
}
