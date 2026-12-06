// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Internal interface of the XR-glasses DisplayXR plug-in.
 *
 * The plug-in turns consumer XR display glasses (XREAL, Viture, Rokid, ...)
 * into a DisplayXR display: the glasses' virtual image is reported as the
 * "panel", the DP owns the eye positions (fixed for head-locked, IMU-rotated
 * for world-locked), and process_atlas emits the 3840x1080 side-by-side frame
 * the glasses take in 3D mode, warped per eye by glasses_homography.
 *
 * @ingroup drv_glasses
 */

#pragma once

#include "xrt/xrt_results.h"

#include "glasses_geometry.h"
#include "glasses_models.h"
#include "glasses_pose.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct xrt_device;
struct xrt_display_processor;
struct xrt_display_processor_d3d11;
struct xrt_display_processor_d3d12;
struct xrt_display_processor_gl;
struct xrt_display_processor_metal;
struct xrt_eye_positions;
struct xrt_plugin_host_iface;

//! Plug-in id: registry key / JSON manifest id / settings namespace.
#define GLASSES_PLUGIN_ID "xr-glasses"

//! Side-by-side frame the glasses take in 3D mode (two 1920x1080 eyes).
#define GLASSES_SBS_WIDTH 3840
#define GLASSES_SBS_HEIGHT 1080

struct glasses_settings
{
	int model_index;              //!< Into glasses_models[].
	enum glasses_lock_mode lock_mode;
	enum glasses_imu_kind imu;    //!< After IMU_BACKEND override.
	float virtual_distance_m;
	float screen_scale;
	float ipd_m;
	bool neck_model;
	bool auto_sbs;                //!< Switch the glasses to SBS over USB at session start.
	//! SBS_LAYOUT=half: the glasses are in Half SBS (one 1920x1080 signal,
	//! each eye squeezed into half the width), so a 16:9 target is still
	//! drawn side by side instead of as one 2D image.
	bool half_sbs;
	float prediction_ms;          //!< Present-time prediction for the warp.
	bool force_claim;             //!< CLAIM=force: claim a glasses-signature monitor without USB proof.
	bool claim_any;               //!< CLAIM=any (dev): claim the first monitor, any resolution, at VERIFIED.
	uint16_t monitor_edid_mfr;    //!< MONITOR_EDID override (raw EDID bytes 8-9), 0 = none.
	uint16_t monitor_edid_product;
	bool has_monitor_edid;
};

//! Process-wide plug-in state, filled at negotiate / probe time.
struct glasses_state
{
	//! Copied out of the host iface at negotiate: the iface struct itself is
	//! NOT guaranteed to outlive the call, only the function pointers are.
	bool (*get_setting)(const char *id, const char *key, char *buf, uint32_t buf_size);
	struct glasses_settings settings;
	struct glasses_geometry geometry;

	//! The monitor we claimed (from probe_displays).
	bool have_monitor;
	int32_t monitor_left, monitor_top;
	uint32_t monitor_width, monitor_height;
	uint32_t monitor_refresh_mhz;
};

//! The singleton. Written at negotiate/probe, read-only afterwards except
//! for the live settings polled by glasses_settings_poll.
extern struct glasses_state g_glasses;

//! Pixel size to report: the claimed monitor's current mode, else the SBS frame.
static inline uint32_t
glasses_panel_width(void)
{
	return g_glasses.have_monitor && g_glasses.monitor_width ? g_glasses.monitor_width : GLASSES_SBS_WIDTH;
}

static inline uint32_t
glasses_panel_height(void)
{
	return g_glasses.have_monitor && g_glasses.monitor_height ? g_glasses.monitor_height : GLASSES_SBS_HEIGHT;
}

/*
 * Settings (glasses_settings.c).
 */

//! Read every setting through host->get_setting (never getenv) and derive geometry.
void
glasses_settings_load(void);

//! Rate-limited (1 Hz) re-read of the live settings: LOCK_MODE and RECENTER.
//! Called from the DPs' process_atlas.
void
glasses_settings_poll(void);

#if defined(_WIN32)
//! DEBUG_CRASH=1: log faulting module+offset on a hard fault (glasses_debug_win.c).
void
glasses_debug_install_crash_handler(void);
#endif

/*
 * USB detection (glasses_usb.c).
 */

//! Index into glasses_models[] of the glasses found on USB, or -1. Cached.
int
glasses_usb_find_model(void);

/*
 * Device (glasses_device.c).
 */

struct xrt_device *
glasses_hmd_create(void);

void
glasses_hmd_set_pose_source(struct xrt_device *xdev, struct xrt_device *source);

bool
glasses_hmd_is_ours(struct xrt_device *xdev);

/*
 * Shared DP helpers (glasses_dp_common.c).
 */

//! Eye positions (screen space) for @p target_ns, for get_predicted_eye_positions / get_eye_positions_at.
void
glasses_dp_fill_eye_positions(int64_t target_ns, struct xrt_eye_positions *out);

/*!
 * Per-frame warp constants for the DP shaders. `h[eye]` is the row-major 3x3
 * homography for left (0) and right (1) eye, padded to float4 rows for HLSL /
 * std140. `mono` selects one cyclops warp for a 1920x1080 (2D-mode) target.
 */
struct glasses_warp_constants
{
	float h[2][3][4];
	float tile_cols;
	float tile_rows;
	float view_count;
	float mono;
};

void
glasses_dp_compute_warp(uint32_t view_count,
                        uint32_t tile_columns,
                        uint32_t tile_rows,
                        uint32_t target_width,
                        uint32_t target_height,
                        struct glasses_warp_constants *out);

/*
 * Per-API DP factories.
 */

#if defined(_WIN32)
xrt_result_t
glasses_dp_factory_d3d11(void *d3d11_device,
                         void *d3d11_context,
                         void *window_handle,
                         struct xrt_display_processor_d3d11 **out_xdp);

struct xrt_plugin_instance;
struct xrt_screen_binding;

/*!
 * Per-screen D3D11 factory (ADR-047 D2 / ADR-060): a DP for the glasses
 * monitor when another plug-in (e.g. leia-sr) is the session's primary, so
 * one process can weave the Leia panel and drive the glasses at once. The DP
 * confines its output to the segment canvas it is handed.
 */
xrt_result_t
glasses_dp_factory_d3d11_for_screen(struct xrt_plugin_instance *inst,
                                    void *d3d11_device,
                                    void *d3d11_context,
                                    void *window_handle,
                                    const struct xrt_screen_binding *binding,
                                    struct xrt_display_processor_d3d11 **out_xdp);

xrt_result_t
glasses_dp_factory_d3d12(void *d3d12_device,
                         void *d3d12_command_queue,
                         void *window_handle,
                         struct xrt_display_processor_d3d12 **out_xdp);
#endif

#if defined(__APPLE__)
xrt_result_t
glasses_dp_factory_metal(void *metal_device,
                         void *command_queue,
                         void *window_handle,
                         struct xrt_display_processor_metal **out_xdp);
#endif

#if defined(_WIN32) || defined(__APPLE__)
xrt_result_t
glasses_dp_factory_gl(void *window_handle, struct xrt_display_processor_gl **out_xdp);
#endif

xrt_result_t
glasses_dp_factory_vk(void *vk_bundle,
                      void *vk_cmd_pool,
                      void *window_handle,
                      int32_t target_format,
                      struct xrt_display_processor **out_xdp);

#ifdef __cplusplus
}
#endif
