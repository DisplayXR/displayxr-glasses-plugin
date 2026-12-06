// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Plug-in entry point for XR display glasses (xrtPluginNegotiate).
 *
 * Based on the vendor template's example_plugin.c. What is glasses-specific:
 *  - probe / probe_displays claim only a glasses monitor (see claim rules).
 *  - get_display_info reports the *virtual image* and the claimed monitor's
 *    position, with MANAGED eye tracking (the DP owns the eyes).
 *  - get_viewer_policy = OWN: no external viewer-tracking provider may drive
 *    a glasses display (a webcam face tracker must not move the eyes).
 *
 * ## Claim rules (per monitor)
 * 1. `MONITOR_EDID` setting matches → VERIFIED if the glasses are also on USB,
 *    else EDID.
 * 2. Otherwise a non-primary monitor with a glasses signature (current mode
 *    3840x1080 = already in SBS, or 1920x1080) is claimed at EDID confidence
 *    when known glasses are on USB, or when `CLAIM=force`. 3840x1080 wins
 *    over 1920x1080.
 * At most one monitor is claimed. Real EDID ids replace rule 2's heuristic
 * once the Phase 0c spike has read them off real units (glasses_models.h).
 *
 * @ingroup drv_glasses
 */

#include "xrt/xrt_config_have.h"
#include "xrt/xrt_config_os.h"

#include "xrt/xrt_plugin.h"
#include "xrt/xrt_results.h"

#include "util/u_logging.h"

#include "glasses_interface.h"

#if defined(XRT_HAVE_VULKAN)
#include "vk/vk_helpers.h" // struct vk_bundle, for the ABI fingerprint
#endif

#include <stddef.h>
#include <string.h>


static bool
is_signature(const struct xrt_display_descriptor *d, bool *out_sbs)
{
	*out_sbs = d->pixel_width == GLASSES_SBS_WIDTH && d->pixel_height == GLASSES_SBS_HEIGHT;
	bool mono = d->pixel_width == 1920 && d->pixel_height == 1080;
	return *out_sbs || mono;
}

static uint32_t
supported_api_bits(void)
{
	uint32_t bits = 0;
#if defined(_WIN32)
	bits |= XRT_DP_API_BIT_D3D11;
	bits |= XRT_DP_API_BIT_D3D12;
#endif
#if defined(_WIN32) || defined(__APPLE__)
	bits |= XRT_DP_API_BIT_GL;
#endif
#if defined(__APPLE__)
	bits |= XRT_DP_API_BIT_METAL;
#endif
#if defined(XRT_HAVE_VULKAN)
	bits |= XRT_DP_API_BIT_VK;
#endif
	return bits;
}

/*!
 * Pick the glasses monitor among @p displays. Returns its index or -1, and the
 * confidence to claim it at.
 */
static int
pick_monitor(const struct xrt_display_descriptor *displays, uint32_t count, uint32_t *out_conf)
{
	const struct glasses_settings *s = &g_glasses.settings;
	bool usb = glasses_usb_find_model() >= 0;

	if (s->has_monitor_edid) {
		for (uint32_t i = 0; i < count; i++) {
			if (displays[i].edid_manufacturer == s->monitor_edid_mfr &&
			    displays[i].edid_product == s->monitor_edid_product) {
				*out_conf = usb ? XRT_DISPLAY_CLAIM_VERIFIED : XRT_DISPLAY_CLAIM_EDID;
				return (int)i;
			}
		}
	}

	if (s->claim_any && count > 0) {
		// Dev testing on a normal desktop: take the first monitor, whatever
		// it is, and outrank the vendor that owns it.
		*out_conf = XRT_DISPLAY_CLAIM_VERIFIED;
		return 0;
	}

	if (!usb && !s->force_claim) {
		return -1;
	}

	int best = -1;
	bool best_sbs = false;
	for (uint32_t i = 0; i < count; i++) {
		bool sbs = false;
		if ((displays[i].flags & 1u) != 0 || !is_signature(&displays[i], &sbs)) {
			continue; // never the primary monitor
		}
		if (best < 0 || (sbs && !best_sbs)) {
			best = (int)i;
			best_sbs = sbs;
		}
	}
	*out_conf = XRT_DISPLAY_CLAIM_EDID;
	return best;
}


/*
 *
 * Vtable callbacks.
 *
 */

static xrt_result_t
glasses_plugin_probe(struct xrt_plugin_instance **out_inst)
{
	*out_inst = NULL;
	const struct glasses_settings *s = &g_glasses.settings;
	// Cheap: the USB scan is cached at negotiate. Decline cleanly when no
	// glasses can be present so the runtime moves on to sim_display.
	if (glasses_usb_find_model() >= 0 || s->force_claim || s->has_monitor_edid) {
		return XRT_SUCCESS;
	}
	return XRT_ERROR_PROBER_NOT_SUPPORTED;
}

static xrt_result_t
glasses_plugin_create_device(struct xrt_plugin_instance *inst, struct xrt_device **out_dev)
{
	(void)inst;
	struct xrt_device *xdev = glasses_hmd_create();
	if (xdev == NULL) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	*out_dev = xdev;
	return XRT_SUCCESS;
}

static void
glasses_plugin_destroy(struct xrt_plugin_instance *inst)
{
	(void)inst;
}

static void
glasses_plugin_set_pose_source(struct xrt_plugin_instance *inst, struct xrt_device *xdev, struct xrt_device *source)
{
	(void)inst;
	glasses_hmd_set_pose_source(xdev, source);
}

static bool
glasses_plugin_get_display_info(struct xrt_plugin_instance *inst,
                                struct xrt_device *xdev,
                                struct xrt_plugin_display_info *out_info)
{
	(void)inst;
	if (!glasses_hmd_is_ours(xdev)) {
		return false;
	}
	const struct glasses_geometry *g = &g_glasses.geometry;

	out_info->display_width_m = g->width_m;
	out_info->display_height_m = g->height_m;
	out_info->nominal_viewer_x_m = 0.0f;
	out_info->nominal_viewer_y_m = 0.0f;
	out_info->nominal_viewer_z_m = g->distance_m;
	out_info->display_pixel_width = glasses_panel_width();
	out_info->display_pixel_height = glasses_panel_height();
	out_info->recommended_view_scale_x = 0.0f; // derive from the mode table
	out_info->recommended_view_scale_y = 0.0f;

	if (g_glasses.have_monitor) {
		out_info->display_screen_left = g_glasses.monitor_left;
		out_info->display_screen_top = g_glasses.monitor_top;
		out_info->refresh_mhz = g_glasses.monitor_refresh_mhz;
		out_info->display_flags |= XRT_PLUGIN_DISPLAY_FLAG_SCREEN_ORIGIN_VALID;
	}

	// MANAGED: the DP supplies valid eyes every frame (both modes carry
	// HAS_TRACKING in glasses_device.c — the runtime asserts they agree).
	out_info->supported_eye_tracking_modes = 0x1u;
	out_info->default_eye_tracking_mode = 0u;
	return true;
}

/*!
 * Multi-screen (ADR-047 M1/M3): describe the glasses monitor when another
 * plug-in leads the session, so its segment's views are Kooima-projected for
 * the glasses' virtual image (metres at the virtual distance), not for the
 * EDID's millimetres. Declines every monitor but the one claimed.
 */
static bool
glasses_plugin_get_display_info_for_monitor(struct xrt_plugin_instance *inst,
                                            const struct xrt_display_descriptor *display,
                                            const struct xrt_display_physical *physical,
                                            struct xrt_plugin_display_info *out_info)
{
	(void)inst;
	(void)physical;
	if (display == NULL || out_info == NULL || !g_glasses.have_monitor ||
	    display->screen_left != g_glasses.monitor_left || display->screen_top != g_glasses.monitor_top ||
	    out_info->struct_size <
	        offsetof(struct xrt_plugin_display_info, supported_eye_tracking_modes) + 2 * sizeof(uint32_t)) {
		return false;
	}
	const struct glasses_geometry *g = &g_glasses.geometry;
	out_info->display_width_m = g->width_m;
	out_info->display_height_m = g->height_m;
	out_info->nominal_viewer_x_m = 0.0f;
	out_info->nominal_viewer_y_m = 0.0f;
	out_info->nominal_viewer_z_m = g->distance_m;
	out_info->display_pixel_width = display->pixel_width;
	out_info->display_pixel_height = display->pixel_height;
	out_info->recommended_view_scale_x = 0.0f;
	out_info->recommended_view_scale_y = 0.0f;
	out_info->display_screen_left = display->screen_left;
	out_info->display_screen_top = display->screen_top;
	out_info->supported_eye_tracking_modes = 0x1u; // MANAGED: the DP owns the eyes
	out_info->default_eye_tracking_mode = 0u;
	if (out_info->struct_size >= offsetof(struct xrt_plugin_display_info, display_flags) + sizeof(uint32_t)) {
		out_info->refresh_mhz = display->refresh_mhz;
		out_info->display_flags |= XRT_PLUGIN_DISPLAY_FLAG_SCREEN_ORIGIN_VALID;
	}
	return true;
}

static uint32_t
glasses_plugin_probe_displays(struct xrt_plugin_instance *inst,
                              const struct xrt_display_descriptor *displays,
                              uint32_t display_count,
                              struct xrt_display_claim *out_claims,
                              uint32_t max_claims)
{
	(void)inst;
	if (max_claims == 0) {
		return 0;
	}
	uint32_t conf = 0;
	int i = pick_monitor(displays, display_count, &conf);
	if (i < 0) {
		g_glasses.have_monitor = false;
		return 0;
	}
	const struct xrt_display_descriptor *d = &displays[i];

	g_glasses.have_monitor = true;
	g_glasses.monitor_left = d->screen_left;
	g_glasses.monitor_top = d->screen_top;
	g_glasses.monitor_width = d->pixel_width;
	g_glasses.monitor_height = d->pixel_height;
	g_glasses.monitor_refresh_mhz = d->refresh_mhz;

	struct xrt_display_claim *c = &out_claims[0];
	memset(c, 0, sizeof(*c));
	c->monitor_id = d->monitor_id;
	c->confidence = conf;
	c->supported_apis = supported_api_bits();
	U_LOG_I("glasses: claiming monitor %ux%u at (%d,%d), confidence %u", d->pixel_width, d->pixel_height,
	        d->screen_left, d->screen_top, conf);
	return 1;
}

static uint32_t
glasses_plugin_get_viewer_policy(struct xrt_plugin_instance *inst, const struct xrt_display_descriptor *display)
{
	(void)inst;
	(void)display;
	return XRT_PLUGIN_VIEWER_POLICY_OWN;
}


/*
 *
 * Vtable.
 *
 */

static struct xrt_plugin_iface g_glasses_iface = {
    .struct_size = sizeof(struct xrt_plugin_iface),
    .reserved_0 = 0,

    .id = GLASSES_PLUGIN_ID,
    .display_name = "DisplayXR XR Glasses",
    .vendor = "The DisplayXR Project",
    .version = "0.1.0",

    .probe = glasses_plugin_probe,
    .create_device = glasses_plugin_create_device,

#if defined(_WIN32)
    .create_dp_d3d11 = glasses_dp_factory_d3d11,
#else
    .create_dp_d3d11 = NULL,
#endif
#if defined(XRT_HAVE_VULKAN)
    .create_dp_vk = glasses_dp_factory_vk,
    // #1243: vk_bundle ABI fingerprint, so the loader can refuse a mismatched build.
    .vk_bundle_abi_size = (uint32_t)sizeof(struct vk_bundle),
    .vk_bundle_fn_table_offset = (uint32_t)offsetof(struct vk_bundle, vkGetInstanceProcAddr),
#else
    .create_dp_vk = NULL,
#endif
#if defined(_WIN32)
    .create_dp_d3d12 = glasses_dp_factory_d3d12,
#else
    .create_dp_d3d12 = NULL,
#endif
#if defined(_WIN32) || defined(__APPLE__)
    .create_dp_gl = glasses_dp_factory_gl,
#else
    .create_dp_gl = NULL, // desktop Linux is Vulkan-only
#endif
#if defined(__APPLE__)
    .create_dp_metal = glasses_dp_factory_metal,
#else
    .create_dp_metal = NULL,
#endif

    .destroy = glasses_plugin_destroy,
    .get_display_info = glasses_plugin_get_display_info,
    .set_pose_source = glasses_plugin_set_pose_source,
    .probe_displays = glasses_plugin_probe_displays,
    .get_viewer_policy = glasses_plugin_get_viewer_policy,
    .get_display_info_for_monitor = glasses_plugin_get_display_info_for_monitor,
#if defined(_WIN32)
    // One process drives the Leia panel and the glasses at once (mixed-vendor
    // segments): the glasses screen gets its own DP while leia-sr is primary.
    .create_dp_d3d11_for_screen = glasses_dp_factory_d3d11_for_screen,
#endif
};


/*
 *
 * Entry point — the single exported symbol.
 *
 */

XRT_PLUGIN_EXPORT xrt_result_t
xrtPluginNegotiate(uint32_t runtime_api_version,
                   const struct xrt_plugin_host_iface *host,
                   struct xrt_plugin_iface **out_iface,
                   uint32_t *out_plugin_api_version)
{
	*out_plugin_api_version = XRT_PLUGIN_API_VERSION_CURRENT;
	if (runtime_api_version != XRT_PLUGIN_API_VERSION_CURRENT) {
		*out_iface = NULL;
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}

	// Copy the function pointer, not the iface: the runtime guarantees the
	// former for the process lifetime, not the struct (a stale iface pointer
	// crashed the first per-frame settings poll).
	g_glasses.get_setting = NULL;
	if (host != NULL && host->struct_size >= offsetof(struct xrt_plugin_host_iface, get_setting) + sizeof(host->get_setting)) {
		g_glasses.get_setting = host->get_setting;
	}
	glasses_settings_load(); // also runs (and caches) the USB scan

	*out_iface = &g_glasses_iface;
	return XRT_SUCCESS;
}
