// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Detect which known glasses model is plugged in, by USB VID/PID.
 *
 * Uses hidapi when the build found it (GLASSES_HAVE_HIDAPI); otherwise reports
 * "unknown" and the plug-in relies on the CLAIM / MONITOR_EDID settings.
 * The result is cached: probe() sits on the xrCreateInstance hot path.
 */

#include "glasses_interface.h"

#include "util/u_logging.h"

#ifdef GLASSES_HAVE_HIDAPI
#include <hidapi.h>
#endif

static int g_cached_model = -2; // -2 = not scanned yet

int
glasses_usb_find_model(void)
{
	if (g_cached_model != -2) {
		return g_cached_model;
	}
	g_cached_model = -1;

#ifdef GLASSES_HAVE_HIDAPI
	if (hid_init() != 0) {
		return g_cached_model;
	}
	for (size_t i = 0; i < GLASSES_MODEL_COUNT && g_cached_model < 0; i++) {
		const struct glasses_model *m = &glasses_models[i];
		if (m->usb_vid == 0) {
			continue;
		}
		struct hid_device_info *devs = hid_enumerate(m->usb_vid, m->usb_pid);
		if (devs != NULL) {
			g_cached_model = (int)i;
			U_LOG_I("glasses: found %s on USB (%04x:%04x)", m->name, m->usb_vid, m->usb_pid);
		}
		hid_free_enumeration(devs);
	}
	// hid_exit() is left to process teardown: IMU backends reuse the library.
#endif

	return g_cached_model;
}
