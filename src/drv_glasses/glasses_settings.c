// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Plug-in settings, read only through the host's get_setting (ADR-054
 *         decision 7): `displayxr-cli dp set xr-glasses <KEY> <value>`, or
 *         `DXR_DP_XR_GLASSES_<KEY>` in the environment.
 *
 * | Key                | Values                       | Default            |
 * |--------------------|------------------------------|--------------------|
 * | MODEL              | id from glasses_models.h     | auto (USB), else generic-sbs |
 * | LOCK_MODE (live)   | world, head                  | world (head if no IMU) |
 * | RECENTER (live)    | any value; a change recentres| —                  |
 * | VIRTUAL_DISTANCE_M | metres                       | model's            |
 * | SCREEN_SCALE       | 0.25 – 4                     | 1                  |
 * | IPD_MM             | 50 – 80                      | 63                 |
 * | NECK_MODEL         | 0, 1                         | 1                  |
 * | AUTO_SBS           | 0, 1                         | 0                  |
 * | SBS_LAYOUT (live)  | auto, half                   | auto               |
 * | IMU_BACKEND        | auto, none, sim              | auto               |
 * | PREDICTION_MS      | 0 – 50                       | 16                 |
 * | DEBUG_CRASH        | 0, 1 (dev, Windows)          | 0                  |
 * | CLAIM              | auto, force, any (dev)       | auto               |
 * | MONITOR_EDID       | "PNP:product" e.g. "ABC:1234"| —                  |
 */

#include "glasses_interface.h"

#include "xrt/xrt_plugin.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#include <ctype.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

struct glasses_state g_glasses;

static bool
setting_get(const char *key, char *buf, uint32_t size)
{
	buf[0] = '\0';
	if (g_glasses.get_setting == NULL) {
		return false;
	}
	return g_glasses.get_setting(GLASSES_PLUGIN_ID, key, buf, size) && buf[0] != '\0';
}

static float
get_float(const char *key, float def, float lo, float hi)
{
	char buf[64];
	if (!setting_get(key, buf, sizeof(buf))) {
		return def;
	}
	float v = strtof(buf, NULL);
	if (!(v >= lo && v <= hi)) { // also rejects NaN
		U_LOG_W("glasses: setting %s=%s out of range [%g, %g], using %g", key, buf, lo, hi, def);
		return def;
	}
	return v;
}

static bool
get_bool(const char *key, bool def)
{
	char buf[16];
	if (!setting_get(key, buf, sizeof(buf))) {
		return def;
	}
	return buf[0] == '1' || buf[0] == 't' || buf[0] == 'T' || buf[0] == 'y' || buf[0] == 'Y';
}

//! EDID manufacturer as the descriptor carries it: the 3-letter PNP id packed
//! big-endian into bytes 8-9, read back as a little-endian uint16 (so "DEL" →
//! 44048, matching the Leia plug-in's table).
static bool
parse_pnp(const char *s, uint16_t *out)
{
	if (strlen(s) < 3) {
		return false;
	}
	uint16_t packed = 0;
	for (int i = 0; i < 3; i++) {
		int c = toupper((unsigned char)s[i]);
		if (c < 'A' || c > 'Z') {
			return false;
		}
		packed = (uint16_t)((packed << 5) | (uint16_t)(c - '@'));
	}
	*out = (uint16_t)(((packed & 0xFF) << 8) | (packed >> 8));
	return true;
}

static enum glasses_lock_mode
parse_lock_mode(const char *s, enum glasses_lock_mode def)
{
	if (strcmp(s, "world") == 0) {
		return GLASSES_LOCK_WORLD;
	}
	if (strcmp(s, "head") == 0) {
		return GLASSES_LOCK_HEAD;
	}
	return def;
}

void
glasses_settings_load(void)
{
	struct glasses_settings *s = &g_glasses.settings;
	char buf[128];

	// Model: explicit, else whatever is on USB, else generic SBS.
	s->model_index = (int)GLASSES_MODEL_GENERIC_INDEX;
	if (setting_get("MODEL", buf, sizeof(buf)) && strcmp(buf, "auto") != 0) {
		bool found = false;
		for (size_t i = 0; i < GLASSES_MODEL_COUNT; i++) {
			if (strcmp(buf, glasses_models[i].id) == 0) {
				s->model_index = (int)i;
				found = true;
			}
		}
		if (!found) {
			U_LOG_W("glasses: unknown MODEL=%s, using generic-sbs", buf);
		}
	} else {
		int usb = glasses_usb_find_model();
		if (usb >= 0) {
			s->model_index = usb;
		}
	}
	const struct glasses_model *m = &glasses_models[s->model_index];

	s->imu = m->imu;
	if (setting_get("IMU_BACKEND", buf, sizeof(buf))) {
		if (strcmp(buf, "none") == 0) {
			s->imu = GLASSES_IMU_NONE;
		} else if (strcmp(buf, "sim") == 0) {
			s->imu = GLASSES_IMU_SIM;
		}
	}

	s->lock_mode = GLASSES_LOCK_WORLD;
	if (setting_get("LOCK_MODE", buf, sizeof(buf))) {
		s->lock_mode = parse_lock_mode(buf, s->lock_mode);
	}
	if (s->imu == GLASSES_IMU_NONE) {
		s->lock_mode = GLASSES_LOCK_HEAD;
	}

	s->virtual_distance_m = get_float("VIRTUAL_DISTANCE_M", m->virtual_distance_m, 0.5f, 20.0f);
	s->screen_scale = get_float("SCREEN_SCALE", 1.0f, 0.25f, 4.0f);
	s->ipd_m = get_float("IPD_MM", 63.0f, 50.0f, 80.0f) * 0.001f;
	s->neck_model = get_bool("NECK_MODEL", true);
	s->auto_sbs = get_bool("AUTO_SBS", false); // off until the timing change is validated on hardware
	s->half_sbs = setting_get("SBS_LAYOUT", buf, sizeof(buf)) && strcmp(buf, "half") == 0;
	s->prediction_ms = get_float("PREDICTION_MS", 16.0f, 0.0f, 50.0f);
	s->claim_any = setting_get("CLAIM", buf, sizeof(buf)) && strcmp(buf, "any") == 0;
#if defined(_WIN32)
	if (get_bool("DEBUG_CRASH", false)) {
		glasses_debug_install_crash_handler();
	}
#endif
	s->force_claim = s->claim_any || (setting_get("CLAIM", buf, sizeof(buf)) && strcmp(buf, "force") == 0);

	s->has_monitor_edid = false;
	if (setting_get("MONITOR_EDID", buf, sizeof(buf))) {
		const char *colon = strchr(buf, ':');
		if (colon != NULL && parse_pnp(buf, &s->monitor_edid_mfr)) {
			s->monitor_edid_product = (uint16_t)strtoul(colon + 1, NULL, 0);
			s->has_monitor_edid = true;
		} else {
			U_LOG_W("glasses: MONITOR_EDID=%s not of the form ABC:1234, ignored", buf);
		}
	}

	glasses_geometry_from_fov(&g_glasses.geometry, m->diagonal_fov_deg,
	                          (float)m->panel_width / (float)m->panel_height, s->virtual_distance_m,
	                          s->screen_scale, s->ipd_m, s->neck_model);

	U_LOG_I("glasses: model %s, %s-locked, IMU %d, virtual screen %.2f x %.2f m at %.2f m, IPD %.1f mm", m->id,
	        s->lock_mode == GLASSES_LOCK_WORLD ? "world" : "head", (int)s->imu, g_glasses.geometry.width_m,
	        g_glasses.geometry.height_m, g_glasses.geometry.distance_m, s->ipd_m * 1000.0f);
}

void
glasses_settings_poll(void)
{
	static int64_t next_ns = 0;
	static char last_recenter[64] = {0};
	static bool recenter_seen = false;

	int64_t now = os_monotonic_get_ns();
	if (now < next_ns) {
		return;
	}
	next_ns = now + 1000LL * 1000 * 1000;

	char buf[64];
	bool half = setting_get("SBS_LAYOUT", buf, sizeof(buf)) && strcmp(buf, "half") == 0;
	if (half != g_glasses.settings.half_sbs) {
		g_glasses.settings.half_sbs = half;
		U_LOG_W("glasses: SBS_LAYOUT now %s", half ? "half" : "auto");
	}
	if (setting_get("LOCK_MODE", buf, sizeof(buf))) {
		enum glasses_lock_mode want = parse_lock_mode(buf, glasses_pose_get_mode());
		if (want != glasses_pose_get_mode()) {
			glasses_pose_set_mode(want);
			U_LOG_I("glasses: lock mode → %s", want == GLASSES_LOCK_WORLD ? "world" : "head");
		}
	}

	// RECENTER is edge-triggered: any change of its value recentres. The
	// first read only records the baseline.
	bool have = setting_get("RECENTER", buf, sizeof(buf));
	if (!have) {
		buf[0] = '\0';
	}
	if (recenter_seen && strcmp(buf, last_recenter) != 0) {
		glasses_pose_recenter();
		U_LOG_I("glasses: recentred");
	}
	strncpy(last_recenter, buf, sizeof(last_recenter) - 1);
	recenter_seen = true;
}
