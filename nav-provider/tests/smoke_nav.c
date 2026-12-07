// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Headless smoke test: load the navigation provider the way the
 *         runtime's loader does, negotiate against a fake host, create the
 *         device and check the navigation contract (discovery spec §4b).
 *
 *   smoke_nav <provider binary> <sim|xreal-one> <full|yaw>
 */

#include "xrt/xrt_device.h"
#include "xrt/xrt_input_plugin.h"
#include "xrt/xrt_tracking.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#define sleep_ms(ms) Sleep(ms)
#else
#include <dlfcn.h>
#include <time.h>
static void
sleep_ms(int ms)
{
	struct timespec ts = {ms / 1000, (ms % 1000) * 1000000L};
	nanosleep(&ts, NULL);
}
#endif

static const char *g_source = "sim";
static const char *g_rotation = "full";
static int g_fail = 0;

#define CHECK(c)                                                                                                       \
	do {                                                                                                           \
		if (!(c)) {                                                                                            \
			fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                   \
			g_fail++;                                                                                      \
		}                                                                                                      \
	} while (0)

static bool
fake_get_setting(const char *id, const char *key, char *buf, uint32_t cap)
{
	if (strcmp(id, "glasses-nav") != 0) {
		return false;
	}
	const char *v = strcmp(key, "SOURCE") == 0 ? g_source : (strcmp(key, "ROTATION") == 0 ? g_rotation : NULL);
	if (v == NULL) {
		return false;
	}
	snprintf(buf, cap, "%s", v);
	return true;
}

static int64_t
now_ns(void)
{
#ifdef _WIN32
	LARGE_INTEGER f, c;
	QueryPerformanceFrequency(&f);
	QueryPerformanceCounter(&c);
	return c.QuadPart * (1000000000LL / f.QuadPart);
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
#endif
}

static double
yaw_of(struct xrt_quat q)
{
	double fx = -(2 * (q.x * q.z + q.w * q.y));
	double fz = -(1 - 2 * (q.x * q.x + q.y * q.y));
	return atan2(-fx, -fz);
}

//! Pitch: + = looking up (the forward vector's elevation).
static double
pitch_of(struct xrt_quat q)
{
	double fy = -(2 * (q.y * q.z - q.w * q.x));
	return asin(fy > 1 ? 1 : (fy < -1 ? -1 : fy));
}

//! Up: the height of the head's up vector (1 upright, -1 upside down).
static double
up_y_of(struct xrt_quat q)
{
	return 1 - 2 * (q.x * q.x + q.z * q.z);
}

//! Roll: the elevation of the head's right vector (0 for any yaw-then-pitch pose).
static double
roll_of(struct xrt_quat q)
{
	double ry = 2 * (q.x * q.y + q.w * q.z);
	return asin(ry > 1 ? 1 : (ry < -1 ? -1 : ry));
}

int
main(int argc, char **argv)
{
	if (argc < 4) {
		fprintf(stderr, "usage: %s <provider> <sim|xreal-one> <full|yaw>\n", argv[0]);
		return 2;
	}
	g_source = argv[2];
	g_rotation = argv[3];
	const bool sim = strcmp(g_source, "sim") == 0;

#ifdef _WIN32
	HMODULE m = LoadLibraryExA(argv[1], NULL, LOAD_WITH_ALTERED_SEARCH_PATH);
	xrt_input_plugin_negotiate_fn_t negotiate =
	    m ? (xrt_input_plugin_negotiate_fn_t)GetProcAddress(m, XRT_INPUT_PLUGIN_ENTRYPOINT_NAME) : NULL;
#else
	void *m = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
	xrt_input_plugin_negotiate_fn_t negotiate =
	    m ? (xrt_input_plugin_negotiate_fn_t)dlsym(m, XRT_INPUT_PLUGIN_ENTRYPOINT_NAME) : NULL;
#endif
	if (negotiate == NULL) {
		fprintf(stderr, "FAIL: cannot load %s\n", argv[1]);
		return 1;
	}

	static struct xrt_input_plugin_host_iface host;
	memset(&host, 0, sizeof(host));
	host.struct_size = sizeof(host);
	host.host_api_version = XRT_INPUT_PLUGIN_API_VERSION_CURRENT;
	host.get_setting = fake_get_setting;

	struct xrt_input_plugin_iface *iface = NULL;
	uint32_t ver = 0;
	CHECK(negotiate(XRT_INPUT_PLUGIN_API_VERSION_CURRENT + 1, &host, &iface, &ver) == XRT_ERROR_PROBER_NOT_SUPPORTED);
	CHECK(negotiate(XRT_INPUT_PLUGIN_API_VERSION_CURRENT, &host, &iface, &ver) == XRT_SUCCESS);
	if (iface == NULL) {
		return 1;
	}
	CHECK(strcmp(iface->id, "glasses-nav") == 0);
	CHECK(XRT_INPUT_PLUGIN_IFACE_HAS(iface, get_presence));
	CHECK(XRT_INPUT_PLUGIN_IFACE_HAS(iface, describe_settings));
	const struct xrt_component_setting_desc *descs = NULL;
	CHECK(iface->describe_settings(&descs) == 2 && descs != NULL);

	// Presence is answerable before any device exists, and not PRESENT.
	CHECK(iface->get_presence(NULL) != XRT_INPUT_PROVIDER_PRESENCE_PRESENT);

	struct xrt_input_plugin_instance *inst = NULL;
	CHECK(iface->probe(&inst) == XRT_SUCCESS);
	struct xrt_device *devs[XRT_INPUT_PLUGIN_MAX_DEVICES] = {0};
	uint32_t n = 0;
	CHECK(iface->create_devices(inst, devs, XRT_INPUT_PLUGIN_MAX_DEVICES, &n) == XRT_SUCCESS);
	CHECK(n == 1);
	if (n != 1) {
		return 1;
	}
	struct xrt_device *x = devs[0];

	// The navigation device shape (§4b).
	CHECK(x->device_type == XRT_DEVICE_TYPE_NAVIGATION);
	CHECK(x->name == XRT_DEVICE_INVALID);
	CHECK(x->tracking_origin != NULL && x->tracking_origin->type == XRT_TRACKING_TYPE_OTHER);
	CHECK(x->input_count == 2);
	CHECK(x->inputs[0].name == XRT_INPUT_GENERIC_NAVIGATION_POSE);
	CHECK(x->inputs[1].name == XRT_INPUT_GENERIC_NAVIGATION_RECENTER);
	CHECK(x->update_inputs && x->get_tracked_pose && x->get_hand_tracking && x->get_face_tracking &&
	      x->get_body_skeleton && x->get_body_joints && x->reset_body_tracking_calibration_meta &&
	      x->set_body_tracking_calibration_override_meta && x->set_output && x->get_output_limits &&
	      x->get_presence && x->begin_plane_detection_ext && x->destroy_plane_detection_ext &&
	      x->get_plane_detection_state_ext && x->get_plane_detections_ext && x->get_view_poses &&
	      x->compute_distortion && x->get_visibility_mask && x->ref_space_usage && x->is_form_factor_available &&
	      x->get_battery_status && x->get_brightness && x->set_brightness && x->begin_feature && x->end_feature &&
	      x->set_property && x->get_property && x->destroy);

	struct xrt_space_relation rel;
	CHECK(x->get_tracked_pose(x, XRT_INPUT_GENERIC_HEAD_POSE, now_ns(), &rel) == XRT_ERROR_INPUT_UNSUPPORTED);

	// Give the transport time to connect (sim) or to fail to (no glasses: the
	// XREAL One connect times out in 800 ms).
	sleep_ms(1500);
	const enum xrt_input_provider_presence pres = iface->get_presence(inst);

	if (!sim && pres != XRT_INPUT_PROVIDER_PRESENCE_PRESENT) {
		// No glasses: absent, pose invalid (hold), no recenter yet.
		printf("xreal-one: no glasses attached - checking the absent path\n");
		CHECK(pres == XRT_INPUT_PROVIDER_PRESENCE_ABSENT);
		CHECK(x->update_inputs(x) == XRT_SUCCESS);
		CHECK(!x->inputs[0].active);
		CHECK(!x->inputs[1].active);
		CHECK(x->get_tracked_pose(x, XRT_INPUT_GENERIC_NAVIGATION_POSE, now_ns(), &rel) == XRT_SUCCESS);
		CHECK(rel.relation_flags == 0);
		CHECK(rel.pose.orientation.w == 1.0f);
	} else {
		if (!sim) {
			printf("xreal-one: glasses attached - checking a live pose (keep them still, then turn)\n");
			sleep_ms(1000); // the fusion measures the gyro bias first (~0.6 s)
		}
		CHECK(pres == XRT_INPUT_PROVIDER_PRESENCE_PRESENT);
		CHECK(x->update_inputs(x) == XRT_SUCCESS);
		CHECK(x->inputs[0].active);
		// The first pose after a connect is published with a recenter (§4b.3).
		CHECK(x->inputs[1].active && x->inputs[1].value.boolean && x->inputs[1].timestamp > 0);
		const int64_t rc0 = x->inputs[1].timestamp;

		double yaw_min = 1e9, yaw_max = -1e9;
		double pitch_abs = 0, roll_abs = 0, up_min = 1;
		for (int i = 0; i < 30; i++) {
			const int64_t t = now_ns() + 16000000LL; // a predicted display time
			CHECK(x->get_tracked_pose(x, XRT_INPUT_GENERIC_NAVIGATION_POSE, t, &rel) == XRT_SUCCESS);
			const uint32_t need = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT;
			CHECK((rel.relation_flags & need) == need);
			struct xrt_quat q = rel.pose.orientation;
			CHECK(fabs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0) < 1e-4);
			CHECK(rel.pose.position.x == 0.0f && rel.pose.position.y == 0.0f && rel.pose.position.z == 0.0f);
			if (strcmp(g_rotation, "yaw") == 0) {
				CHECK(fabsf(q.x) < 1e-6f && fabsf(q.z) < 1e-6f); // horizon level
			}
			double y = yaw_of(q);
			yaw_min = y < yaw_min ? y : yaw_min;
			yaw_max = y > yaw_max ? y : yaw_max;
			pitch_abs = fmax(pitch_abs, fabs(pitch_of(q)));
			roll_abs = fmax(roll_abs, fabs(roll_of(q)));
			up_min = fmin(up_min, up_y_of(q));
			sleep_ms(50);
		}
		if (sim) {
			// The sim sweeps +-25 deg over ~10 s: 1.5 s of samples moves it.
			CHECK(yaw_max - yaw_min > 0.05);
			CHECK(yaw_max < 0.45 && yaw_min > -0.45);
			CHECK(pitch_abs < 0.11); // the sim's pitch is +-0.10 rad
			CHECK(roll_abs < 0.02);  // and it has no roll
			CHECK(up_min > 0.99);    // and stays upright
		}
		printf("over 1.5 s: yaw %.1f .. %.1f deg, |pitch| <= %.1f deg, |roll| <= %.1f deg, up.y >= %.2f%s\n",
		       yaw_min * 57.2958, yaw_max * 57.2958, pitch_abs * 57.2958, roll_abs * 57.2958, up_min,
		       up_min < 0 ? " (upside down, e.g. lying on its top: the yaw is arbitrary then)" : "");

		// The recenter level is durable: still there, unchanged, after more sweeps.
		CHECK(x->update_inputs(x) == XRT_SUCCESS);
		CHECK(x->inputs[1].active && x->inputs[1].timestamp == rc0);
	}

	x->destroy(x);
	if (g_fail == 0) {
		printf("smoke_nav %s %s: all checks passed\n", g_source, g_rotation);
	}
	return g_fail == 0 ? 0 : 1;
}
