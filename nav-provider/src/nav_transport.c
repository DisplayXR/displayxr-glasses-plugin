// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  The navigation provider's transport: one process-scoped thread that
 *         opens the glasses through the glasses plug-in's IMU backends
 *         (src/drv_glasses/imu/imu_backend.h, reused as is), fuses, and keeps
 *         one latched publication for the device to read.
 *
 * Presence is the transport: PRESENT while the glasses' stream is open (the
 * provider then holds the rig), ABSENT otherwise (the rig falls back to the
 * next provider or the runtime's fly camera). Validity is a separate axis and
 * lives in the device (nav_device.c). Discovery spec §4b.2.
 *
 * Recenter: each (re)connect restarts the fusion, so its yaw origin moves.
 * The first orientation after a connect is published together with a new
 * recenter time (§4b.3: same publication), so the runtime re-aligns instead
 * of seeing a jump.
 */

#include "nav.h"
#include "nav_os.h"

#include "../../src/drv_glasses/imu/imu_backend.h"

#include <math.h>
#include <string.h>

static struct
{
	struct nav_mutex mutex;
	bool started;
	enum nav_source source;
	enum nav_rotation rotation;
	struct nav_snapshot snap; //!< guarded by mutex
	volatile int presence;    //!< enum xrt_input_provider_presence, read lock-free
} g_nav = {NAV_MUTEX_INIT, false, NAV_SOURCE_XREAL_ONE, NAV_ROTATION_FULL, {0},
           (int)XRT_INPUT_PROVIDER_PRESENCE_ABSENT};

static const char *
source_name(enum nav_source s)
{
	return s == NAV_SOURCE_SIM ? "sim" : "xreal-one";
}

//! Yaw-only: the twist of q about +Y (swing-twist decomposition).
static void
yaw_only(float q[4], float omega[3])
{
	float n = sqrtf(q[1] * q[1] + q[3] * q[3]);
	if (n < 1e-6f) {
		q[0] = q[2] = 0.0f, q[1] = 0.0f, q[3] = 1.0f;
	} else {
		q[1] /= n, q[3] /= n, q[0] = 0.0f, q[2] = 0.0f;
	}
	omega[0] = 0.0f, omega[2] = 0.0f;
}

static void
publish(const float q_in[4], const float omega_in[3], int64_t ts, bool recenter)
{
	float q[4] = {q_in[0], q_in[1], q_in[2], q_in[3]};
	float omega[3] = {omega_in[0], omega_in[1], omega_in[2]};
	if (g_nav.rotation == NAV_ROTATION_YAW) {
		yaw_only(q, omega);
	}

	nav_mutex_lock(&g_nav.mutex);
	struct nav_snapshot *s = &g_nav.snap;
	if (recenter) {
		// Durable level: strictly increasing, never cleared.
		s->recenter_ns = ts > s->recenter_ns ? ts : s->recenter_ns + 1;
	}
	s->have = true;
	s->ts_ns = ts;
	memcpy(s->q, q, sizeof(q));
	memcpy(s->omega, omega, sizeof(omega));
	nav_mutex_unlock(&g_nav.mutex);
}

static void
set_connected(bool connected)
{
	nav_mutex_lock(&g_nav.mutex);
	g_nav.snap.connected = connected;
	if (!connected) {
		g_nav.snap.have = false;
	}
	nav_mutex_unlock(&g_nav.mutex);
	g_nav.presence = connected ? (int)XRT_INPUT_PROVIDER_PRESENCE_PRESENT : (int)XRT_INPUT_PROVIDER_PRESENCE_ABSENT;
}

static void
run_stream(struct glasses_imu_backend *b)
{
	struct nav_fusion fusion;
	nav_fusion_reset(&fusion);
	bool need_recenter = true;
	float prev_q[4] = {0, 0, 0, 1};
	int64_t prev_ts = 0;

	for (;;) {
		struct glasses_imu_sample s;
		int r = b->read(b, &s, 200);
		if (r < 0) {
			return; // unplugged
		}
		if (r == 0) {
			continue; // quiet: the device reports the pose as stale, the role stays
		}

		float q[4];
		float omega[3] = {0, 0, 0};
		if (s.has_orientation) {
			q[0] = s.orientation.x, q[1] = s.orientation.y, q[2] = s.orientation.z, q[3] = s.orientation.w;
			if (prev_ts != 0 && s.timestamp_ns > prev_ts) {
				// omega (world) from dq = q * conj(prev)
				float pw = prev_q[3], px = -prev_q[0], py = -prev_q[1], pz = -prev_q[2];
				float dw = q[3] * pw - q[0] * px - q[1] * py - q[2] * pz;
				float dx = q[3] * px + q[0] * pw + q[1] * pz - q[2] * py;
				float dy = q[3] * py - q[0] * pz + q[1] * pw + q[2] * px;
				float dz = q[3] * pz + q[0] * py - q[1] * px + q[2] * pw;
				float k = (dw < 0 ? -2.0f : 2.0f) / (float)((double)(s.timestamp_ns - prev_ts) * 1e-9);
				omega[0] = dx * k, omega[1] = dy * k, omega[2] = dz * k;
			}
			memcpy(prev_q, q, sizeof(q));
			prev_ts = s.timestamp_ns;
		} else if (s.has_raw) {
			nav_fusion_update(&fusion, s.timestamp_ns, s.gyro, s.accel);
			if (!fusion.ready) {
				continue; // measuring the gyro bias (~0.6 s): no pose yet
			}
			q[0] = (float)fusion.q[1], q[1] = (float)fusion.q[2], q[2] = (float)fusion.q[3], q[3] = (float)fusion.q[0];
			for (int i = 0; i < 3; i++) {
				omega[i] = (float)fusion.omega_world[i];
			}
		} else {
			continue;
		}

		publish(q, omega, s.timestamp_ns, need_recenter);
		need_recenter = false;
	}
}

#ifdef _WIN32
static DWORD WINAPI
nav_thread(LPVOID arg)
#else
static void *
nav_thread(void *arg)
#endif
{
	(void)arg;
	bool logged_waiting = false;
	for (;;) {
		struct glasses_imu_backend *b = g_nav.source == NAV_SOURCE_SIM ? glasses_imu_sim_create()
		                                                              : glasses_imu_xreal_one_create();
		if (b == NULL) {
			if (!logged_waiting) {
				nav_log("info", "waiting for %s glasses", source_name(g_nav.source));
				logged_waiting = true;
			}
			nav_sleep_ns(1000000000LL);
			continue;
		}
		logged_waiting = false;
		nav_log("info", "%s connected: publishing the navigation pose", b->name);
		set_connected(true);
		run_stream(b);
		set_connected(false);
		b->destroy(b);
		nav_log("info", "glasses disconnected: rig released");
		nav_sleep_ns(500000000LL);
	}
#ifdef _WIN32
	return 0;
#else
	return NULL;
#endif
}

void
nav_transport_start(enum nav_source source, enum nav_rotation rotation)
{
	nav_mutex_lock(&g_nav.mutex);
	if (g_nav.started) {
		nav_mutex_unlock(&g_nav.mutex);
		return; // process-scoped: one thread for every instance
	}
	g_nav.started = true;
	g_nav.source = source;
	g_nav.rotation = rotation;
	nav_mutex_unlock(&g_nav.mutex);

	nav_log("info", "starting (source %s, rotation %s)", source_name(source),
	        rotation == NAV_ROTATION_YAW ? "yaw" : "full");
#ifdef _WIN32
	HANDLE h = CreateThread(NULL, 0, nav_thread, NULL, 0, NULL);
	if (h != NULL) {
		CloseHandle(h);
	} else {
		nav_log("error", "could not start the transport thread");
	}
#else
	pthread_t t;
	if (pthread_create(&t, NULL, nav_thread, NULL) == 0) {
		pthread_detach(t);
	} else {
		nav_log("error", "could not start the transport thread");
	}
#endif
}

void
nav_transport_snapshot(struct nav_snapshot *out)
{
	nav_mutex_lock(&g_nav.mutex);
	*out = g_nav.snap;
	nav_mutex_unlock(&g_nav.mutex);
}

enum xrt_input_provider_presence
nav_transport_presence(void)
{
	return (enum xrt_input_provider_presence)g_nav.presence;
}
