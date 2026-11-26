// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  IMU thread, 3DoF fusion, prediction and recenter. See glasses_pose.h.
 *
 * The IMU thread is the only writer. Readers (the runtime asking for eye
 * positions, the DPs asking for the present-time warp) take a short mutex and
 * copy the latest state, so contention is a handful of float copies per call.
 */

#include "glasses_pose.h"

#include "imu/imu_backend.h"

#include "math/m_imu_3dof.h"
#include "os/os_threading.h"
#include "os/os_time.h"
#include "util/u_logging.h"

#include <math.h>
#include <string.h>

//! Never extrapolate further than this past the newest sample.
#define GLASSES_MAX_PREDICT_NS (50 * 1000 * 1000)
//! A sample older than this means the IMU stalled: fall back to identity.
#define GLASSES_STALE_NS (500 * 1000 * 1000)
//! Retry opening a vanished IMU this often.
#define GLASSES_REOPEN_NS (2000LL * 1000 * 1000)

struct glasses_pose_state
{
	struct os_thread_helper oth;
	struct os_mutex lock;
	bool lock_inited;
	int refcount;

	enum glasses_imu_kind imu_kind;

	// Guarded by lock.
	enum glasses_lock_mode mode;
	bool have_sample;
	int64_t sample_ns;
	struct glasses_quat fused;     //!< Body → IMU world.
	float omega_body[3];           //!< Angular velocity, rad/s, body frame (for prediction).
	struct glasses_quat reference; //!< Recenter reference (yaw only).
	bool recenter_pending;
};

static struct glasses_pose_state g_pose;


/*
 *
 * IMU thread.
 *
 */

static void
store_sample(const struct glasses_imu_sample *s, struct m_imu_3dof *fusion)
{
	struct glasses_quat q;
	float omega[3] = {0, 0, 0};

	if (s->has_orientation) {
		q = s->orientation;
		if (s->has_raw) {
			memcpy(omega, s->gyro, sizeof(omega));
		}
	} else if (s->has_raw) {
		struct xrt_vec3 accel = {s->accel[0], s->accel[1], s->accel[2]};
		struct xrt_vec3 gyro = {s->gyro[0], s->gyro[1], s->gyro[2]};
		m_imu_3dof_update(fusion, (uint64_t)s->timestamp_ns, &accel, &gyro);
		q.x = fusion->rot.x;
		q.y = fusion->rot.y;
		q.z = fusion->rot.z;
		q.w = fusion->rot.w;
		omega[0] = s->gyro[0] - fusion->gyro_bias.value.x;
		omega[1] = s->gyro[1] - fusion->gyro_bias.value.y;
		omega[2] = s->gyro[2] - fusion->gyro_bias.value.z;
	} else {
		return;
	}

	os_mutex_lock(&g_pose.lock);
	g_pose.fused = q;
	memcpy(g_pose.omega_body, omega, sizeof(omega));
	g_pose.sample_ns = s->timestamp_ns;
	if (!g_pose.have_sample || g_pose.recenter_pending) {
		// First sample, or a recenter was requested before data arrived.
		g_pose.reference = glasses_quat_yaw_only(&q);
		g_pose.recenter_pending = false;
	}
	g_pose.have_sample = true;
	os_mutex_unlock(&g_pose.lock);
}

static void *
imu_thread(void *ptr)
{
	(void)ptr;
	struct m_imu_3dof fusion;
	// Gravity-correction window as each upstream driver tunes it (Rokid's
	// IMU wants the longer one).
	m_imu_3dof_init(&fusion, g_pose.imu_kind == GLASSES_IMU_ROKID ? M_IMU_3DOF_USE_GRAVITY_DUR_300MS
	                                                              : M_IMU_3DOF_USE_GRAVITY_DUR_20MS);

	struct glasses_imu_backend *b = NULL;
	int64_t next_open_ns = 0;

	os_thread_helper_lock(&g_pose.oth);
	while (os_thread_helper_is_running_locked(&g_pose.oth)) {
		os_thread_helper_unlock(&g_pose.oth);

		if (b == NULL) {
			int64_t now = os_monotonic_get_ns();
			if (now >= next_open_ns) {
				b = glasses_imu_open(g_pose.imu_kind);
				next_open_ns = now + GLASSES_REOPEN_NS;
				if (b != NULL) {
					U_LOG_I("glasses: IMU backend '%s' running", b->name);
					m_imu_3dof_reset(&fusion);
				}
			}
			if (b == NULL) {
				os_nanosleep(100 * 1000 * 1000);
			}
		} else {
			struct glasses_imu_sample s;
			memset(&s, 0, sizeof(s));
			int r = b->read(b, &s, 100);
			if (r > 0) {
				store_sample(&s, &fusion);
			} else if (r < 0) {
				U_LOG_W("glasses: IMU backend '%s' lost — head-locked until it returns", b->name);
				b->destroy(b);
				b = NULL;
				os_mutex_lock(&g_pose.lock);
				g_pose.have_sample = false;
				os_mutex_unlock(&g_pose.lock);
			}
		}

		os_thread_helper_lock(&g_pose.oth);
	}
	os_thread_helper_unlock(&g_pose.oth);

	if (b != NULL) {
		b->destroy(b);
	}
	m_imu_3dof_close(&fusion);
	return NULL;
}


/*
 *
 * Public API.
 *
 */

void
glasses_pose_start(enum glasses_imu_kind imu, enum glasses_lock_mode mode)
{
	if (!g_pose.lock_inited) {
		os_mutex_init(&g_pose.lock);
		g_pose.lock_inited = true;
		g_pose.reference = glasses_quat_identity();
		g_pose.fused = glasses_quat_identity();
	}

	os_mutex_lock(&g_pose.lock);
	int prev = g_pose.refcount++;
	g_pose.mode = (imu == GLASSES_IMU_NONE) ? GLASSES_LOCK_HEAD : mode;
	os_mutex_unlock(&g_pose.lock);

	if (prev != 0 || imu == GLASSES_IMU_NONE) {
		return;
	}

	g_pose.imu_kind = imu;
	os_thread_helper_init(&g_pose.oth);
	if (os_thread_helper_start(&g_pose.oth, imu_thread, NULL) != 0) {
		U_LOG_E("glasses: failed to start IMU thread — head-locked only");
		os_thread_helper_destroy(&g_pose.oth);
		g_pose.imu_kind = GLASSES_IMU_NONE;
		return;
	}
	os_thread_helper_name(&g_pose.oth, "glasses-imu");
}

void
glasses_pose_stop(void)
{
	if (!g_pose.lock_inited) {
		return;
	}
	os_mutex_lock(&g_pose.lock);
	int left = (g_pose.refcount > 0) ? --g_pose.refcount : 0;
	os_mutex_unlock(&g_pose.lock);

	if (left == 0 && g_pose.imu_kind != GLASSES_IMU_NONE) {
		os_thread_helper_destroy(&g_pose.oth); // signals stop and joins
		g_pose.imu_kind = GLASSES_IMU_NONE;
		os_mutex_lock(&g_pose.lock);
		g_pose.have_sample = false;
		os_mutex_unlock(&g_pose.lock);
	}
}

void
glasses_pose_set_mode(enum glasses_lock_mode mode)
{
	if (!g_pose.lock_inited) {
		return;
	}
	os_mutex_lock(&g_pose.lock);
	if (mode == GLASSES_LOCK_WORLD && g_pose.imu_kind == GLASSES_IMU_NONE) {
		mode = GLASSES_LOCK_HEAD; // no IMU, nothing to pin the screen with
	}
	if (mode == GLASSES_LOCK_WORLD && g_pose.mode != GLASSES_LOCK_WORLD) {
		// Entering world-lock: pin the screen where the user is looking now.
		g_pose.recenter_pending = !g_pose.have_sample;
		if (g_pose.have_sample) {
			g_pose.reference = glasses_quat_yaw_only(&g_pose.fused);
		}
	}
	g_pose.mode = mode;
	os_mutex_unlock(&g_pose.lock);
}

enum glasses_lock_mode
glasses_pose_get_mode(void)
{
	if (!g_pose.lock_inited) {
		return GLASSES_LOCK_HEAD;
	}
	os_mutex_lock(&g_pose.lock);
	enum glasses_lock_mode m = g_pose.mode;
	os_mutex_unlock(&g_pose.lock);
	return m;
}

void
glasses_pose_recenter(void)
{
	if (!g_pose.lock_inited) {
		return;
	}
	os_mutex_lock(&g_pose.lock);
	if (g_pose.have_sample) {
		g_pose.reference = glasses_quat_yaw_only(&g_pose.fused);
	} else {
		g_pose.recenter_pending = true;
	}
	os_mutex_unlock(&g_pose.lock);
}

bool
glasses_pose_get(int64_t target_ns, struct glasses_quat *out)
{
	*out = glasses_quat_identity();
	if (!g_pose.lock_inited) {
		return false;
	}

	os_mutex_lock(&g_pose.lock);
	bool world = g_pose.mode == GLASSES_LOCK_WORLD;
	bool have = g_pose.have_sample;
	int64_t sample_ns = g_pose.sample_ns;
	struct glasses_quat q = g_pose.fused;
	struct glasses_quat ref = g_pose.reference;
	float w[3] = {g_pose.omega_body[0], g_pose.omega_body[1], g_pose.omega_body[2]};
	os_mutex_unlock(&g_pose.lock);

	if (!world || !have) {
		return false;
	}
	int64_t now = os_monotonic_get_ns();
	if (now - sample_ns > GLASSES_STALE_NS) {
		return false;
	}

	// Constant-angular-velocity prediction in the body frame: q · exp(ω·dt/2).
	int64_t dt_ns = target_ns - sample_ns;
	if (dt_ns > GLASSES_MAX_PREDICT_NS) {
		dt_ns = GLASSES_MAX_PREDICT_NS;
	}
	if (dt_ns > 0) {
		float dt = (float)dt_ns * 1e-9f;
		float speed = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
		if (speed > 1e-6f) {
			struct glasses_quat d = glasses_quat_from_axis_angle(w[0], w[1], w[2], speed * dt);
			q = glasses_quat_mul(&q, &d);
		}
	}

	// Screen space = IMU world with the recentred heading removed.
	struct glasses_quat ref_inv = glasses_quat_conj(&ref);
	*out = glasses_quat_mul(&ref_inv, &q);
	return true;
}
