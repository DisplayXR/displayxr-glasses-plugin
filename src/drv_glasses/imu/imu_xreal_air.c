// Copyright 2023-2025, Tobias Frisch
// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  XREAL Air / Air 2 / Air 2 Pro / Air 2 Ultra IMU + display-mode backend.
 *
 * Ported from upstream Monado's `src/xrt/drivers/xreal_air/` (xreal_air_hmd.c,
 * xreal_air_packet.c) and `targets/common/target_builder_xreal_air.c`, by
 * Tobias Frisch, BSL-1.0. The protocol, packet layouts, calibration handling and
 * axis conventions are kept as upstream has them; what changed is the plumbing:
 * hidapi instead of Monado's h_hid, and samples handed to glasses_pose.c (which
 * runs the same m_imu_3dof fusion) instead of an xrt_device.
 *
 * Protocol summary:
 *  - Two HID interfaces: IMU ("sensor", iface 3; Ultra: 2) and MCU ("control",
 *    iface 4; Ultra: 0).
 *  - Sensor commands: 0xAA | crc32 LE | len LE | msgid | data.
 *    Control commands: 0xFD | crc32 LE | len LE | timestamp(8) | msgid LE(2) |
 *    reserved(5) | data. The CRC32 covers len..end.
 *  - IMU start-up: START_IMU_DATA(0xAA) → GET_STATIC_ID → GET_CAL_DATA_LENGTH →
 *    CAL_DATA_GET_NEXT_SEGMENT… (a JSON blob with per-unit bias / scale /
 *    misalignment) → START_IMU_DATA(0x01) → 64-byte sample packets at ~1 kHz.
 *  - Display mode: control W_DISP_MODE with 1 = 2D (1920x1080), 3 = 3D SBS
 *    (3840x1080).
 *
 * NOT YET VALIDATED ON HARDWARE: in particular, hidapi on Windows treats the
 * first byte of a write as the report id. Upstream (hidraw) and the community
 * hidapi drivers both send the 0xAA / 0xFD head as byte 0, which is what this
 * does.
 */

#include "imu_backend.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#include <cjson/cJSON.h>
#include <hidapi.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define XREAL_AIR_VID 0x3318
#define XREAL_AIR_PID 0x0424
#define XREAL_AIR_2_PID 0x0428
#define XREAL_AIR_2_PRO_PID 0x0432
#define XREAL_AIR_2_ULTRA_PID 0x0426

#define XREAL_AIR_MSG_R_DISP_MODE 0x07
#define XREAL_AIR_MSG_W_DISP_MODE 0x08

#define XREAL_AIR_DISPLAY_MODE_2D 0x1
#define XREAL_AIR_DISPLAY_MODE_3D 0x3

#define XREAL_AIR_MSG_GET_CAL_DATA_LENGTH 0x14
#define XREAL_AIR_MSG_CAL_DATA_GET_NEXT_SEGMENT 0x15
#define XREAL_AIR_MSG_START_IMU_DATA 0x19
#define XREAL_AIR_MSG_GET_STATIC_ID 0x1A

#define SENSOR_BUFFER_SIZE 512
#define CONTROL_BUFFER_SIZE 64
#define SENSOR_HEAD 0xAA
#define CONTROL_HEAD 0xFD

#define GRAVITY_M_S2 9.8066f


/*
 *
 * Per-product HID layout (target_builder_xreal_air.c).
 *
 */

struct xreal_product
{
	uint16_t pid;
	int sensor_iface;
	int control_iface;
	uint16_t max_sensor_buffer;
};

static const struct xreal_product k_products[] = {
    {XREAL_AIR_PID, 3, 4, 64},
    {XREAL_AIR_2_PID, 3, 4, 64},
    {XREAL_AIR_2_PRO_PID, 3, 4, 64},
    {XREAL_AIR_2_ULTRA_PID, 2, 0, 512},
};


/*
 *
 * Display-mode requests from the DP (any thread) → applied on the IMU thread,
 * which owns the control interface.
 *
 */

static volatile int g_wanted_display_mode = 0; // 0 = no request
static volatile int g_current_display_mode = 0; // 0 = unknown

void
glasses_imu_request_sbs(bool sbs)
{
	g_wanted_display_mode = sbs ? XREAL_AIR_DISPLAY_MODE_3D : XREAL_AIR_DISPLAY_MODE_2D;
}

int
glasses_imu_get_sbs_state(void)
{
	int m = g_current_display_mode;
	return m == XREAL_AIR_DISPLAY_MODE_3D ? 1 : (m == XREAL_AIR_DISPLAY_MODE_2D ? 0 : -1);
}


/*
 *
 * Backend state.
 *
 */

struct xreal_calibration
{
	float accel_bias[3];
	struct glasses_quat accel_q_gyro;
	float gyro_bias[3];
	struct glasses_quat gyro_q_mag;
	float scale_accel[3];
	float scale_gyro[3];
};

struct imu_xreal
{
	struct glasses_imu_backend base;
	hid_device *sensor;
	hid_device *control;
	uint16_t max_sensor_buffer;

	struct xreal_calibration cal;
	bool cal_valid;
	char *cal_buffer;
	uint32_t cal_len;
	uint32_t cal_pos;
	uint32_t static_id;

	uint64_t last_tick;
	int64_t last_sample_ns;
	int64_t next_start_request_ns;
};


/*
 *
 * CRC32 (standard reflected 0xEDB88320, as upstream's table).
 *
 */

static uint32_t
crc32_checksum(const uint8_t *buf, uint32_t len)
{
	static uint32_t table[256];
	static bool init = false;
	if (!init) {
		for (uint32_t i = 0; i < 256; i++) {
			uint32_t c = i;
			for (int k = 0; k < 8; k++) {
				c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
			}
			table[i] = c;
		}
		init = true;
	}
	uint32_t crc = 0xFFFFFFFFu;
	for (uint32_t i = 0; i < len; i++) {
		crc = (crc >> 8) ^ table[(crc ^ buf[i]) & 0xFFu];
	}
	return ~crc;
}


/*
 *
 * Commands.
 *
 */

static bool
send_sensor(struct imu_xreal *x, uint8_t msgid, const uint8_t *data, uint8_t len)
{
	uint8_t payload[SENSOR_BUFFER_SIZE] = {0};
	const uint16_t packet_len = 3 + len;
	const uint16_t payload_len = 5 + packet_len;

	payload[0] = SENSOR_HEAD;
	payload[5] = (uint8_t)(packet_len & 0xFFu);
	payload[6] = (uint8_t)((packet_len >> 8u) & 0xFFu);
	payload[7] = msgid;
	if (len > 0) {
		memcpy(payload + 8, data, len);
	}
	const uint32_t crc = crc32_checksum(payload + 5, packet_len);
	payload[1] = (uint8_t)(crc & 0xFFu);
	payload[2] = (uint8_t)((crc >> 8u) & 0xFFu);
	payload[3] = (uint8_t)((crc >> 16u) & 0xFFu);
	payload[4] = (uint8_t)((crc >> 24u) & 0xFFu);

	return hid_write(x->sensor, payload, payload_len) >= 0;
}

static bool
send_control(struct imu_xreal *x, uint16_t msgid, const uint8_t *data, uint8_t len)
{
	uint8_t payload[CONTROL_BUFFER_SIZE] = {0};
	const uint16_t packet_len = 17 + len;
	const uint16_t payload_len = 5 + packet_len;

	payload[0] = CONTROL_HEAD;
	payload[5] = (uint8_t)(packet_len & 0xFFu);
	payload[6] = (uint8_t)((packet_len >> 8u) & 0xFFu);
	// payload[7..14] timestamp = 0
	payload[15] = (uint8_t)(msgid & 0xFFu);
	payload[16] = (uint8_t)((msgid >> 8u) & 0xFFu);
	// payload[17..21] reserved = 0
	if (len > 0) {
		memcpy(payload + 22, data, len);
	}
	const uint32_t crc = crc32_checksum(payload + 5, packet_len);
	payload[1] = (uint8_t)(crc & 0xFFu);
	payload[2] = (uint8_t)((crc >> 8u) & 0xFFu);
	payload[3] = (uint8_t)((crc >> 16u) & 0xFFu);
	payload[4] = (uint8_t)((crc >> 24u) & 0xFFu);

	return hid_write(x->control, payload, payload_len) >= 0;
}

static void
request_start_imu(struct imu_xreal *x, uint8_t state)
{
	if (!send_sensor(x, XREAL_AIR_MSG_START_IMU_DATA, &state, 1)) {
		U_LOG_E("glasses xreal: failed to send START_IMU_DATA(0x%02x)", state);
	}
}


/*
 *
 * Little-endian readers (xreal_air_packet.c).
 *
 */

static int16_t
rd_i16(const uint8_t **b)
{
	int16_t v = (int16_t)((*b)[0] | ((*b)[1] << 8));
	*b += 2;
	return v;
}

static int32_t
rd_i24(const uint8_t **b)
{
	int32_t v = (int32_t)((uint32_t)(*b)[0] | ((uint32_t)(*b)[1] << 8) | ((uint32_t)(*b)[2] << 16));
	if ((*b)[2] & 0x80u) {
		v |= (int32_t)0xFF000000u; // sign-extend
	}
	*b += 3;
	return v;
}

static int32_t
rd_i32(const uint8_t **b)
{
	int32_t v = (int32_t)((uint32_t)(*b)[0] | ((uint32_t)(*b)[1] << 8) | ((uint32_t)(*b)[2] << 16) |
	                      ((uint32_t)(*b)[3] << 24));
	*b += 4;
	return v;
}

static uint64_t
rd_u64(const uint8_t **b)
{
	uint64_t v = 0;
	for (int i = 7; i >= 0; i--) {
		v = (v << 8) | (*b)[i];
	}
	*b += 8;
	return v;
}

static uint32_t
le_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}


/*
 *
 * Calibration JSON (xreal_air_packet.c).
 *
 */

static void
json_vec3(cJSON *o, const char *name, float out[3])
{
	cJSON *a = cJSON_GetObjectItem(o, name);
	if (a == NULL || !cJSON_IsArray(a) || cJSON_GetArraySize(a) != 3) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		out[i] = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(a, i));
	}
}

static void
json_quat(cJSON *o, const char *name, struct glasses_quat *out)
{
	cJSON *a = cJSON_GetObjectItem(o, name);
	if (a == NULL || !cJSON_IsArray(a) || cJSON_GetArraySize(a) != 4) {
		return;
	}
	out->x = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(a, 0));
	out->y = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(a, 1));
	out->z = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(a, 2));
	out->w = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(a, 3));
}

static bool
parse_calibration(struct xreal_calibration *cal, const char *buf, size_t size)
{
	bool ok = false;
	cJSON *root = cJSON_ParseWithLength(buf, size);
	cJSON *imu = cJSON_GetObjectItem(root, "IMU");
	cJSON *dev1 = imu ? cJSON_GetObjectItem(imu, "device_1") : NULL;
	if (dev1 != NULL) {
		json_vec3(dev1, "accel_bias", cal->accel_bias);
		json_quat(dev1, "accel_q_gyro", &cal->accel_q_gyro);
		json_vec3(dev1, "gyro_bias", cal->gyro_bias);
		json_quat(dev1, "gyro_q_mag", &cal->gyro_q_mag);
		json_vec3(dev1, "scale_accel", cal->scale_accel);
		json_vec3(dev1, "scale_gyro", cal->scale_gyro);
		ok = true;
	}
	cJSON_Delete(root);
	return ok;
}

static void
calibration_defaults(struct xreal_calibration *cal)
{
	memset(cal, 0, sizeof(*cal));
	cal->accel_q_gyro = glasses_quat_identity();
	cal->gyro_q_mag = glasses_quat_identity();
	for (int i = 0; i < 3; i++) {
		cal->scale_accel[i] = 1.0f;
		cal->scale_gyro[i] = 1.0f;
	}
}


/*
 *
 * Sensor control-data state machine (handle_sensor_control_*).
 *
 */

static void
handle_control_data(struct imu_xreal *x, const uint8_t *buf, int size)
{
	if (size < 8) {
		return;
	}
	// 0xAA | crc(4) | len(2) | msgid | data…
	const uint8_t msgid = buf[7];
	const uint8_t *data = buf + 8;
	const uint32_t data_room = (uint32_t)size - 8;

	switch (msgid) {
	case XREAL_AIR_MSG_START_IMU_DATA:
		if (x->static_id == 0) {
			send_sensor(x, XREAL_AIR_MSG_GET_STATIC_ID, NULL, 0);
		} else if (!x->cal_valid && x->cal_len == 0) {
			send_sensor(x, XREAL_AIR_MSG_GET_CAL_DATA_LENGTH, NULL, 0);
		}
		break;

	case XREAL_AIR_MSG_GET_STATIC_ID:
		x->static_id = le_u32(data);
		if (!x->cal_valid && x->cal_len == 0) {
			send_sensor(x, XREAL_AIR_MSG_GET_CAL_DATA_LENGTH, NULL, 0);
		}
		break;

	case XREAL_AIR_MSG_GET_CAL_DATA_LENGTH:
		x->cal_len = le_u32(data);
		x->cal_valid = false;
		free(x->cal_buffer);
		x->cal_buffer = NULL;
		x->cal_pos = 0;
		if (x->cal_len > 0 && x->cal_len < (1u << 20)) {
			x->cal_buffer = calloc(1, x->cal_len);
		}
		if (x->cal_buffer != NULL) {
			send_sensor(x, XREAL_AIR_MSG_CAL_DATA_GET_NEXT_SEGMENT, NULL, 0);
		}
		break;

	case XREAL_AIR_MSG_CAL_DATA_GET_NEXT_SEGMENT: {
		if (x->cal_valid) {
			break;
		}
		if (x->cal_buffer == NULL || x->cal_len == 0) {
			send_sensor(x, XREAL_AIR_MSG_GET_CAL_DATA_LENGTH, NULL, 0);
			break;
		}
		uint32_t seg = (x->max_sensor_buffer < SENSOR_BUFFER_SIZE ? x->max_sensor_buffer : SENSOR_BUFFER_SIZE) - 8;
		if (seg > data_room) {
			seg = data_room;
		}
		uint32_t remaining = x->cal_len - x->cal_pos;
		uint32_t next = remaining > seg ? seg : remaining;
		memcpy(x->cal_buffer + x->cal_pos, data, next);
		x->cal_pos += next;

		if (x->cal_pos == x->cal_len) {
			if (parse_calibration(&x->cal, x->cal_buffer, x->cal_len)) {
				x->cal_valid = true;
				U_LOG_I("glasses xreal: per-unit IMU calibration loaded (%u bytes, static id 0x%08x)",
				        x->cal_len, x->static_id);
				request_start_imu(x, 0x01); // switch to the IMU sample stream
			} else {
				U_LOG_E("glasses xreal: failed to parse IMU calibration JSON");
			}
			free(x->cal_buffer);
			x->cal_buffer = NULL;
			x->cal_len = 0;
			x->cal_pos = 0;
		} else {
			send_sensor(x, XREAL_AIR_MSG_CAL_DATA_GET_NEXT_SEGMENT, NULL, 0);
		}
		break;
	}
	default: break;
	}
}


/*
 *
 * Samples (read_sample_and_apply_calibration).
 *
 */

static void
pre_biased(float v[3])
{
	const float y = v[1];
	v[0] = -v[0];
	v[1] = -v[2];
	v[2] = -y;
}

static void
post_biased(float v[3])
{
	v[1] = -v[1];
	v[2] = -v[2];
}

static bool
parse_sample(struct imu_xreal *x, const uint8_t *buf, int size, uint64_t *out_tick, float accel[3], float gyro[3])
{
	if (size < 64 || buf[0] != 1) {
		return false;
	}
	const uint8_t *b = buf + 2; // header
	(void)rd_i16(&b);           // temperature
	*out_tick = rd_u64(&b);

	// One read per statement: the evaluation order of initializer-list
	// expressions is unspecified in C, so `{rd(&b), rd(&b), rd(&b)}` could
	// scramble the axes.
	int32_t g[3], a[3];
	const int16_t gyro_mul = rd_i16(&b);
	const int32_t gyro_div = rd_i32(&b);
	g[0] = rd_i24(&b);
	g[1] = rd_i24(&b);
	g[2] = rd_i24(&b);
	const int16_t accel_mul = rd_i16(&b);
	const int32_t accel_div = rd_i32(&b);
	a[0] = rd_i24(&b);
	a[1] = rd_i24(&b);
	a[2] = rd_i24(&b);
	if (gyro_div == 0 || accel_div == 0) {
		return false;
	}

	const float gf = (float)gyro_mul / (float)gyro_div;
	const float af = (float)accel_mul / (float)accel_div;
	struct glasses_vec3 gv = {(float)g[0] * gf, (float)g[1] * gf, (float)g[2] * gf};
	float av[3] = {(float)a[0] * af, (float)a[1] * af, (float)a[2] * af};

	// Gyro misalignment into the accelerometer frame.
	gv = glasses_quat_rotate(&x->cal.accel_q_gyro, gv);
	float gy[3] = {gv.x, gv.y, gv.z};

	for (int i = 0; i < 3; i++) {
		av[i] *= GRAVITY_M_S2;              // g → m/s²
		gy[i] *= (float)(M_PI / 180.0);     // deg/s → rad/s
	}

	pre_biased(av);
	pre_biased(gy);
	for (int i = 0; i < 3; i++) {
		av[i] = (av[i] - x->cal.accel_bias[i]) * x->cal.scale_accel[i];
		gy[i] = (gy[i] - x->cal.gyro_bias[i]) * x->cal.scale_gyro[i];
	}
	post_biased(av);
	post_biased(gy);

	memcpy(accel, av, sizeof(av));
	memcpy(gyro, gy, sizeof(gy));
	return true;
}


/*
 *
 * Backend vtable.
 *
 */

static int
poll_control(struct imu_xreal *x)
{
	uint8_t buf[CONTROL_BUFFER_SIZE];
	for (int i = 0; i < 8; i++) {
		int n = hid_read_timeout(x->control, buf, sizeof(buf), 0);
		if (n < 0) {
			return -1;
		}
		if (n == 0) {
			break;
		}
		// 0xFD | crc(4) | len(2) | timestamp(8) | action(2) | reserved(5) | data(42)
		if (n >= 24) {
			const uint16_t action = (uint16_t)(buf[15] | (buf[16] << 8));
			if (action == XREAL_AIR_MSG_R_DISP_MODE && buf[22] == 0) {
				g_current_display_mode = buf[23];
			}
		}
	}

	int wanted = g_wanted_display_mode;
	if (wanted != 0 && wanted != g_current_display_mode) {
		uint8_t mode = (uint8_t)wanted;
		if (send_control(x, XREAL_AIR_MSG_W_DISP_MODE, &mode, 1)) {
			g_current_display_mode = wanted;
			U_LOG_I("glasses xreal: display mode → %s", wanted == XREAL_AIR_DISPLAY_MODE_3D ? "3D SBS" : "2D");
		}
		g_wanted_display_mode = 0;
	}
	return 0;
}

static int
imu_xreal_read(struct glasses_imu_backend *b, struct glasses_imu_sample *out, int timeout_ms)
{
	struct imu_xreal *x = (struct imu_xreal *)b;

	if (x->control != NULL && poll_control(x) < 0) {
		return -1;
	}

	uint8_t buf[SENSOR_BUFFER_SIZE];
	size_t want = x->max_sensor_buffer < SENSOR_BUFFER_SIZE ? x->max_sensor_buffer : SENSOR_BUFFER_SIZE;
	int n = hid_read_timeout(x->sensor, buf, want, timeout_ms);
	if (n < 0) {
		return -1;
	}
	int64_t now = os_monotonic_get_ns();
	if (n == 0) {
		// Nothing streaming yet: nudge the handshake again (upstream does
		// this on every packet until calibration is valid).
		if (!x->cal_valid && now >= x->next_start_request_ns) {
			request_start_imu(x, 0xAA);
			x->next_start_request_ns = now + 500LL * 1000 * 1000;
		}
		return 0;
	}

	if (buf[0] == SENSOR_HEAD) {
		handle_control_data(x, buf, n);
		return 0;
	}

	uint64_t tick = 0;
	float accel[3], gyro[3];
	if (!x->cal_valid) {
		if (now >= x->next_start_request_ns) {
			request_start_imu(x, 0xAA);
			x->next_start_request_ns = now + 500LL * 1000 * 1000;
		}
		return 0;
	}
	if (!parse_sample(x, buf, n, &tick, accel, gyro)) {
		return 0;
	}

	// Timestamps as upstream: back-date "now" by the device's inter-sample
	// delta (24-bit rollover-safe), and never go backwards.
	uint32_t delta = (uint32_t)tick - (uint32_t)x->last_tick;
	if (delta > 0xFFFFFFu) {
		delta += 0x1000000u;
	}
	bool first = x->last_sample_ns == 0;
	x->last_tick = tick;
	if (!first && delta >= 1000000000u) {
		// > 1 s between samples: something is wrong, drop it (upstream).
		return 0;
	}
	int64_t ts = now - (int64_t)delta;
	if (ts <= x->last_sample_ns) {
		ts = x->last_sample_ns + 1;
	}
	x->last_sample_ns = ts;

	out->timestamp_ns = ts;
	out->has_raw = true;
	out->has_orientation = false;
	memcpy(out->accel, accel, sizeof(accel));
	memcpy(out->gyro, gyro, sizeof(gyro));
	return 1;
}

static void
imu_xreal_destroy(struct glasses_imu_backend *b)
{
	struct imu_xreal *x = (struct imu_xreal *)b;
	if (x->sensor != NULL) {
		hid_close(x->sensor);
	}
	if (x->control != NULL) {
		hid_close(x->control);
	}
	free(x->cal_buffer);
	free(x);
}

static hid_device *
open_iface(uint16_t pid, int iface)
{
	hid_device *dev = NULL;
	struct hid_device_info *list = hid_enumerate(XREAL_AIR_VID, pid);
	for (struct hid_device_info *d = list; d != NULL; d = d->next) {
		if (d->interface_number == iface) {
			dev = hid_open_path(d->path);
			break;
		}
	}
	hid_free_enumeration(list);
	return dev;
}

struct glasses_imu_backend *
glasses_imu_xreal_air_create(void)
{
	if (hid_init() != 0) {
		return NULL;
	}

	for (size_t i = 0; i < sizeof(k_products) / sizeof(k_products[0]); i++) {
		const struct xreal_product *p = &k_products[i];
		hid_device *sensor = open_iface(p->pid, p->sensor_iface);
		if (sensor == NULL) {
			continue;
		}
		hid_device *control = open_iface(p->pid, p->control_iface);
		if (control == NULL) {
			U_LOG_W("glasses xreal: control interface %d not available — no display-mode switching",
			        p->control_iface);
		}

		struct imu_xreal *x = calloc(1, sizeof(*x));
		if (x == NULL) {
			hid_close(sensor);
			if (control != NULL) {
				hid_close(control);
			}
			return NULL;
		}
		x->base.name = "xreal-air";
		x->base.read = imu_xreal_read;
		x->base.destroy = imu_xreal_destroy;
		x->sensor = sensor;
		x->control = control;
		x->max_sensor_buffer = p->max_sensor_buffer;
		calibration_defaults(&x->cal);

		// Kick off the handshake and ask for the current display mode.
		request_start_imu(x, 0xAA);
		x->next_start_request_ns = os_monotonic_get_ns() + 500LL * 1000 * 1000;
		if (control != NULL) {
			send_control(x, XREAL_AIR_MSG_R_DISP_MODE, NULL, 0);
		}
		U_LOG_I("glasses xreal: opened %04x:%04x (sensor iface %d, control iface %d)", XREAL_AIR_VID, p->pid,
		        p->sensor_iface, p->control_iface);
		return &x->base;
	}

	return NULL;
}
