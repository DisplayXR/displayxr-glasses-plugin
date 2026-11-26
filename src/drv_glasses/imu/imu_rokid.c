// Copyright 2023, Alex Badics
// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Rokid Air / Max IMU + display-mode backend.
 *
 * Ported from upstream Monado's `src/xrt/drivers/rokid/rokid_hmd.c` by Alex
 * Badics (BSL-1.0); packet offsets cross-checked against the same author's
 * MIT-licensed `ar-drivers` crate (src/rokid.rs). Kept from upstream: the
 * packet formats, the accel/gyro pairing rule, feeding raw SI vectors to
 * m_imu_3dof with no axis remap, and the display-mode vendor requests.
 *
 * Protocol summary (VID 0x04d2, PID 0x162f, Air and Max alike):
 *  - IMU: 64-byte packets on interrupt endpoint 0x82 of interface 2.
 *      type 17 (combined): u64 timestamp @1, accel f32[3] @9, gyro f32[3] @21
 *      type 4  (per sensor): sensor_type @1 (1 accel, 2 gyro), u64 timestamp
 *                            @9, vector f32[3] @21
 *    Accel and gyro are paired only when their device timestamps match.
 *  - Display mode, vendor control requests to the device, wIndex = 1:
 *      get: IN  bRequest 0x81, wValue 0 → mode in data[1]
 *      set: OUT bRequest 0x01, wValue = mode, data = {1}
 *    Mode 0 = same image on both eyes (2D), 1 = SBS stereo (3840x1080).
 *
 * Transport: upstream uses raw libusb. Here libusb is loaded at run time if the
 * user has it (glasses_libusb.h), which gives the IMU *and* mode switching;
 * otherwise the IMU is read through hidapi on interface 2, which works only if
 * the OS exposes that interface as HID, and mode switching is unavailable.
 *
 * NOT YET VALIDATED ON HARDWARE.
 */

#include "imu_backend.h"
#include "glasses_libusb.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#include <hidapi.h>

#include <stdlib.h>
#include <string.h>

#define ROKID_VID 0x04d2
#define ROKID_PID 0x162f
#define ROKID_INTERFACE 2
#define ROKID_INTERRUPT_IN_ENDPOINT 0x82
#define ROKID_PACKET_LEN 0x40
#define ROKID_CONTROL_TIMEOUT_MS 1000

#define ROKID_MODE_2D 0
#define ROKID_MODE_SBS 1

struct imu_rokid
{
	struct glasses_imu_backend base;

	// Exactly one transport is set.
	const struct glasses_libusb *usb;
	libusb_context *usb_ctx;
	libusb_device_handle *usb_dev;
	hid_device *hid;

	float accel[3];
	float gyro[3];
	uint64_t accel_ts;
	uint64_t gyro_ts;
	bool have_accel, have_gyro;
	int64_t last_sample_ns;
};


/*
 *
 * Packet parsing (little-endian, fixed offsets).
 *
 */

static uint64_t
rd_u64(const uint8_t *p)
{
	uint64_t v = 0;
	for (int i = 7; i >= 0; i--) {
		v = (v << 8) | p[i];
	}
	return v;
}

static void
rd_vec3(const uint8_t *p, float out[3])
{
	memcpy(out, p, 3 * sizeof(float)); // IEEE-754 binary32 LE, as on every target we build for
}

//! Returns true when a matched accel+gyro pair is ready.
static bool
parse_packet(struct imu_rokid *r, const uint8_t *buf, int size)
{
	if (size < ROKID_PACKET_LEN) {
		return false;
	}
	switch (buf[0]) {
	case 17: { // combined
		uint64_t ts = rd_u64(buf + 1);
		rd_vec3(buf + 9, r->accel);
		rd_vec3(buf + 21, r->gyro);
		r->accel_ts = r->gyro_ts = ts;
		r->have_accel = r->have_gyro = true;
		break;
	}
	case 4: { // one sensor per packet
		uint64_t ts = rd_u64(buf + 9);
		if (buf[1] == 1) {
			rd_vec3(buf + 21, r->accel);
			r->accel_ts = ts;
			r->have_accel = true;
		} else if (buf[1] == 2) {
			rd_vec3(buf + 21, r->gyro);
			r->gyro_ts = ts;
			r->have_gyro = true;
		} else {
			return false; // magnetometer etc.
		}
		break;
	}
	default: return false; // button / misc packets
	}
	return r->have_accel && r->have_gyro && r->accel_ts == r->gyro_ts;
}


/*
 *
 * Display mode (libusb transport only).
 *
 */

static int
rokid_get_mode(struct imu_rokid *r)
{
	uint8_t data[ROKID_PACKET_LEN] = {0};
	int res = r->usb->control_transfer(
	    r->usb_dev,
	    GLASSES_LIBUSB_ENDPOINT_IN | GLASSES_LIBUSB_REQUEST_TYPE_VENDOR | GLASSES_LIBUSB_RECIPIENT_DEVICE, 0x81, 0,
	    1, data, sizeof(data), ROKID_CONTROL_TIMEOUT_MS);
	return res < 2 ? -1 : data[1];
}

static bool
rokid_set_mode(struct imu_rokid *r, uint16_t mode)
{
	uint8_t data[1] = {1};
	int res = r->usb->control_transfer(
	    r->usb_dev,
	    GLASSES_LIBUSB_ENDPOINT_OUT | GLASSES_LIBUSB_REQUEST_TYPE_VENDOR | GLASSES_LIBUSB_RECIPIENT_DEVICE, 0x01,
	    mode, 1, data, sizeof(data), ROKID_CONTROL_TIMEOUT_MS);
	if (res < 0) {
		U_LOG_E("glasses rokid: set display mode %u failed: %s", mode, r->usb->strerror(res));
		return false;
	}
	return true;
}

static void
apply_mode_request(struct imu_rokid *r)
{
	if (r->usb == NULL) {
		return;
	}
	int want = glasses_imu_take_sbs_request();
	if (want < 0 || want == glasses_imu_get_sbs_state()) {
		return;
	}
	if (rokid_set_mode(r, want ? ROKID_MODE_SBS : ROKID_MODE_2D)) {
		glasses_imu_set_sbs_state(want);
		U_LOG_I("glasses rokid: display mode → %s", want ? "3D SBS" : "2D");
	}
}


/*
 *
 * Backend vtable.
 *
 */

static int
imu_rokid_read(struct glasses_imu_backend *b, struct glasses_imu_sample *out, int timeout_ms)
{
	struct imu_rokid *r = (struct imu_rokid *)b;
	apply_mode_request(r);

	uint8_t buf[ROKID_PACKET_LEN];
	int n = 0;
	if (r->usb != NULL) {
		int res = r->usb->interrupt_transfer(r->usb_dev, ROKID_INTERRUPT_IN_ENDPOINT, buf, sizeof(buf), &n,
		                                     (unsigned int)timeout_ms);
		if (res == GLASSES_LIBUSB_ERROR_TIMEOUT) {
			return 0;
		}
		if (res < 0) {
			U_LOG_W("glasses rokid: USB read failed: %s", r->usb->strerror(res));
			return -1;
		}
	} else {
		n = hid_read_timeout(r->hid, buf, sizeof(buf), timeout_ms);
		if (n < 0) {
			return -1;
		}
		if (n == 0) {
			return 0;
		}
	}

	if (!parse_packet(r, buf, n)) {
		return 0;
	}

	// Upstream timestamps fusion samples with the host clock on arrival.
	int64_t ts = os_monotonic_get_ns();
	if (ts <= r->last_sample_ns) {
		ts = r->last_sample_ns + 1;
	}
	r->last_sample_ns = ts;

	out->timestamp_ns = ts;
	out->has_raw = true;
	out->has_orientation = false;
	memcpy(out->accel, r->accel, sizeof(r->accel));
	memcpy(out->gyro, r->gyro, sizeof(r->gyro));
	return 1;
}

static void
imu_rokid_destroy(struct glasses_imu_backend *b)
{
	struct imu_rokid *r = (struct imu_rokid *)b;
	if (r->usb_dev != NULL) {
		r->usb->release_interface(r->usb_dev, ROKID_INTERFACE);
		r->usb->close(r->usb_dev);
	}
	if (r->usb_ctx != NULL) {
		r->usb->exit(r->usb_ctx);
	}
	if (r->hid != NULL) {
		hid_close(r->hid);
	}
	free(r);
}

static bool
open_libusb(struct imu_rokid *r)
{
	const struct glasses_libusb *usb = glasses_libusb_get();
	if (usb == NULL || usb->init(&r->usb_ctx) < 0) {
		return false;
	}
	r->usb = usb;
	r->usb_dev = usb->open_device_with_vid_pid(r->usb_ctx, ROKID_VID, ROKID_PID);
	if (r->usb_dev == NULL) {
		goto fail;
	}
	usb->set_auto_detach_kernel_driver(r->usb_dev, 1); // unsupported on Windows/macOS: fine
	int res = usb->claim_interface(r->usb_dev, ROKID_INTERFACE);
	if (res < 0) {
#if defined(_WIN32)
		const char *hint = " — bind it to WinUSB (e.g. Zadig) for libusb; trying hidapi";
#else
		const char *hint = " — trying hidapi";
#endif
		U_LOG_W("glasses rokid: libusb cannot claim interface %d (%s)%s", ROKID_INTERFACE, usb->strerror(res),
		        hint);
		goto fail;
	}
	return true;

fail:
	if (r->usb_dev != NULL) {
		usb->close(r->usb_dev);
		r->usb_dev = NULL;
	}
	usb->exit(r->usb_ctx);
	r->usb_ctx = NULL;
	r->usb = NULL;
	return false;
}

static bool
open_hidapi(struct imu_rokid *r)
{
	if (hid_init() != 0) {
		return false;
	}
	struct hid_device_info *list = hid_enumerate(ROKID_VID, ROKID_PID);
	for (struct hid_device_info *d = list; d != NULL && r->hid == NULL; d = d->next) {
		if (d->interface_number == ROKID_INTERFACE) {
			r->hid = hid_open_path(d->path);
		}
	}
	hid_free_enumeration(list);
	return r->hid != NULL;
}

struct glasses_imu_backend *
glasses_imu_rokid_create(void)
{
	struct imu_rokid *r = calloc(1, sizeof(*r));
	if (r == NULL) {
		return NULL;
	}
	r->base.name = "rokid";
	r->base.read = imu_rokid_read;
	r->base.destroy = imu_rokid_destroy;

	if (open_libusb(r)) {
		int mode = rokid_get_mode(r);
		glasses_imu_set_sbs_state(mode == ROKID_MODE_SBS ? 1 : (mode == ROKID_MODE_2D ? 0 : -1));
		U_LOG_I("glasses rokid: opened over libusb (display mode %d)", mode);
		return &r->base;
	}
	if (open_hidapi(r)) {
		U_LOG_I("glasses rokid: opened over hidapi (IMU only; install libusb-1.0 for 2D/3D switching)");
		return &r->base;
	}

	U_LOG_W("glasses rokid: glasses not reachable over libusb or hidapi");
	free(r);
	return NULL;
}
