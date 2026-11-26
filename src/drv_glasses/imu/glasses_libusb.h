// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Optional, run-time-loaded libusb-1.0 (for glasses that talk raw USB
 *         rather than HID, e.g. Rokid's interrupt endpoint and vendor control
 *         requests).
 *
 * libusb is LGPL-2.1 and not part of this build. If the user has it installed
 * (`libusb-1.0.dll` next to the runtime or on PATH; `libusb-1.0.so.0` /
 * `libusb-1.0.0.dylib` on POSIX), it is loaded on first use; otherwise every
 * caller falls back (hidapi, or no feature). Only the stable libusb-1.0 C ABI
 * entry points below are used, declared here by hand. On Windows the device
 * interface must be bound to WinUSB (e.g. with Zadig) for libusb to claim it.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define GLASSES_LIBUSB_CALL __stdcall
#else
#define GLASSES_LIBUSB_CALL
#endif

typedef struct libusb_context libusb_context;
typedef struct libusb_device_handle libusb_device_handle;

#define GLASSES_LIBUSB_ENDPOINT_IN 0x80
#define GLASSES_LIBUSB_ENDPOINT_OUT 0x00
#define GLASSES_LIBUSB_REQUEST_TYPE_VENDOR (0x02 << 5)
#define GLASSES_LIBUSB_RECIPIENT_DEVICE 0x00
#define GLASSES_LIBUSB_ERROR_TIMEOUT (-7)

struct glasses_libusb
{
	int(GLASSES_LIBUSB_CALL *init)(libusb_context **ctx);
	void(GLASSES_LIBUSB_CALL *exit)(libusb_context *ctx);
	libusb_device_handle *(GLASSES_LIBUSB_CALL *open_device_with_vid_pid)(libusb_context *ctx,
	                                                                     uint16_t vid,
	                                                                     uint16_t pid);
	void(GLASSES_LIBUSB_CALL *close)(libusb_device_handle *h);
	int(GLASSES_LIBUSB_CALL *set_auto_detach_kernel_driver)(libusb_device_handle *h, int enable);
	int(GLASSES_LIBUSB_CALL *claim_interface)(libusb_device_handle *h, int iface);
	int(GLASSES_LIBUSB_CALL *release_interface)(libusb_device_handle *h, int iface);
	int(GLASSES_LIBUSB_CALL *control_transfer)(libusb_device_handle *h,
	                                           uint8_t request_type,
	                                           uint8_t request,
	                                           uint16_t value,
	                                           uint16_t index,
	                                           unsigned char *data,
	                                           uint16_t length,
	                                           unsigned int timeout_ms);
	int(GLASSES_LIBUSB_CALL *interrupt_transfer)(libusb_device_handle *h,
	                                             unsigned char endpoint,
	                                             unsigned char *data,
	                                             int length,
	                                             int *transferred,
	                                             unsigned int timeout_ms);
	const char *(GLASSES_LIBUSB_CALL *strerror)(int code);
};

//! The loaded library, or NULL if libusb-1.0 is not available. Loaded once.
const struct glasses_libusb *
glasses_libusb_get(void);

#ifdef __cplusplus
}
#endif
