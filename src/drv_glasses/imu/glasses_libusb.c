// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Run-time loader for an optional libusb-1.0. See glasses_libusb.h.
 */

#include "glasses_libusb.h"

#include "util/u_logging.h"

#include <stddef.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
typedef HMODULE lib_t;
static lib_t
lib_open(const char *name)
{
	return LoadLibraryA(name);
}
static void *
lib_sym(lib_t l, const char *name)
{
	return (void *)GetProcAddress(l, name);
}
static const char *const k_names[] = {"libusb-1.0.dll", NULL};
#else
#include <dlfcn.h>
typedef void *lib_t;
static lib_t
lib_open(const char *name)
{
	return dlopen(name, RTLD_NOW | RTLD_LOCAL);
}
static void *
lib_sym(lib_t l, const char *name)
{
	return dlsym(l, name);
}
#if defined(__APPLE__)
static const char *const k_names[] = {"libusb-1.0.0.dylib", "/opt/homebrew/lib/libusb-1.0.0.dylib",
                                      "/usr/local/lib/libusb-1.0.0.dylib", NULL};
#else
static const char *const k_names[] = {"libusb-1.0.so.0", "libusb-1.0.so", NULL};
#endif
#endif

static struct glasses_libusb g_usb;
static int g_state = 0; // 0 = not tried, 1 = loaded, -1 = unavailable

#define LOAD(field, sym)                                                                                               \
	do {                                                                                                           \
		*(void **)&g_usb.field = lib_sym(l, sym);                                                              \
		if (g_usb.field == NULL) {                                                                             \
			U_LOG_W("glasses: libusb is missing %s — not using it", sym);                                 \
			return NULL;                                                                                   \
		}                                                                                                      \
	} while (0)

const struct glasses_libusb *
glasses_libusb_get(void)
{
	if (g_state != 0) {
		return g_state > 0 ? &g_usb : NULL;
	}
	g_state = -1;

	lib_t l = NULL;
	for (int i = 0; k_names[i] != NULL && l == NULL; i++) {
		l = lib_open(k_names[i]);
	}
	if (l == NULL) {
		U_LOG_I("glasses: libusb-1.0 not installed — raw-USB glasses features unavailable");
		return NULL;
	}

	LOAD(init, "libusb_init");
	LOAD(exit, "libusb_exit");
	LOAD(open_device_with_vid_pid, "libusb_open_device_with_vid_pid");
	LOAD(close, "libusb_close");
	LOAD(set_auto_detach_kernel_driver, "libusb_set_auto_detach_kernel_driver");
	LOAD(claim_interface, "libusb_claim_interface");
	LOAD(release_interface, "libusb_release_interface");
	LOAD(control_transfer, "libusb_control_transfer");
	LOAD(interrupt_transfer, "libusb_interrupt_transfer");
	LOAD(strerror, "libusb_strerror");

	// The library stays loaded for the process lifetime.
	g_state = 1;
	U_LOG_I("glasses: using libusb-1.0 for raw-USB glasses");
	return &g_usb;
}
