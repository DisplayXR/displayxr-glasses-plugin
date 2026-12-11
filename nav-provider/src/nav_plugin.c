// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Entry point of the XR-glasses navigation provider:
 *         xrtInputPluginNegotiate, the vtable, and its settings.
 *
 * Settings, read only through the host iface (never getenv):
 *   SOURCE   xreal-one | sim    where the head pose comes from (sim: a scripted
 *                               yaw sweep, no glasses)
 *   ROTATION full | yaw         yaw keeps the panel's horizon level
 * `displayxr-cli input set glasses-nav SOURCE sim`, or
 * DXR_INPUT_GLASSES_NAV_SOURCE=sim in the hosting process.
 */

#include "nav.h"
#include "nav_os.h"

#include <stddef.h>
#include <string.h>

#ifdef _WIN32
#define nav_strcasecmp _stricmp
#else
#include <strings.h>
#define nav_strcasecmp strcasecmp
#endif

static const struct xrt_input_plugin_host_iface *g_host = NULL;

static const struct xrt_component_setting_desc g_settings[] = {
    {"SOURCE", XRT_COMPONENT_SETTING_TYPE_ENUM, "xreal-one",
     "xreal-one | sim - the glasses to read; sim sweeps the rig's yaw with no glasses"},
    {"ROTATION", XRT_COMPONENT_SETTING_TYPE_ENUM, "full",
     "full | yaw - full follows yaw, pitch and roll; yaw keeps the panel's horizon level"},
};

void
nav_log(const char *level, const char *fmt, ...)
{
	char line[512];
	va_list args;
	va_start(args, fmt);
	vsnprintf(line, sizeof(line), fmt, args);
	va_end(args);
	fprintf(stderr, "[glasses-nav] %s: %s\n", level, line);
#ifdef _WIN32
	char dbg[560];
	snprintf(dbg, sizeof(dbg), "[glasses-nav] %s: %s\n", level, line);
	OutputDebugStringA(dbg);
#endif
}

static bool
nav_setting(const char *key, char *buf, uint32_t cap)
{
	if (g_host == NULL ||
	    g_host->struct_size <
	        offsetof(struct xrt_input_plugin_host_iface, get_setting) + sizeof(g_host->get_setting) ||
	    g_host->get_setting == NULL) {
		return false;
	}
	return g_host->get_setting(NAV_ID, key, buf, cap) && buf[0] != '\0';
}

static enum nav_source
nav_setting_source(void)
{
	char v[32];
	if (!nav_setting("SOURCE", v, sizeof(v)) || nav_strcasecmp(v, "xreal-one") == 0) {
		return NAV_SOURCE_XREAL_ONE;
	}
	if (nav_strcasecmp(v, "sim") == 0) {
		return NAV_SOURCE_SIM;
	}
	nav_log("warn", "SOURCE='%s' is not xreal-one|sim - using xreal-one", v);
	return NAV_SOURCE_XREAL_ONE;
}

static enum nav_rotation
nav_setting_rotation(void)
{
	char v[32];
	if (!nav_setting("ROTATION", v, sizeof(v)) || nav_strcasecmp(v, "full") == 0) {
		return NAV_ROTATION_FULL;
	}
	if (nav_strcasecmp(v, "yaw") == 0) {
		return NAV_ROTATION_YAW;
	}
	nav_log("warn", "ROTATION='%s' is not full|yaw - using full", v);
	return NAV_ROTATION_FULL;
}

uint32_t
nav_describe_settings(const struct xrt_component_setting_desc **out_descs)
{
	*out_descs = g_settings;
	return (uint32_t)(sizeof(g_settings) / sizeof(g_settings[0]));
}

static xrt_result_t
nav_plugin_probe(struct xrt_input_plugin_instance **out_inst)
{
	// Succeeds whenever installed and enabled, glasses or not: the provider set
	// is fixed per process, and whether the glasses are there is presence's
	// question.
	*out_inst = NULL;
	return XRT_SUCCESS;
}

static xrt_result_t
nav_plugin_create_devices(struct xrt_input_plugin_instance *inst,
                          struct xrt_device **out_devices,
                          uint32_t max_count,
                          uint32_t *out_count)
{
	(void)inst;
	*out_count = 0;
	if (max_count < 1) {
		return XRT_ERROR_ALLOCATION;
	}
	nav_transport_start(nav_setting_source(), nav_setting_rotation());

	struct xrt_device *nav = nav_device_create();
	if (nav == NULL) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	out_devices[0] = nav; // navigation only: no controllers
	*out_count = 1;
	return XRT_SUCCESS;
}

static void
nav_plugin_destroy(struct xrt_input_plugin_instance *inst)
{
	(void)inst; // the runtime does not unload providers today
}

static enum xrt_input_provider_presence
nav_plugin_get_presence(struct xrt_input_plugin_instance *inst)
{
	(void)inst;
	return nav_transport_presence(); // maintained by the transport thread; no I/O
}

static struct xrt_input_plugin_iface g_iface = {
    .struct_size = sizeof(struct xrt_input_plugin_iface),
    .reserved_0 = 0,
    .id = NAV_ID,
    .display_name = "DisplayXR Glasses Navigation",
    .vendor = "The DisplayXR Project",
    .version = NAV_VERSION,
    .probe = nav_plugin_probe,
    .create_devices = nav_plugin_create_devices,
    .destroy = nav_plugin_destroy,
    .get_presence = nav_plugin_get_presence,
#ifdef XRT_INPUT_PLUGIN_IFACE_HAS_DESCRIBE_SETTINGS
    .describe_settings = nav_describe_settings,
#endif
};

XRT_INPUT_PLUGIN_EXPORT xrt_result_t
xrtInputPluginNegotiate(uint32_t runtime_api_version,
                        const struct xrt_input_plugin_host_iface *host,
                        struct xrt_input_plugin_iface **out_iface,
                        uint32_t *out_plugin_api_version);

XRT_INPUT_PLUGIN_EXPORT xrt_result_t
xrtInputPluginNegotiate(uint32_t runtime_api_version,
                        const struct xrt_input_plugin_host_iface *host,
                        struct xrt_input_plugin_iface **out_iface,
                        uint32_t *out_plugin_api_version)
{
	if (out_iface == NULL || out_plugin_api_version == NULL) {
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	*out_plugin_api_version = XRT_INPUT_PLUGIN_API_VERSION_CURRENT;
	if (runtime_api_version != XRT_INPUT_PLUGIN_API_VERSION_CURRENT) {
		nav_log("warn", "runtime speaks input ABI %u, this build %u - declining", runtime_api_version,
		        (unsigned)XRT_INPUT_PLUGIN_API_VERSION_CURRENT);
		return XRT_ERROR_PROBER_NOT_SUPPORTED;
	}
	g_host = host;
	*out_iface = &g_iface;
	return XRT_SUCCESS;
}
