// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  D3D11 display processor for XR glasses: SBS repack + per-eye
 *         homography warp.
 *
 * Output layout (target = the glasses monitor, fullscreen):
 *  - 3840x1080 (SBS): left half = left eye, right half = right eye.
 *  - 1920x1080 (glasses in 2D mode): one image, warped for the eye midpoint.
 *
 * Each output pixel's panel uv goes through the eye's homography to
 * virtual-screen uv, which is exactly the uv of the Kooima-rendered view tile.
 * Pixels whose ray misses the virtual screen are black (see-through on the
 * glasses' additive optics). Head-locked mode gives an identity homography,
 * so this degenerates to a plain SBS repack.
 *
 * The output transform covers the whole panel, so the weave scope is SCANOUT:
 * hosted apps go fullscreen on the glasses and windowed apps go through the
 * shell / service compositor.
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"
#include "imu/imu_backend.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_d3d11.h"
#include "xrt/xrt_plugin.h" // struct xrt_screen_binding

#include "os/os_time.h"
#include "util/u_logging.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>

#include <cstdlib>
#include <cstring>


#include "glasses_hlsl.h" // k_glasses_vs_hlsl / k_glasses_ps_hlsl, shared with the D3D12 DP

struct glasses_dp_d3d11
{
	struct xrt_display_processor_d3d11 base;
	ID3D11VertexShader *vs;
	ID3D11PixelShader *ps;
	ID3D11SamplerState *sampler;
	ID3D11Buffer *warp_cb;
	//! Made by the per-screen factory: one segment of a window shared with
	//! other screens' DPs, so output stays inside the canvas.
	bool per_screen;
};

static inline struct glasses_dp_d3d11 *
glasses_dp(struct xrt_display_processor_d3d11 *xdp)
{
	return reinterpret_cast<struct glasses_dp_d3d11 *>(xdp);
}


/*
 *
 * Vtable methods.
 *
 */

static void
glasses_dp_d3d11_process_atlas(struct xrt_display_processor_d3d11 *xdp,
                               void *d3d11_context,
                               void *atlas_srv,
                               uint32_t view_width,
                               uint32_t view_height,
                               uint32_t tile_columns,
                               uint32_t tile_rows,
                               uint32_t format,
                               uint32_t target_width,
                               uint32_t target_height,
                               int32_t canvas_offset_x,
                               int32_t canvas_offset_y,
                               uint32_t canvas_width,
                               uint32_t canvas_height)
{
	(void)view_width;
	(void)view_height;
	(void)format;
	struct glasses_dp_d3d11 *dp = glasses_dp(xdp);
	ID3D11DeviceContext *ctx = static_cast<ID3D11DeviceContext *>(d3d11_context);
	ID3D11ShaderResourceView *srv = static_cast<ID3D11ShaderResourceView *>(atlas_srv);
	if (ctx == nullptr || srv == nullptr) {
		return;
	}

	// The primary DP has SCANOUT scope: the canvas is the whole panel. A
	// windowed canvas cannot be shown correctly on SBS glasses (each eye sees
	// half the window), so it is drawn panel-wide like any other frame.
	// A per-screen DP shares the back buffer with other screens' DPs: it must
	// draw only its segment (viewport AND scissor = canvas) and never clear.
	int32_t ox = 0, oy = 0;
	uint32_t w = target_width, h = target_height;
	if (dp->per_screen && canvas_width > 0 && canvas_height > 0) {
		ox = canvas_offset_x;
		oy = canvas_offset_y;
		w = canvas_width;
		h = canvas_height;
	}

	glasses_settings_poll();

	// The SBS-or-mono decision follows the drawn area, so a segment that is
	// the whole glasses monitor (3840x1080) is split per eye like the panel.
	struct glasses_warp_constants cb;
	glasses_dp_compute_warp(tile_columns * tile_rows, tile_columns, tile_rows, w, h, &cb);
	if (dp->per_screen && g_glasses.have_monitor && g_glasses.monitor_width > 0 &&
	    (w * 100 < g_glasses.monitor_width * 98 || h * 100 < g_glasses.monitor_height * 98)) {
		// Only part of the window is on the glasses. SBS glasses split their
		// signal per eye, so a partial segment lands in one eye's half and can
		// never fuse. Draw black there instead (see-through on the glasses'
		// additive optics): zero homographies make every pixel miss the screen.
		memset(cb.h, 0, sizeof(cb.h));
	}
	ctx->UpdateSubresource(dp->warp_cb, 0, nullptr, &cb, 0, 0);

	D3D11_VIEWPORT vp = {};
	vp.TopLeftX = (float)ox;
	vp.TopLeftY = (float)oy;
	vp.Width = (float)w;
	vp.Height = (float)h;
	vp.MaxDepth = 1.0f;
	ctx->RSSetViewports(1, &vp);
	if (dp->per_screen) {
		D3D11_RECT sc = {ox, oy, ox + (LONG)w, oy + (LONG)h};
		ctx->RSSetScissorRects(1, &sc);
	}

	ctx->VSSetShader(dp->vs, nullptr, 0);
	ctx->PSSetShader(dp->ps, nullptr, 0);
	ctx->PSSetSamplers(0, 1, &dp->sampler);
	ctx->PSSetShaderResources(0, 1, &srv);
	ctx->PSSetConstantBuffers(0, 1, &dp->warp_cb);
	ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
	ctx->IASetInputLayout(nullptr);
	ctx->Draw(4, 0);

	ID3D11ShaderResourceView *null_srv = nullptr;
	ctx->PSSetShaderResources(0, 1, &null_srv);
}

static bool
glasses_dp_d3d11_get_predicted_eye_positions(struct xrt_display_processor_d3d11 *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	int64_t target = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	glasses_dp_fill_eye_positions(target, out);
	return true;
}

#ifdef XRT_DP_D3D11_HAS_EYE_POSITIONS_AT
static bool
glasses_dp_d3d11_get_eye_positions_at(struct xrt_display_processor_d3d11 *xdp,
                                      int64_t target_ns,
                                      struct xrt_eye_positions *out)
{
	(void)xdp;
	glasses_dp_fill_eye_positions(target_ns, out);
	return true;
}
#endif

static bool
glasses_dp_d3d11_get_display_dimensions(struct xrt_display_processor_d3d11 *xdp,
                                        float *out_width_m,
                                        float *out_height_m)
{
	(void)xdp;
	*out_width_m = g_glasses.geometry.width_m;
	*out_height_m = g_glasses.geometry.height_m;
	return true;
}

#ifdef XRT_DP_D3D11_HAS_SCANOUT_CAPS
static bool
glasses_dp_d3d11_get_scanout_caps(struct xrt_display_processor_d3d11 *xdp, struct xrt_dp_scanout_caps *out_caps)
{
	(void)xdp;
	if (out_caps == nullptr || out_caps->struct_size < XRT_DP_SCANOUT_CAPS_SIZE_V1) {
		return false;
	}
	out_caps->weave_scope = static_cast<uint32_t>(XRT_DP_WEAVE_SCOPE_SCANOUT);
	for (size_t i = 0; i < sizeof(out_caps->reserved) / sizeof(out_caps->reserved[0]); i++) {
		out_caps->reserved[i] = 0;
	}
	return true;
}
#endif

static bool
glasses_dp_d3d11_is_alpha_native(struct xrt_display_processor_d3d11 *xdp)
{
	(void)xdp;
	return true;
}

/*!
 * The runtime's 2D/3D request. The glasses stay in SBS for the whole session
 * (2D is drawn into both halves) so the monitor timing never changes under a
 * live swapchain; only an explicit request leaves SBS.
 */
static bool
glasses_dp_d3d11_request_display_mode(struct xrt_display_processor_d3d11 *xdp, bool enable_3d)
{
	(void)xdp;
	if (enable_3d) {
		glasses_imu_request_sbs(true);
	}
	return true;
}

static bool
glasses_dp_d3d11_get_hardware_3d_state(struct xrt_display_processor_d3d11 *xdp, bool *out_is_3d)
{
	(void)xdp;
	int s = glasses_imu_get_sbs_state();
	if (s < 0) {
		return false; // unknown: no control channel to these glasses
	}
	*out_is_3d = s == 1;
	return true;
}

static void
glasses_dp_d3d11_destroy(struct xrt_display_processor_d3d11 *xdp)
{
	struct glasses_dp_d3d11 *dp = glasses_dp(xdp);
	if (dp->per_screen) {
		glasses_pose_stop(); // drop this DP's reference on the head-pose source
	}
	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(false);
	}
	if (dp->vs) {
		dp->vs->Release();
	}
	if (dp->ps) {
		dp->ps->Release();
	}
	if (dp->sampler) {
		dp->sampler->Release();
	}
	if (dp->warp_cb) {
		dp->warp_cb->Release();
	}
	free(dp);
}


/*
 *
 * Factory.
 *
 */

static HRESULT
compile_shader(const char *src, const char *target, ID3DBlob **out_blob)
{
	ID3DBlob *err = nullptr;
	HRESULT hr = D3DCompile(src, strlen(src), nullptr, nullptr, nullptr, "main", target, 0, 0, out_blob, &err);
	if (FAILED(hr) && err != nullptr) {
		U_LOG_E("glasses D3D11: shader compile error: %s", static_cast<const char *>(err->GetBufferPointer()));
	}
	if (err != nullptr) {
		err->Release();
	}
	return hr;
}

static xrt_result_t
make_dp(void *d3d11_device, bool per_screen, struct xrt_display_processor_d3d11 **out_xdp)
{
	ID3D11Device *device = static_cast<ID3D11Device *>(d3d11_device);
	if (out_xdp == nullptr || device == nullptr) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	auto *dp = static_cast<struct glasses_dp_d3d11 *>(calloc(1, sizeof(struct glasses_dp_d3d11)));
	if (dp == nullptr) {
		return XRT_ERROR_ALLOCATION;
	}

	dp->per_screen = per_screen;
	if (per_screen) {
		// Another plug-in leads this session, so the glasses' xrt_device (which
		// normally starts the head-pose source) does not exist: start it here.
		// Reference-counted, so a primary device and several segment DPs share
		// one IMU thread, and destroy stops it.
		glasses_pose_start(g_glasses.settings.imu, g_glasses.settings.lock_mode);
	}
	dp->base.struct_size = static_cast<uint32_t>(sizeof(struct xrt_display_processor_d3d11));
	dp->base.process_atlas = glasses_dp_d3d11_process_atlas;
	dp->base.destroy = glasses_dp_d3d11_destroy;
	dp->base.is_alpha_native = glasses_dp_d3d11_is_alpha_native;
	dp->base.get_predicted_eye_positions = glasses_dp_d3d11_get_predicted_eye_positions;
	dp->base.get_display_dimensions = glasses_dp_d3d11_get_display_dimensions;
#ifdef XRT_DP_D3D11_HAS_EYE_POSITIONS_AT
	dp->base.get_eye_positions_at = glasses_dp_d3d11_get_eye_positions_at;
#endif
#ifdef XRT_DP_D3D11_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_d3d11_get_scanout_caps;
#endif
	dp->base.request_display_mode = glasses_dp_d3d11_request_display_mode;
	dp->base.get_hardware_3d_state = glasses_dp_d3d11_get_hardware_3d_state;

	// AUTO_SBS: put the glasses in 3D for the life of this DP (the 2D mode is
	// served inside SBS), back to 2D on destroy.
	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(true);
	}

	ID3DBlob *blob = nullptr;
	if (FAILED(compile_shader(k_glasses_vs_hlsl, "vs_5_0", &blob))) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	HRESULT hr = device->CreateVertexShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &dp->vs);
	blob->Release();
	if (FAILED(hr)) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	if (FAILED(compile_shader(k_glasses_ps_hlsl, "ps_5_0", &blob))) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	hr = device->CreatePixelShader(blob->GetBufferPointer(), blob->GetBufferSize(), nullptr, &dp->ps);
	blob->Release();
	if (FAILED(hr)) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	D3D11_SAMPLER_DESC sd = {};
	sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
	sd.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
	sd.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
	sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
	sd.MaxLOD = D3D11_FLOAT32_MAX;
	if (FAILED(device->CreateSamplerState(&sd, &dp->sampler))) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	static_assert(sizeof(struct glasses_warp_constants) % 16 == 0, "cbuffer size must be a multiple of 16");
	D3D11_BUFFER_DESC bd = {};
	bd.ByteWidth = sizeof(struct glasses_warp_constants);
	bd.Usage = D3D11_USAGE_DEFAULT;
	bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
	if (FAILED(device->CreateBuffer(&bd, nullptr, &dp->warp_cb))) {
		glasses_dp_d3d11_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	U_LOG_I("glasses D3D11: SBS warp DP created (%s-locked%s)",
	        glasses_pose_get_mode() == GLASSES_LOCK_WORLD ? "world" : "head", per_screen ? ", per-screen" : "");
	*out_xdp = &dp->base;
	return XRT_SUCCESS;
}

extern "C" xrt_result_t
glasses_dp_factory_d3d11(void *d3d11_device,
                         void *d3d11_context,
                         void *window_handle,
                         struct xrt_display_processor_d3d11 **out_xdp)
{
	(void)d3d11_context;
	(void)window_handle;
	return make_dp(d3d11_device, false, out_xdp);
}

/*!
 * Per-screen factory: the glasses monitor's DP when the window's session is
 * led by another plug-in (leia-sr primary) — a window on the glasses, or the
 * glasses part of a window spanning the Leia panel and the glasses. The
 * window handle (non-NULL only for the screen holding most of the window) is
 * not needed: the warp depends on head pose, not window phase.
 */
extern "C" xrt_result_t
glasses_dp_factory_d3d11_for_screen(struct xrt_plugin_instance *inst,
                                    void *d3d11_device,
                                    void *d3d11_context,
                                    void *window_handle,
                                    const struct xrt_screen_binding *binding,
                                    struct xrt_display_processor_d3d11 **out_xdp)
{
	(void)inst;
	(void)d3d11_context;
	if (binding == nullptr) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	// The runtime only asks for screens this plug-in won, so a mismatch is
	// worth a log line (e.g. a scaled-desktop coordinate space), not a refusal.
	if (g_glasses.have_monitor && (binding->desktop_left != g_glasses.monitor_left ||
	                               binding->desktop_top != g_glasses.monitor_top)) {
		U_LOG_W("glasses D3D11: per-screen binding at (%d,%d), the claimed glasses monitor at (%d,%d)",
		        binding->desktop_left, binding->desktop_top, g_glasses.monitor_left, g_glasses.monitor_top);
	}
	U_LOG_W("glasses D3D11: per-screen DP for monitor %ux%u at (%d,%d), %s", binding->desktop_width,
	        binding->desktop_height, binding->desktop_left, binding->desktop_top,
	        window_handle != nullptr ? "window-holding" : "windowless");
	return make_dp(d3d11_device, true, out_xdp);
}
