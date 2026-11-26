// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  D3D12 display processor for XR glasses: SBS repack + per-eye
 *         homography warp. The path Unity apps take (the DisplayXR Unity
 *         provider renders through D3D12).
 *
 * Same HLSL as the D3D11 DP (glasses_hlsl.h). Root signature: an SRV table
 * (the atlas, t0), 28 root constants (struct glasses_warp_constants, b0) and a
 * static linear/clamp sampler (s0) — the shape of the runtime's
 * sim_display_processor_d3d12.cpp, which is the reference for what the D3D12
 * compositor hands a DP.
 *
 * The PSO must match the render target's format exactly, so it is built for
 * the format the runtime declares through set_output_format (default
 * R8G8B8A8_UNORM, as sim_display assumes) and rebuilt if that changes.
 *
 * Output covers the whole target (weave scope SCANOUT), like the other DPs.
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"
#include "glasses_hlsl.h"
#include "imu/imu_backend.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_d3d12.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <d3d12.h>
#include <d3dcompiler.h>

#include <climits>
#include <cstdlib>
#include <cstring>

static_assert(sizeof(struct glasses_warp_constants) % 4 == 0, "root constants are 32-bit values");
static constexpr UINT k_warp_dwords = sizeof(struct glasses_warp_constants) / 4;
static_assert(k_warp_dwords + 1 <= 64, "root signature exceeds 64 DWORDs");

struct glasses_dp_d3d12
{
	struct xrt_display_processor_d3d12 base;
	ID3D12Device *device; //!< AddRef'd; PSOs are (re)built lazily for the target format.
	ID3D12RootSignature *root_signature;
	ID3DBlob *vs_blob;
	ID3DBlob *ps_blob;
	ID3D12PipelineState *pso;
	DXGI_FORMAT pso_format;    //!< Format @ref pso was built for.
	DXGI_FORMAT output_format; //!< Latest set_output_format.
	bool pso_failed;           //!< Don't retry a failing format every frame.
	bool requested_sbs;        //!< AUTO_SBS asked for 3D at creation; undo it on destroy.
};

static inline struct glasses_dp_d3d12 *
glasses_dp(struct xrt_display_processor_d3d12 *xdp)
{
	return reinterpret_cast<struct glasses_dp_d3d12 *>(xdp);
}


/*
 *
 * Pipeline state.
 *
 */

static bool
ensure_pso(struct glasses_dp_d3d12 *dp)
{
	if (dp->pso != nullptr && dp->pso_format == dp->output_format) {
		return true;
	}
	if (dp->pso_failed && dp->pso_format == dp->output_format) {
		return false;
	}
	if (dp->pso != nullptr) {
		// Only reached on a format change, which the runtime announces before
		// the frame that uses it; the old PSO is no longer referenced by any
		// command list we record from here on.
		dp->pso->Release();
		dp->pso = nullptr;
	}

	D3D12_GRAPHICS_PIPELINE_STATE_DESC desc = {};
	desc.pRootSignature = dp->root_signature;
	desc.VS.pShaderBytecode = dp->vs_blob->GetBufferPointer();
	desc.VS.BytecodeLength = dp->vs_blob->GetBufferSize();
	desc.PS.pShaderBytecode = dp->ps_blob->GetBufferPointer();
	desc.PS.BytecodeLength = dp->ps_blob->GetBufferSize();
	desc.BlendState.RenderTarget[0].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
	desc.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
	desc.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
	desc.RasterizerState.DepthClipEnable = TRUE;
	desc.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
	desc.NumRenderTargets = 1;
	desc.RTVFormats[0] = dp->output_format;
	desc.SampleDesc.Count = 1;
	desc.SampleMask = UINT_MAX;

	dp->pso_format = dp->output_format;
	HRESULT hr = dp->device->CreateGraphicsPipelineState(&desc, __uuidof(ID3D12PipelineState),
	                                                     reinterpret_cast<void **>(&dp->pso));
	if (FAILED(hr)) {
		U_LOG_E("glasses D3D12: CreateGraphicsPipelineState(format %u) failed: 0x%08lx", (unsigned)dp->output_format,
		        (unsigned long)hr);
		dp->pso = nullptr;
		dp->pso_failed = true;
		return false;
	}
	dp->pso_failed = false;
	return true;
}


/*
 *
 * Per-frame.
 *
 */

static void
glasses_dp_d3d12_process_atlas(struct xrt_display_processor_d3d12 *xdp,
                               void *d3d12_command_list,
                               void *atlas_texture_resource,
                               uint64_t atlas_srv_gpu_handle,
                               uint64_t target_rtv_cpu_handle,
                               void *target_resource,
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
	(void)atlas_texture_resource;
	(void)target_resource;
	(void)view_width;
	(void)view_height;
	(void)format; // the atlas format; the output format comes from set_output_format
	// SCANOUT scope: the whole panel is the canvas (see glasses_dp_d3d11.cpp).
	(void)canvas_offset_x;
	(void)canvas_offset_y;
	(void)canvas_width;
	(void)canvas_height;

	struct glasses_dp_d3d12 *dp = glasses_dp(xdp);
	auto *cmd = static_cast<ID3D12GraphicsCommandList *>(d3d12_command_list);
	if (cmd == nullptr) {
		return;
	}
	// A zero GPU handle is not bindable (runtime #854): skip rather than
	// record an invalid descriptor-table bind.
	if (atlas_srv_gpu_handle == 0) {
		static bool warned = false;
		if (!warned) {
			warned = true;
			U_LOG_W("glasses D3D12: atlas SRV GPU handle is 0 — skipping the DP draw");
		}
		return;
	}
	if (!ensure_pso(dp)) {
		return;
	}

	glasses_settings_poll();

	struct glasses_warp_constants pc;
	glasses_dp_compute_warp(tile_columns * tile_rows, tile_columns, tile_rows, target_width, target_height, &pc);

	cmd->SetGraphicsRootSignature(dp->root_signature);
	cmd->SetPipelineState(dp->pso);

	D3D12_CPU_DESCRIPTOR_HANDLE rtv;
	rtv.ptr = static_cast<SIZE_T>(target_rtv_cpu_handle);
	cmd->OMSetRenderTargets(1, &rtv, FALSE, nullptr);

	D3D12_VIEWPORT vp = {};
	vp.Width = static_cast<float>(target_width);
	vp.Height = static_cast<float>(target_height);
	vp.MaxDepth = 1.0f;
	D3D12_RECT scissor = {0, 0, static_cast<LONG>(target_width), static_cast<LONG>(target_height)};
	cmd->RSSetViewports(1, &vp);
	cmd->RSSetScissorRects(1, &scissor);

	D3D12_GPU_DESCRIPTOR_HANDLE srv;
	srv.ptr = atlas_srv_gpu_handle;
	cmd->SetGraphicsRootDescriptorTable(0, srv);
	cmd->SetGraphicsRoot32BitConstants(1, k_warp_dwords, &pc, 0);

	cmd->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
	cmd->IASetVertexBuffers(0, 0, nullptr);
	cmd->DrawInstanced(4, 1, 0, 0);
}


/*
 *
 * Optional slots.
 *
 */

static void
glasses_dp_d3d12_set_output_format(struct xrt_display_processor_d3d12 *xdp, uint32_t format)
{
	struct glasses_dp_d3d12 *dp = glasses_dp(xdp);
	if (static_cast<DXGI_FORMAT>(format) != dp->output_format) {
		dp->output_format = static_cast<DXGI_FORMAT>(format);
		dp->pso_failed = false;
		ensure_pso(dp); // build now, before the first frame that needs it
	}
}

static bool
glasses_dp_d3d12_get_predicted_eye_positions(struct xrt_display_processor_d3d12 *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	int64_t target = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	glasses_dp_fill_eye_positions(target, out);
	return true;
}

#ifdef XRT_DP_D3D12_HAS_EYE_POSITIONS_AT
static bool
glasses_dp_d3d12_get_eye_positions_at(struct xrt_display_processor_d3d12 *xdp,
                                      int64_t target_ns,
                                      struct xrt_eye_positions *out)
{
	(void)xdp;
	glasses_dp_fill_eye_positions(target_ns, out);
	return true;
}
#endif

static bool
glasses_dp_d3d12_get_display_dimensions(struct xrt_display_processor_d3d12 *xdp, float *out_width_m, float *out_height_m)
{
	(void)xdp;
	*out_width_m = g_glasses.geometry.width_m;
	*out_height_m = g_glasses.geometry.height_m;
	return true;
}

static bool
glasses_dp_d3d12_request_display_mode(struct xrt_display_processor_d3d12 *xdp, bool enable_3d)
{
	(void)xdp;
	if (enable_3d) {
		glasses_imu_request_sbs(true); // stay in SBS for the session; see the D3D11 DP
	}
	return true;
}

static bool
glasses_dp_d3d12_get_hardware_3d_state(struct xrt_display_processor_d3d12 *xdp, bool *out_is_3d)
{
	(void)xdp;
	int s = glasses_imu_get_sbs_state();
	if (s < 0) {
		return false;
	}
	*out_is_3d = s == 1;
	return true;
}

#ifdef XRT_DP_D3D12_HAS_SCANOUT_CAPS
static bool
glasses_dp_d3d12_get_scanout_caps(struct xrt_display_processor_d3d12 *xdp, struct xrt_dp_scanout_caps *out_caps)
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
glasses_dp_d3d12_is_alpha_native(struct xrt_display_processor_d3d12 *xdp)
{
	(void)xdp;
	return true;
}

static void
glasses_dp_d3d12_destroy(struct xrt_display_processor_d3d12 *xdp)
{
	struct glasses_dp_d3d12 *dp = glasses_dp(xdp);
	if (dp->requested_sbs) {
		glasses_imu_request_sbs(false);
	}
	if (dp->pso != nullptr) {
		dp->pso->Release();
	}
	if (dp->vs_blob != nullptr) {
		dp->vs_blob->Release();
	}
	if (dp->ps_blob != nullptr) {
		dp->ps_blob->Release();
	}
	if (dp->root_signature != nullptr) {
		dp->root_signature->Release();
	}
	if (dp->device != nullptr) {
		dp->device->Release();
	}
	free(dp);
}


/*
 *
 * Creation.
 *
 */

static HRESULT
compile_shader(const char *src, const char *target, ID3DBlob **out_blob)
{
	ID3DBlob *err = nullptr;
	HRESULT hr = D3DCompile(src, strlen(src), nullptr, nullptr, nullptr, "main", target, 0, 0, out_blob, &err);
	if (FAILED(hr) && err != nullptr) {
		U_LOG_E("glasses D3D12: shader compile error: %s", static_cast<const char *>(err->GetBufferPointer()));
	}
	if (err != nullptr) {
		err->Release();
	}
	return hr;
}

static HRESULT
create_root_signature(ID3D12Device *device, ID3D12RootSignature **out_rs)
{
	D3D12_DESCRIPTOR_RANGE srv_range = {};
	srv_range.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
	srv_range.NumDescriptors = 1;
	srv_range.BaseShaderRegister = 0; // t0
	srv_range.OffsetInDescriptorsFromTableStart = D3D12_DESCRIPTOR_RANGE_OFFSET_APPEND;

	D3D12_ROOT_PARAMETER params[2] = {};
	params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
	params[0].DescriptorTable.NumDescriptorRanges = 1;
	params[0].DescriptorTable.pDescriptorRanges = &srv_range;
	params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
	params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
	params[1].Constants.ShaderRegister = 0; // b0
	params[1].Constants.Num32BitValues = k_warp_dwords;
	params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

	D3D12_STATIC_SAMPLER_DESC sampler = {};
	sampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
	sampler.AddressU = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
	sampler.AddressV = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
	sampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
	sampler.ComparisonFunc = D3D12_COMPARISON_FUNC_NEVER;
	sampler.BorderColor = D3D12_STATIC_BORDER_COLOR_TRANSPARENT_BLACK;
	sampler.MaxLOD = D3D12_FLOAT32_MAX;
	sampler.ShaderRegister = 0; // s0
	sampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

	D3D12_ROOT_SIGNATURE_DESC desc = {};
	desc.NumParameters = 2;
	desc.pParameters = params;
	desc.NumStaticSamplers = 1;
	desc.pStaticSamplers = &sampler;
	desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;

	ID3DBlob *blob = nullptr;
	ID3DBlob *err = nullptr;
	HRESULT hr = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &err);
	if (FAILED(hr)) {
		if (err != nullptr) {
			U_LOG_E("glasses D3D12: root signature: %s", static_cast<const char *>(err->GetBufferPointer()));
			err->Release();
		}
		return hr;
	}
	hr = device->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(),
	                                 __uuidof(ID3D12RootSignature), reinterpret_cast<void **>(out_rs));
	blob->Release();
	return hr;
}

extern "C" xrt_result_t
glasses_dp_factory_d3d12(void *d3d12_device,
                         void *d3d12_command_queue,
                         void *window_handle,
                         struct xrt_display_processor_d3d12 **out_xdp)
{
	(void)d3d12_command_queue;
	(void)window_handle;

	auto *device = static_cast<ID3D12Device *>(d3d12_device);
	if (out_xdp == nullptr || device == nullptr) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	auto *dp = static_cast<struct glasses_dp_d3d12 *>(calloc(1, sizeof(struct glasses_dp_d3d12)));
	if (dp == nullptr) {
		return XRT_ERROR_ALLOCATION;
	}
	device->AddRef();
	dp->device = device;
	dp->output_format = DXGI_FORMAT_R8G8B8A8_UNORM; // until set_output_format says otherwise

	dp->base.struct_size = static_cast<uint32_t>(sizeof(struct xrt_display_processor_d3d12));
	dp->base.process_atlas = glasses_dp_d3d12_process_atlas;
	dp->base.destroy = glasses_dp_d3d12_destroy;
	dp->base.set_output_format = glasses_dp_d3d12_set_output_format;
	dp->base.get_predicted_eye_positions = glasses_dp_d3d12_get_predicted_eye_positions;
	dp->base.request_display_mode = glasses_dp_d3d12_request_display_mode;
	dp->base.get_hardware_3d_state = glasses_dp_d3d12_get_hardware_3d_state;
	dp->base.get_display_dimensions = glasses_dp_d3d12_get_display_dimensions;
	dp->base.is_alpha_native = glasses_dp_d3d12_is_alpha_native;
#ifdef XRT_DP_D3D12_HAS_EYE_POSITIONS_AT
	dp->base.get_eye_positions_at = glasses_dp_d3d12_get_eye_positions_at;
#endif
#ifdef XRT_DP_D3D12_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_d3d12_get_scanout_caps;
#endif

	if (FAILED(create_root_signature(device, &dp->root_signature)) ||
	    FAILED(compile_shader(k_glasses_vs_hlsl, "vs_5_0", &dp->vs_blob)) ||
	    FAILED(compile_shader(k_glasses_ps_hlsl, "ps_5_0", &dp->ps_blob)) || !ensure_pso(dp)) {
		U_LOG_E("glasses D3D12: DP creation failed");
		glasses_dp_d3d12_destroy(&dp->base);
		return XRT_ERROR_D3D;
	}

	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(true);
		dp->requested_sbs = true;
	}
	U_LOG_I("glasses D3D12: SBS warp DP created (%s-locked)",
	        glasses_pose_get_mode() == GLASSES_LOCK_WORLD ? "world" : "head");
	*out_xdp = &dp->base;
	return XRT_SUCCESS;
}
