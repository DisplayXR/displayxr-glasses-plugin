// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Metal display processor for XR glasses (macOS): SBS repack +
 *         per-eye homography warp.
 *
 * Same warp as the D3D / Vulkan / GL DPs. Metal addresses texel row 0 at the
 * top and the vertex shader maps uv (0,0) to the top-left, so — unlike GL —
 * no origin flips: the MSL below is a line-for-line port of glasses_hlsl.h.
 *
 * Structure follows the runtime's sim_display_processor_metal.m, the
 * reference for what the Metal compositor hands a DP:
 *  - MSL compiled at run time with newLibraryWithSource;
 *  - one render pass on the target texture, fullscreen triangle,
 *    constants via setFragmentBytes (112 bytes, under the 4 KB limit);
 *  - MANUAL retain/release (this file is built without -fobjc-arc, like the
 *    reference): every object from a new... or alloc call is +1 and released here; the device and the
 *    per-frame objects are borrowed through __bridge.
 *
 * Unlike the reference (which hard-codes BGRA8Unorm), the pipeline is built
 * for the target texture's actual pixelFormat and rebuilt if it changes.
 *
 * NOT YET COMPILED: written on a Windows box; the first build is on macOS.
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"
#include "imu/imu_backend.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_metal.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#import <Metal/Metal.h>

#include <stdlib.h>
#include <string.h>

#if __has_feature(objc_arc)
#error "glasses_dp_metal.m uses manual retain/release: build it without -fobjc-arc"
#endif


// Must match struct glasses_warp_constants (glasses_interface.h).
static NSString *const k_msl = @
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "\n"
    "struct VertexOut {\n"
    "    float4 position [[position]];\n"
    "    float2 uv;\n"
    "};\n"
    "\n"
    "struct Warp {\n"
    "    float4 h0[3];\n"      // left-eye homography rows (xyz used)
    "    float4 h1[3];\n"      // right-eye homography rows
    "    float tile_cols;\n"
    "    float tile_rows;\n"
    "    float view_count;\n"
    "    float mono;\n"
    "};\n"
    "\n"
    "vertex VertexOut glasses_vertex(uint vid [[vertex_id]]) {\n"
    "    VertexOut out;\n"
    "    out.uv = float2((vid << 1) & 2, vid & 2);\n" // (0,0) = top-left
    "    out.position = float4(out.uv * float2(2, -2) + float2(-1, 1), 0, 1);\n"
    "    return out;\n"
    "}\n"
    "\n"
    "fragment float4 glasses_warp(VertexOut in [[stage_in]],\n"
    "                             texture2d<float> atlas [[texture(0)]],\n"
    "                             sampler smp [[sampler(0)]],\n"
    "                             constant Warp &w [[buffer(0)]]) {\n"
    "    float eye = 0.0;\n"
    "    float2 puv = in.uv;\n"
    "    if (w.mono < 0.5) {\n"
    "        eye = in.uv.x >= 0.5 ? 1.0 : 0.0;\n"
    "        puv.x = in.uv.x * 2.0 - eye;\n"
    "    }\n"
    "    float3 p = float3(puv, 1.0);\n"
    "    float3 h = (eye < 0.5)\n"
    "        ? float3(dot(w.h0[0].xyz, p), dot(w.h0[1].xyz, p), dot(w.h0[2].xyz, p))\n"
    "        : float3(dot(w.h1[0].xyz, p), dot(w.h1[1].xyz, p), dot(w.h1[2].xyz, p));\n"
    "    if (h.z <= 1e-6) { return float4(0.0, 0.0, 0.0, 1.0); }\n"
    "    float2 s = h.xy / h.z;\n"
    "    if (any(s < 0.0) || any(s > 1.0)) { return float4(0.0, 0.0, 0.0, 1.0); }\n"
    "    float tile = (w.view_count > 1.5) ? eye : 0.0;\n"
    "    float col = fmod(tile, w.tile_cols);\n"
    "    float row = floor(tile / w.tile_cols);\n"
    "    float2 atlas_size = float2(atlas.get_width(), atlas.get_height());\n"
    "    float2 half_texel = float2(0.5 * w.tile_cols / atlas_size.x, 0.5 * w.tile_rows / atlas_size.y);\n"
    "    s = clamp(s, half_texel, float2(1.0) - half_texel);\n"
    "    float2 src = float2((col + s.x) / w.tile_cols, (row + s.y) / w.tile_rows);\n"
    "    return atlas.sample(smp, src);\n"
    "}\n";

struct glasses_dp_metal
{
	struct xrt_display_processor_metal base;
	id<MTLDevice> device;                //!< Borrowed from the compositor (__bridge), not retained.
	id<MTLFunction> vertex_fn;           //!< +1, kept to rebuild the pipeline on a format change.
	id<MTLFunction> fragment_fn;         //!< +1, ditto.
	id<MTLRenderPipelineState> pipeline; //!< +1, for @ref pipeline_format.
	MTLPixelFormat pipeline_format;
	bool pipeline_failed; //!< Don't retry a failing format every frame.
	id<MTLSamplerState> sampler;         //!< +1.
	bool requested_sbs;   //!< AUTO_SBS asked for 3D at creation; undo it on destroy.
};

static inline struct glasses_dp_metal *
glasses_dp(struct xrt_display_processor_metal *xdp)
{
	return (struct glasses_dp_metal *)xdp;
}


/*
 *
 * Pipeline state.
 *
 */

static bool
ensure_pipeline(struct glasses_dp_metal *dp, MTLPixelFormat format)
{
	if (dp->pipeline != nil && dp->pipeline_format == format) {
		return true;
	}
	if (dp->pipeline_failed && dp->pipeline_format == format) {
		return false;
	}
	[dp->pipeline release];
	dp->pipeline = nil;
	dp->pipeline_format = format;

	MTLRenderPipelineDescriptor *desc = [[MTLRenderPipelineDescriptor alloc] init];
	desc.vertexFunction = dp->vertex_fn;
	desc.fragmentFunction = dp->fragment_fn;
	desc.colorAttachments[0].pixelFormat = format;

	NSError *error = nil;
	dp->pipeline = [dp->device newRenderPipelineStateWithDescriptor:desc error:&error];
	[desc release];
	if (dp->pipeline == nil) {
		U_LOG_E("glasses Metal: pipeline for pixel format %lu failed: %s", (unsigned long)format,
		        error.localizedDescription.UTF8String);
		dp->pipeline_failed = true;
		return false;
	}
	dp->pipeline_failed = false;
	return true;
}


/*
 *
 * Per-frame.
 *
 */

static void
glasses_dp_metal_process_atlas(struct xrt_display_processor_metal *xdp,
                               void *command_buffer,
                               void *atlas_texture,
                               uint32_t view_width,
                               uint32_t view_height,
                               uint32_t tile_columns,
                               uint32_t tile_rows,
                               uint32_t format,
                               void *target_texture,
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
	// SCANOUT scope: the whole panel is the canvas (see glasses_dp_d3d11.cpp).
	(void)canvas_offset_x;
	(void)canvas_offset_y;
	(void)canvas_width;
	(void)canvas_height;

	struct glasses_dp_metal *dp = glasses_dp(xdp);
	id<MTLCommandBuffer> cmd = (__bridge id<MTLCommandBuffer>)command_buffer;
	id<MTLTexture> atlas = (__bridge id<MTLTexture>)atlas_texture;
	id<MTLTexture> target = (__bridge id<MTLTexture>)target_texture;
	if (cmd == nil || atlas == nil || target == nil) {
		return;
	}
	if (!ensure_pipeline(dp, target.pixelFormat)) {
		return;
	}

	glasses_settings_poll();

	struct glasses_warp_constants c;
	glasses_dp_compute_warp(tile_columns * tile_rows, tile_columns, tile_rows, target_width, target_height, &c);

	// Autoreleased; the command buffer keeps what it needs.
	MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
	pass.colorAttachments[0].texture = target;
	pass.colorAttachments[0].loadAction = MTLLoadActionClear;
	pass.colorAttachments[0].storeAction = MTLStoreActionStore;
	pass.colorAttachments[0].clearColor = MTLClearColorMake(0.0, 0.0, 0.0, 1.0);

	id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:pass];
	if (enc == nil) {
		return;
	}
	[enc setRenderPipelineState:dp->pipeline];
	[enc setFragmentTexture:atlas atIndex:0];
	[enc setFragmentSamplerState:dp->sampler atIndex:0];
	[enc setFragmentBytes:&c length:sizeof(c) atIndex:0];

	MTLViewport vp = {
	    .originX = 0.0,
	    .originY = 0.0,
	    .width = (double)target_width,
	    .height = (double)target_height,
	    .znear = 0.0,
	    .zfar = 1.0,
	};
	[enc setViewport:vp];
	[enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
	[enc endEncoding];
}


/*
 *
 * Optional slots.
 *
 */

static bool
glasses_dp_metal_get_predicted_eye_positions(struct xrt_display_processor_metal *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	int64_t target = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	glasses_dp_fill_eye_positions(target, out);
	return true;
}

#ifdef XRT_DP_METAL_HAS_EYE_POSITIONS_AT
static bool
glasses_dp_metal_get_eye_positions_at(struct xrt_display_processor_metal *xdp,
                                      int64_t target_ns,
                                      struct xrt_eye_positions *out)
{
	(void)xdp;
	glasses_dp_fill_eye_positions(target_ns, out);
	return true;
}
#endif

static bool
glasses_dp_metal_get_display_dimensions(struct xrt_display_processor_metal *xdp, float *out_width_m, float *out_height_m)
{
	(void)xdp;
	*out_width_m = g_glasses.geometry.width_m;
	*out_height_m = g_glasses.geometry.height_m;
	return true;
}

static bool
glasses_dp_metal_request_display_mode(struct xrt_display_processor_metal *xdp, bool enable_3d)
{
	(void)xdp;
	if (enable_3d) {
		glasses_imu_request_sbs(true); // stay in SBS for the session; see the D3D11 DP
	}
	return true;
}

static bool
glasses_dp_metal_get_hardware_3d_state(struct xrt_display_processor_metal *xdp, bool *out_is_3d)
{
	(void)xdp;
	int s = glasses_imu_get_sbs_state();
	if (s < 0) {
		return false;
	}
	*out_is_3d = s == 1;
	return true;
}

#ifdef XRT_DP_METAL_HAS_SCANOUT_CAPS
static bool
glasses_dp_metal_get_scanout_caps(struct xrt_display_processor_metal *xdp, struct xrt_dp_scanout_caps *out_caps)
{
	(void)xdp;
	if (out_caps == NULL || out_caps->struct_size < XRT_DP_SCANOUT_CAPS_SIZE_V1) {
		return false;
	}
	out_caps->weave_scope = (uint32_t)XRT_DP_WEAVE_SCOPE_SCANOUT;
	for (size_t i = 0; i < sizeof(out_caps->reserved) / sizeof(out_caps->reserved[0]); i++) {
		out_caps->reserved[i] = 0;
	}
	return true;
}
#endif

static bool
glasses_dp_metal_is_alpha_native(struct xrt_display_processor_metal *xdp)
{
	(void)xdp;
	return true;
}

static void
glasses_dp_metal_destroy(struct xrt_display_processor_metal *xdp)
{
	struct glasses_dp_metal *dp = glasses_dp(xdp);
	if (dp->requested_sbs) {
		glasses_imu_request_sbs(false);
	}
	// MRR: release what new*/alloc gave us (+1); nil releases are no-ops.
	[dp->pipeline release];
	[dp->sampler release];
	[dp->fragment_fn release];
	[dp->vertex_fn release];
	dp->device = nil; // borrowed, not ours
	free(dp);
}


/*
 *
 * Creation.
 *
 */

static bool
create_resources(struct glasses_dp_metal *dp)
{
	NSError *error = nil;
	id<MTLLibrary> library = [dp->device newLibraryWithSource:k_msl options:nil error:&error];
	if (library == nil) {
		U_LOG_E("glasses Metal: shader compile failed: %s", error.localizedDescription.UTF8String);
		return false;
	}
	dp->vertex_fn = [library newFunctionWithName:@"glasses_vertex"];
	dp->fragment_fn = [library newFunctionWithName:@"glasses_warp"];
	[library release]; // the functions keep what they need
	if (dp->vertex_fn == nil || dp->fragment_fn == nil) {
		U_LOG_E("glasses Metal: shader entry points not found");
		return false;
	}

	MTLSamplerDescriptor *sd = [[MTLSamplerDescriptor alloc] init];
	sd.minFilter = MTLSamplerMinMagFilterLinear;
	sd.magFilter = MTLSamplerMinMagFilterLinear;
	sd.sAddressMode = MTLSamplerAddressModeClampToEdge;
	sd.tAddressMode = MTLSamplerAddressModeClampToEdge;
	dp->sampler = [dp->device newSamplerStateWithDescriptor:sd];
	[sd release];
	if (dp->sampler == nil) {
		U_LOG_E("glasses Metal: sampler creation failed");
		return false;
	}

	// Build for the common drawable format now so a broken setup fails at
	// creation; process_atlas rebuilds for the real target format if it differs.
	return ensure_pipeline(dp, MTLPixelFormatBGRA8Unorm);
}

xrt_result_t
glasses_dp_factory_metal(void *metal_device,
                         void *command_queue,
                         void *window_handle,
                         struct xrt_display_processor_metal **out_xdp)
{
	(void)command_queue;
	(void)window_handle;
	if (out_xdp == NULL || metal_device == NULL) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	struct glasses_dp_metal *dp = calloc(1, sizeof(*dp));
	if (dp == NULL) {
		return XRT_ERROR_ALLOCATION;
	}
	dp->device = (__bridge id<MTLDevice>)metal_device;

	dp->base.struct_size = (uint32_t)sizeof(struct xrt_display_processor_metal);
	dp->base.process_atlas = glasses_dp_metal_process_atlas;
	dp->base.destroy = glasses_dp_metal_destroy;
	dp->base.get_predicted_eye_positions = glasses_dp_metal_get_predicted_eye_positions;
	dp->base.request_display_mode = glasses_dp_metal_request_display_mode;
	dp->base.get_hardware_3d_state = glasses_dp_metal_get_hardware_3d_state;
	dp->base.get_display_dimensions = glasses_dp_metal_get_display_dimensions;
	dp->base.is_alpha_native = glasses_dp_metal_is_alpha_native;
#ifdef XRT_DP_METAL_HAS_EYE_POSITIONS_AT
	dp->base.get_eye_positions_at = glasses_dp_metal_get_eye_positions_at;
#endif
#ifdef XRT_DP_METAL_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_metal_get_scanout_caps;
#endif

	if (!create_resources(dp)) {
		glasses_dp_metal_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(true);
		dp->requested_sbs = true;
	}
	U_LOG_I("glasses Metal: SBS warp DP created (%s-locked)",
	        glasses_pose_get_mode() == GLASSES_LOCK_WORLD ? "world" : "head");
	*out_xdp = &dp->base;
	return XRT_SUCCESS;
}
