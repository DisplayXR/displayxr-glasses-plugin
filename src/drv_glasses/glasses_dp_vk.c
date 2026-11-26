// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Vulkan display processor for XR glasses — SBS repack, HEAD-LOCKED.
 *
 * This first cut packs the views with two vkCmdBlitImage calls (left tile →
 * left half, right tile → right half; a single 2D view goes to both halves).
 * It does no warp, so it must not claim rotated eyes: it reports the fixed
 * head-locked eyes regardless of LOCK_MODE. World-locked Vulkan needs the
 * render-pass + fragment-shader version of the D3D11 warp (shaders/
 * glasses_warp.frag, Phase 2/3 — the runtime's sim_display_processor.c shows
 * the descriptor-set/pipeline shape).
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_vk.h"

#include "os/os_time.h"
#include "vk/vk_helpers.h"
#include "util/u_logging.h"

#include <stdlib.h>
#include <string.h>

struct glasses_dp_vk
{
	struct xrt_display_processor_vk base; //!< variant vtable, embeds the generic base at offset 0
	struct vk_bundle *vk;
};

static inline struct glasses_dp_vk *
glasses_dp_vk(struct xrt_display_processor *xdp)
{
	return (struct glasses_dp_vk *)xdp;
}

static void
image_barrier(struct vk_bundle *vk, VkCommandBuffer cmd, VkImage image, VkImageLayout old_layout, VkImageLayout new_layout)
{
	VkImageMemoryBarrier b = {
	    .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
	    .srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT | VK_ACCESS_MEMORY_READ_BIT,
	    .dstAccessMask = VK_ACCESS_MEMORY_WRITE_BIT | VK_ACCESS_MEMORY_READ_BIT,
	    .oldLayout = old_layout,
	    .newLayout = new_layout,
	    .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .image = image,
	    .subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
	};
	vk->vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0,
	                         NULL, 0, NULL, 1, &b);
}

static VkImageBlit
tile_to_rect(uint32_t tile, uint32_t cols, uint32_t view_w, uint32_t view_h, int32_t x0, int32_t x1, int32_t h)
{
	int32_t sx = (int32_t)((tile % cols) * view_w);
	int32_t sy = (int32_t)((tile / cols) * view_h);
	VkImageBlit r = {
	    .srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
	    .srcOffsets = {{sx, sy, 0}, {sx + (int32_t)view_w, sy + (int32_t)view_h, 1}},
	    .dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
	    .dstOffsets = {{x0, 0, 0}, {x1, h, 1}},
	};
	return r;
}

static void
glasses_dp_vk_process_atlas(struct xrt_display_processor *xdp,
                            VkCommandBuffer cmd_buffer,
                            VkImage_XDP atlas_image,
                            VkImageView atlas_view,
                            uint32_t view_width,
                            uint32_t view_height,
                            uint32_t tile_columns,
                            uint32_t tile_rows,
                            VkFormat_XDP view_format,
                            VkFramebuffer target_fb,
                            VkImage_XDP target_image,
                            uint32_t target_width,
                            uint32_t target_height,
                            VkFormat_XDP target_format,
                            int32_t canvas_offset_x,
                            int32_t canvas_offset_y,
                            uint32_t canvas_width,
                            uint32_t canvas_height)
{
	(void)atlas_view;
	(void)view_format;
	(void)target_fb;
	(void)target_format;
	(void)canvas_offset_x;
	(void)canvas_offset_y;
	(void)canvas_width;
	(void)canvas_height;

	struct glasses_dp_vk *dp = glasses_dp_vk(xdp);
	struct vk_bundle *vk = dp->vk;
	VkImage atlas = (VkImage)atlas_image;
	VkImage target = (VkImage)target_image;
	if (vk == NULL || cmd_buffer == VK_NULL_HANDLE || atlas == VK_NULL_HANDLE || target == VK_NULL_HANDLE) {
		return;
	}

	uint32_t cols = tile_columns ? tile_columns : 1;
	uint32_t views = cols * (tile_rows ? tile_rows : 1);
	int32_t tw = (int32_t)target_width;
	int32_t th = (int32_t)target_height;
	bool mono = th == 0 || (float)tw / (float)th < 2.5f;

	VkImageBlit regions[2];
	uint32_t n = 0;
	if (mono) {
		regions[n++] = tile_to_rect(0, cols, view_width, view_height, 0, tw, th);
	} else {
		uint32_t right = views > 1 ? 1 : 0;
		regions[n++] = tile_to_rect(0, cols, view_width, view_height, 0, tw / 2, th);
		regions[n++] = tile_to_rect(right, cols, view_width, view_height, tw / 2, tw, th);
	}

	image_barrier(vk, cmd_buffer, atlas, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
	              VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
	image_barrier(vk, cmd_buffer, target, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
	vk->vkCmdBlitImage(cmd_buffer, atlas, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, target,
	                   VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, n, regions, VK_FILTER_LINEAR);
	image_barrier(vk, cmd_buffer, atlas, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
	              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
	image_barrier(vk, cmd_buffer, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
}

static bool
glasses_dp_vk_get_predicted_eye_positions(struct xrt_display_processor *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	// No warp in this DP yet → always the head-locked (rest) eyes.
	struct glasses_quat id = glasses_quat_identity();
	memset(out, 0, sizeof(*out));
	for (int eye = 0; eye < 2; eye++) {
		struct glasses_vec3 p = glasses_eye_position(&g_glasses.geometry, &id, eye);
		out->eyes[eye].x = p.x;
		out->eyes[eye].y = p.y;
		out->eyes[eye].z = p.z;
	}
	out->count = 2;
	out->timestamp_ns = os_monotonic_get_ns();
	out->valid = true;
	out->is_tracking = true;
	return true;
}

static bool
glasses_dp_vk_is_alpha_native(struct xrt_display_processor *xdp)
{
	(void)xdp;
	return true;
}

static void
glasses_dp_vk_destroy(struct xrt_display_processor *xdp)
{
	free(glasses_dp_vk(xdp));
}

#ifdef XRT_DP_VK_HAS_SCANOUT_CAPS
static bool
glasses_dp_vk_get_scanout_caps(struct xrt_display_processor_vk *xdp, struct xrt_dp_scanout_caps *out_caps)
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

xrt_result_t
glasses_dp_factory_vk(void *vk_bundle,
                      void *vk_cmd_pool,
                      void *window_handle,
                      int32_t target_format,
                      struct xrt_display_processor **out_xdp)
{
	(void)vk_cmd_pool;
	(void)window_handle;
	(void)target_format;

	struct vk_bundle *vk = (struct vk_bundle *)vk_bundle;
	if (out_xdp == NULL || vk == NULL) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	struct glasses_dp_vk *dp = calloc(1, sizeof(*dp));
	if (dp == NULL) {
		return XRT_ERROR_ALLOCATION;
	}
	dp->vk = vk;

	dp->base.base.struct_size = (uint32_t)sizeof(struct xrt_display_processor_vk);
	dp->base.base.process_atlas = glasses_dp_vk_process_atlas;
	dp->base.base.destroy = glasses_dp_vk_destroy;
	dp->base.base.is_alpha_native = glasses_dp_vk_is_alpha_native;
	dp->base.base.get_predicted_eye_positions = glasses_dp_vk_get_predicted_eye_positions;
#ifdef XRT_DP_VK_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_vk_get_scanout_caps;
#endif

	if (glasses_pose_get_mode() == GLASSES_LOCK_WORLD) {
		U_LOG_W("glasses VK: world-locked mode is D3D11-only so far — Vulkan runs head-locked");
	}
	*out_xdp = &dp->base.base;
	return XRT_SUCCESS;
}
