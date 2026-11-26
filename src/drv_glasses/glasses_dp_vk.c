// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Vulkan display processor for XR glasses: SBS repack + per-eye
 *         homography warp (the Vulkan twin of glasses_dp_d3d11.cpp).
 *
 * One render pass (single colour attachment in the compositor's target
 * format, UNDEFINED → PRESENT_SRC) and one pipeline: a fullscreen triangle
 * (shaders/fullscreen.vert) and the warp (shaders/glasses_warp.frag), with the
 * per-frame homographies in push constants. Structure follows the runtime's
 * sim_display_processor.c, which is the reference for what the Vulkan
 * compositor expects of a DP.
 *
 * Output covers the whole target (weave scope SCANOUT), like the D3D11 DP.
 *
 * @ingroup drv_glasses
 */

#include "glasses_interface.h"
#include "imu/imu_backend.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_vk.h"

#include "os/os_time.h"
#include "vk/vk_helpers.h"
#include "util/u_logging.h"

#include <stdlib.h>
#include <string.h>

// SPIR-V generated at build time by the runtime's spirv_shaders().
#include "shaders/fullscreen.vert.h"
#include "shaders/glasses_warp.frag.h"

struct glasses_dp_vk
{
	struct xrt_display_processor_vk base; //!< variant vtable, embeds the generic base at offset 0
	struct vk_bundle *vk;

	VkRenderPass render_pass;
	VkDescriptorSetLayout desc_layout;
	VkPipelineLayout pipeline_layout;
	VkPipeline pipeline;
	VkSampler sampler;
	VkDescriptorPool desc_pool;
	VkDescriptorSet desc_set;
};

static inline struct glasses_dp_vk *
glasses_dp_vk(struct xrt_display_processor *xdp)
{
	return (struct glasses_dp_vk *)xdp;
}

_Static_assert(sizeof(struct glasses_warp_constants) <= 128, "warp push constants exceed the guaranteed 128 bytes");


/*
 *
 * Per-frame.
 *
 */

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
	(void)atlas_image;
	(void)view_width;
	(void)view_height;
	(void)view_format;
	(void)target_image;
	(void)target_format;
	// SCANOUT scope: the whole panel is the canvas (see glasses_dp_d3d11.cpp).
	(void)canvas_offset_x;
	(void)canvas_offset_y;
	(void)canvas_width;
	(void)canvas_height;

	struct glasses_dp_vk *dp = glasses_dp_vk(xdp);
	struct vk_bundle *vk = dp->vk;
	if (vk == NULL || dp->pipeline == VK_NULL_HANDLE || cmd_buffer == VK_NULL_HANDLE) {
		return;
	}

	glasses_settings_poll();

	struct glasses_warp_constants pc;
	glasses_dp_compute_warp(tile_columns * tile_rows, tile_columns, tile_rows, target_width, target_height, &pc);

	VkDescriptorImageInfo image_info = {
	    .sampler = dp->sampler,
	    .imageView = atlas_view,
	    .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
	};
	VkWriteDescriptorSet write = {
	    .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
	    .dstSet = dp->desc_set,
	    .dstBinding = 0,
	    .descriptorCount = 1,
	    .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	    .pImageInfo = &image_info,
	};
	vk->vkUpdateDescriptorSets(vk->device, 1, &write, 0, NULL);

	VkClearValue clear = {.color = {{0.0f, 0.0f, 0.0f, 1.0f}}};
	VkRenderPassBeginInfo rp_begin = {
	    .sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
	    .renderPass = dp->render_pass,
	    .framebuffer = target_fb,
	    .renderArea = {.offset = {0, 0}, .extent = {target_width, target_height}},
	    .clearValueCount = 1,
	    .pClearValues = &clear,
	};
	vk->vkCmdBeginRenderPass(cmd_buffer, &rp_begin, VK_SUBPASS_CONTENTS_INLINE);
	vk->vkCmdBindPipeline(cmd_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, dp->pipeline);
	vk->vkCmdBindDescriptorSets(cmd_buffer, VK_PIPELINE_BIND_POINT_GRAPHICS, dp->pipeline_layout, 0, 1,
	                             &dp->desc_set, 0, NULL);
	vk->vkCmdPushConstants(cmd_buffer, dp->pipeline_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);

	VkViewport viewport = {
	    .x = 0.0f,
	    .y = 0.0f,
	    .width = (float)target_width,
	    .height = (float)target_height,
	    .minDepth = 0.0f,
	    .maxDepth = 1.0f,
	};
	vk->vkCmdSetViewport(cmd_buffer, 0, 1, &viewport);
	VkRect2D scissor = {.offset = {0, 0}, .extent = {target_width, target_height}};
	vk->vkCmdSetScissor(cmd_buffer, 0, 1, &scissor);

	vk->vkCmdDraw(cmd_buffer, 3, 1, 0, 0);
	vk->vkCmdEndRenderPass(cmd_buffer);
}


/*
 *
 * Optional slots.
 *
 */

static bool
glasses_dp_vk_get_predicted_eye_positions(struct xrt_display_processor *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	int64_t target = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	glasses_dp_fill_eye_positions(target, out);
	return true;
}

#ifdef XRT_DP_VK_HAS_EYE_POSITIONS_AT
static bool
glasses_dp_vk_get_eye_positions_at(struct xrt_display_processor_vk *xdp, int64_t target_ns, struct xrt_eye_positions *out)
{
	(void)xdp;
	glasses_dp_fill_eye_positions(target_ns, out);
	return true;
}
#endif

static bool
glasses_dp_vk_get_display_dimensions(struct xrt_display_processor *xdp, float *out_width_m, float *out_height_m)
{
	(void)xdp;
	*out_width_m = g_glasses.geometry.width_m;
	*out_height_m = g_glasses.geometry.height_m;
	return true;
}

static bool
glasses_dp_vk_request_display_mode(struct xrt_display_processor *xdp, bool enable_3d)
{
	(void)xdp;
	if (enable_3d) {
		glasses_imu_request_sbs(true); // stay in SBS for the session; see the D3D11 DP
	}
	return true;
}

static bool
glasses_dp_vk_get_hardware_3d_state(struct xrt_display_processor *xdp, bool *out_is_3d)
{
	(void)xdp;
	int s = glasses_imu_get_sbs_state();
	if (s < 0) {
		return false;
	}
	*out_is_3d = s == 1;
	return true;
}

static VkRenderPass
glasses_dp_vk_get_render_pass(struct xrt_display_processor *xdp)
{
	return glasses_dp_vk(xdp)->render_pass;
}

static bool
glasses_dp_vk_is_alpha_native(struct xrt_display_processor *xdp)
{
	(void)xdp;
	return true;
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

static void
glasses_dp_vk_destroy(struct xrt_display_processor *xdp)
{
	struct glasses_dp_vk *dp = glasses_dp_vk(xdp);
	struct vk_bundle *vk = dp->vk;
	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(false);
	}
	if (vk != NULL) {
		if (dp->pipeline != VK_NULL_HANDLE) {
			vk->vkDestroyPipeline(vk->device, dp->pipeline, NULL);
		}
		if (dp->pipeline_layout != VK_NULL_HANDLE) {
			vk->vkDestroyPipelineLayout(vk->device, dp->pipeline_layout, NULL);
		}
		if (dp->desc_pool != VK_NULL_HANDLE) {
			vk->vkDestroyDescriptorPool(vk->device, dp->desc_pool, NULL); // frees desc_set
		}
		if (dp->desc_layout != VK_NULL_HANDLE) {
			vk->vkDestroyDescriptorSetLayout(vk->device, dp->desc_layout, NULL);
		}
		if (dp->sampler != VK_NULL_HANDLE) {
			vk->vkDestroySampler(vk->device, dp->sampler, NULL);
		}
		if (dp->render_pass != VK_NULL_HANDLE) {
			vk->vkDestroyRenderPass(vk->device, dp->render_pass, NULL);
		}
	}
	free(dp);
}


/*
 *
 * Pipeline creation (the sim_display_processor.c shape, one pipeline).
 *
 */

static VkResult
create_shader_module(struct vk_bundle *vk, const uint32_t *code, size_t size, VkShaderModule *out)
{
	VkShaderModuleCreateInfo info = {
	    .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
	    .codeSize = size,
	    .pCode = code,
	};
	return vk->vkCreateShaderModule(vk->device, &info, NULL, out);
}

static bool
create_pipeline_resources(struct glasses_dp_vk *dp, int32_t target_format)
{
	struct vk_bundle *vk = dp->vk;
	VkResult ret;

	// Render pass: whole target, cleared, handed to present.
	VkAttachmentDescription color = {
	    .format = (VkFormat)target_format,
	    .samples = VK_SAMPLE_COUNT_1_BIT,
	    .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
	    .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
	    .stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE,
	    .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
	    .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
	    .finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
	};
	VkAttachmentReference color_ref = {.attachment = 0, .layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
	VkSubpassDescription subpass = {
	    .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS,
	    .colorAttachmentCount = 1,
	    .pColorAttachments = &color_ref,
	};
	VkRenderPassCreateInfo rp_info = {
	    .sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO,
	    .attachmentCount = 1,
	    .pAttachments = &color,
	    .subpassCount = 1,
	    .pSubpasses = &subpass,
	};
	ret = vk->vkCreateRenderPass(vk->device, &rp_info, NULL, &dp->render_pass);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreateRenderPass failed: %d", ret);
		return false;
	}

	// One combined image sampler (the atlas).
	VkDescriptorSetLayoutBinding binding = {
	    .binding = 0,
	    .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
	    .descriptorCount = 1,
	    .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT,
	};
	VkDescriptorSetLayoutCreateInfo dsl_info = {
	    .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
	    .bindingCount = 1,
	    .pBindings = &binding,
	};
	ret = vk->vkCreateDescriptorSetLayout(vk->device, &dsl_info, NULL, &dp->desc_layout);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreateDescriptorSetLayout failed: %d", ret);
		return false;
	}

	VkPushConstantRange push = {
	    .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT,
	    .offset = 0,
	    .size = sizeof(struct glasses_warp_constants),
	};
	VkPipelineLayoutCreateInfo pl_info = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
	    .setLayoutCount = 1,
	    .pSetLayouts = &dp->desc_layout,
	    .pushConstantRangeCount = 1,
	    .pPushConstantRanges = &push,
	};
	ret = vk->vkCreatePipelineLayout(vk->device, &pl_info, NULL, &dp->pipeline_layout);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreatePipelineLayout failed: %d", ret);
		return false;
	}

	VkShaderModule vert = VK_NULL_HANDLE, frag = VK_NULL_HANDLE;
	if (create_shader_module(vk, shaders_fullscreen_vert, sizeof(shaders_fullscreen_vert), &vert) != VK_SUCCESS ||
	    create_shader_module(vk, shaders_glasses_warp_frag, sizeof(shaders_glasses_warp_frag), &frag) !=
	        VK_SUCCESS) {
		U_LOG_E("glasses VK: shader module creation failed");
		if (vert != VK_NULL_HANDLE) {
			vk->vkDestroyShaderModule(vk->device, vert, NULL);
		}
		return false;
	}

	VkPipelineShaderStageCreateInfo stages[2] = {
	    {
	        .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
	        .stage = VK_SHADER_STAGE_VERTEX_BIT,
	        .module = vert,
	        .pName = "main",
	    },
	    {
	        .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
	        .stage = VK_SHADER_STAGE_FRAGMENT_BIT,
	        .module = frag,
	        .pName = "main",
	    },
	};
	VkPipelineVertexInputStateCreateInfo vertex_input = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
	};
	VkPipelineInputAssemblyStateCreateInfo input_assembly = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
	    .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST,
	};
	VkPipelineViewportStateCreateInfo viewport_state = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
	    .viewportCount = 1,
	    .scissorCount = 1,
	};
	VkPipelineRasterizationStateCreateInfo raster = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
	    .polygonMode = VK_POLYGON_MODE_FILL,
	    .cullMode = VK_CULL_MODE_NONE,
	    .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
	    .lineWidth = 1.0f,
	};
	VkPipelineMultisampleStateCreateInfo multisample = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
	    .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT,
	};
	VkPipelineColorBlendAttachmentState blend_att = {
	    .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT |
	                      VK_COLOR_COMPONENT_A_BIT,
	};
	VkPipelineColorBlendStateCreateInfo blend = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
	    .attachmentCount = 1,
	    .pAttachments = &blend_att,
	};
	VkDynamicState dyn_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
	VkPipelineDynamicStateCreateInfo dynamic = {
	    .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
	    .dynamicStateCount = 2,
	    .pDynamicStates = dyn_states,
	};
	VkGraphicsPipelineCreateInfo pipe_info = {
	    .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
	    .stageCount = 2,
	    .pStages = stages,
	    .pVertexInputState = &vertex_input,
	    .pInputAssemblyState = &input_assembly,
	    .pViewportState = &viewport_state,
	    .pRasterizationState = &raster,
	    .pMultisampleState = &multisample,
	    .pColorBlendState = &blend,
	    .pDynamicState = &dynamic,
	    .layout = dp->pipeline_layout,
	    .renderPass = dp->render_pass,
	    .subpass = 0,
	};
	ret = vk->vkCreateGraphicsPipelines(vk->device, VK_NULL_HANDLE, 1, &pipe_info, NULL, &dp->pipeline);
	vk->vkDestroyShaderModule(vk->device, frag, NULL);
	vk->vkDestroyShaderModule(vk->device, vert, NULL);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreateGraphicsPipelines failed: %d", ret);
		return false;
	}

	VkSamplerCreateInfo sampler_info = {
	    .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
	    .magFilter = VK_FILTER_LINEAR,
	    .minFilter = VK_FILTER_LINEAR,
	    .mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR,
	    .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
	    .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
	    .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
	    .maxLod = 1.0f,
	};
	ret = vk->vkCreateSampler(vk->device, &sampler_info, NULL, &dp->sampler);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreateSampler failed: %d", ret);
		return false;
	}

	VkDescriptorPoolSize pool_size = {.type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, .descriptorCount = 1};
	VkDescriptorPoolCreateInfo pool_info = {
	    .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
	    .maxSets = 1,
	    .poolSizeCount = 1,
	    .pPoolSizes = &pool_size,
	};
	ret = vk->vkCreateDescriptorPool(vk->device, &pool_info, NULL, &dp->desc_pool);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkCreateDescriptorPool failed: %d", ret);
		return false;
	}
	VkDescriptorSetAllocateInfo alloc = {
	    .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
	    .descriptorPool = dp->desc_pool,
	    .descriptorSetCount = 1,
	    .pSetLayouts = &dp->desc_layout,
	};
	ret = vk->vkAllocateDescriptorSets(vk->device, &alloc, &dp->desc_set);
	if (ret != VK_SUCCESS) {
		U_LOG_E("glasses VK: vkAllocateDescriptorSets failed: %d", ret);
		return false;
	}
	return true;
}


/*
 *
 * Factory — matches xrt_dp_factory_vk_fn_t.
 *
 */

xrt_result_t
glasses_dp_factory_vk(void *vk_bundle,
                      void *vk_cmd_pool,
                      void *window_handle,
                      int32_t target_format,
                      struct xrt_display_processor **out_xdp)
{
	(void)vk_cmd_pool;
	(void)window_handle;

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
	dp->base.base.get_render_pass = glasses_dp_vk_get_render_pass;
	dp->base.base.get_predicted_eye_positions = glasses_dp_vk_get_predicted_eye_positions;
	dp->base.base.get_display_dimensions = glasses_dp_vk_get_display_dimensions;
	dp->base.base.request_display_mode = glasses_dp_vk_request_display_mode;
	dp->base.base.get_hardware_3d_state = glasses_dp_vk_get_hardware_3d_state;
#ifdef XRT_DP_VK_HAS_EYE_POSITIONS_AT
	dp->base.get_eye_positions_at = glasses_dp_vk_get_eye_positions_at;
#endif
#ifdef XRT_DP_VK_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_vk_get_scanout_caps;
#endif

	if (!create_pipeline_resources(dp, target_format)) {
		glasses_dp_vk_destroy(&dp->base.base);
		return XRT_ERROR_VULKAN;
	}

	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(true);
	}
	U_LOG_I("glasses VK: SBS warp DP created (%s-locked)",
	        glasses_pose_get_mode() == GLASSES_LOCK_WORLD ? "world" : "head");
	*out_xdp = &dp->base.base;
	return XRT_SUCCESS;
}
