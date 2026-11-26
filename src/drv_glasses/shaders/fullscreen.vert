// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
//
// Fullscreen triangle, no vertex buffer. out_uv is (0,0) at the top-left of the
// viewport and (1,1) at the bottom-right (Vulkan NDC +Y is down), which is the
// panel-uv convention of glasses_homography.

#version 450

layout(location = 0) out vec2 out_uv;

void main()
{
	vec2 uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
	gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);
	out_uv = uv;
}
