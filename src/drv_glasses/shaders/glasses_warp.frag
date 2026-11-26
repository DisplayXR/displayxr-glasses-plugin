// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
//
// XR-glasses output: SBS repack + per-eye homography warp. The Vulkan twin of
// the HLSL in glasses_dp_d3d11.cpp — keep the two identical.
//
// Each panel pixel's eye-local uv goes through that eye's homography to
// virtual-screen uv, which is exactly the uv of the Kooima-rendered view tile.
// Rays that miss the virtual screen are black (see-through on the glasses).
// Head-locked mode passes identity homographies: a plain SBS repack.

#version 450

layout(binding = 0) uniform sampler2D atlas_tex;

// Must match struct glasses_warp_constants (glasses_interface.h): 112 bytes,
// within the 128 bytes of push constants every Vulkan device guarantees.
layout(push_constant, std430) uniform Warp {
	vec4 H0[3];      // left-eye homography rows (xyz used)
	vec4 H1[3];      // right-eye homography rows
	float tile_cols;
	float tile_rows;
	float view_count;
	float mono;      // 1 = one image for both eyes (glasses in 2D mode)
} w;

layout(location = 0) in vec2 in_uv;
layout(location = 0) out vec4 out_color;

void main()
{
	float eye = 0.0;
	vec2 puv = in_uv;
	if (w.mono < 0.5) {
		eye = in_uv.x >= 0.5 ? 1.0 : 0.0;
		puv.x = in_uv.x * 2.0 - eye;
	}

	vec3 p = vec3(puv, 1.0);
	vec3 h = (eye < 0.5)
	    ? vec3(dot(w.H0[0].xyz, p), dot(w.H0[1].xyz, p), dot(w.H0[2].xyz, p))
	    : vec3(dot(w.H1[0].xyz, p), dot(w.H1[1].xyz, p), dot(w.H1[2].xyz, p));
	if (h.z <= 1e-6) {
		out_color = vec4(0.0, 0.0, 0.0, 1.0); // ray misses the virtual screen
		return;
	}
	vec2 s = h.xy / h.z;
	if (any(lessThan(s, vec2(0.0))) || any(greaterThan(s, vec2(1.0)))) {
		out_color = vec4(0.0, 0.0, 0.0, 1.0); // outside the virtual screen
		return;
	}

	// 2D mode (one view) feeds both eyes; 3D picks the eye's tile.
	float tile = (w.view_count > 1.5) ? eye : 0.0;
	float col = mod(tile, w.tile_cols);
	float row = floor(tile / w.tile_cols);

	// Keep bilinear taps inside the tile so neighbours don't bleed in.
	vec2 atlas_size = vec2(textureSize(atlas_tex, 0));
	vec2 half_texel = vec2(0.5 * w.tile_cols / atlas_size.x, 0.5 * w.tile_rows / atlas_size.y);
	s = clamp(s, half_texel, vec2(1.0) - half_texel);

	vec2 src = vec2((col + s.x) / w.tile_cols, (row + s.y) / w.tile_rows);
	out_color = texture(atlas_tex, src);
}
