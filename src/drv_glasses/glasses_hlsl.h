// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  HLSL for the XR-glasses warp, shared by the D3D11 and D3D12 DPs so
 *         the two stay byte-identical. Compiled at run time with D3DCompile.
 *         The GLSL twin is shaders/glasses_warp.frag — keep them in step.
 *
 * The pixel shader's cbuffer b0 must match struct glasses_warp_constants
 * (glasses_interface.h). D3D11 binds it as a constant buffer, D3D12 as 28
 * root constants.
 */

#pragma once

static const char *const k_glasses_vs_hlsl = R"(
struct VS_OUTPUT {
    float4 pos : SV_Position;
    float2 uv  : TEXCOORD0;
};
VS_OUTPUT main(uint id : SV_VertexID) {
    VS_OUTPUT o;
    o.uv  = float2(id & 1, id >> 1);
    o.pos = float4(o.uv * float2(2, -2) + float2(-1, 1), 0, 1);
    return o;
}
)";

// Must match struct glasses_warp_constants (glasses_interface.h).
static const char *const k_glasses_ps_hlsl = R"(
cbuffer Warp : register(b0) {
    float4 H0[3];      // left eye homography rows (xyz used)
    float4 H1[3];      // right eye homography rows
    float  tile_cols;
    float  tile_rows;
    float  view_count;
    float  mono;
};
Texture2D    atlas_tex : register(t0);
SamplerState samp      : register(s0);

float4 main(float4 pos : SV_Position, float2 uv : TEXCOORD0) : SV_Target {
    float eye = 0.0;
    float2 puv = uv;
    if (mono < 0.5) {
        eye   = uv.x >= 0.5 ? 1.0 : 0.0;
        puv.x = uv.x * 2.0 - eye;
    }

    float3 p = float3(puv, 1.0);
    float3 h = (eye < 0.5)
        ? float3(dot(H0[0].xyz, p), dot(H0[1].xyz, p), dot(H0[2].xyz, p))
        : float3(dot(H1[0].xyz, p), dot(H1[1].xyz, p), dot(H1[2].xyz, p));
    if (h.z <= 1e-6) {
        return float4(0, 0, 0, 1);   // ray misses the virtual screen
    }
    float2 s = h.xy / h.z;
    if (any(s < 0.0) || any(s > 1.0)) {
        return float4(0, 0, 0, 1);   // outside the virtual screen
    }

    // 2D mode (one view) feeds both eyes; 3D picks the eye's tile.
    float tile = (view_count > 1.5) ? eye : 0.0;
    float col  = fmod(tile, tile_cols);
    float row  = floor(tile / tile_cols);

    // Keep bilinear taps inside the tile so neighbours don't bleed in.
    float aw, ah;
    atlas_tex.GetDimensions(aw, ah);
    float2 half_texel = float2(0.5 * tile_cols / aw, 0.5 * tile_rows / ah);
    s = clamp(s, half_texel, 1.0 - half_texel);

    float2 src = float2((col + s.x) / tile_cols, (row + s.y) / tile_rows);
    return atlas_tex.Sample(samp, src);
}
)";
