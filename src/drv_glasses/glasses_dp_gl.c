// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  OpenGL display processor for XR glasses: SBS repack + per-eye
 *         homography warp (Windows via GLAD; macOS via the system gl3.h).
 *
 * Same warp as the D3D and Vulkan DPs, with GL's bottom-left origin handled
 * explicitly on BOTH sides — the trap the runtime's GL DP contract warns about
 * (xrt_display_processor_gl.h, #1625):
 *  - output: the homography works in panel uv with v DOWN, so the fragment's
 *    panel v is 1 - (its GL v);
 *  - input: view i (tile row r) lives at GL atlas
 *    v = (local_v + (tile_rows - 1 - r)) / tile_rows with local_v measured from
 *    the tile's BOTTOM, i.e. local_v = 1 - (screen v, which is v-down).
 * Both are no-ops for the common 2x1 / 1x1 layouts' row index, but the v flip
 * is not: get either wrong and the image is upside down.
 *
 * GLAD is loaded into THIS module (aux_ogl is a static lib, so the plug-in has
 * its own function-pointer table that the runtime never fills) — the trap the
 * runtime's sim_display and the Leia plug-in both hit.
 *
 * @ingroup drv_glasses
 */

#include "xrt/xrt_config_os.h"

#include "glasses_interface.h"
#include "imu/imu_backend.h"

#include "xrt/xrt_display_metrics.h"
#include "xrt/xrt_display_processor_gl.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#ifdef XRT_OS_WINDOWS
#include <windows.h> // before glad: LoadLibrary/GetProcAddress for the per-module GLAD load
#include "ogl/ogl_api.h"
#elif defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl3.h>
#else
#include "ogl/ogl_api.h"
#endif

#include <stdlib.h>
#include <string.h>


static const char *k_vs =
    "#version 330 core\n"
    "out vec2 v_uv;\n"
    "void main() {\n"
    "    float x = float((gl_VertexID & 1) << 2);\n"
    "    float y = float((gl_VertexID & 2) << 1);\n"
    "    v_uv = vec2(x * 0.5, y * 0.5);\n" // GL uv: (0,0) = BOTTOM-left
    "    gl_Position = vec4(x - 1.0, y - 1.0, 0.0, 1.0);\n"
    "}\n";

// Same math as glasses_hlsl.h and shaders/glasses_warp.frag; only the two
// origin flips differ (see the file comment).
static const char *k_fs =
    "#version 330 core\n"
    "uniform sampler2D u_atlas;\n"
    "uniform vec4 u_h0[3];\n"     // left-eye homography rows (xyz used)
    "uniform vec4 u_h1[3];\n"     // right-eye homography rows
    "uniform vec4 u_params;\n"    // tile_cols, tile_rows, view_count, mono
    "in vec2 v_uv;\n"
    "out vec4 o_color;\n"
    "void main() {\n"
    "    float tile_cols = u_params.x;\n"
    "    float tile_rows = u_params.y;\n"
    "    float eye = 0.0;\n"
    "    vec2 puv = vec2(v_uv.x, 1.0 - v_uv.y);\n" // flip 1: panel uv is v-down
    "    if (u_params.w < 0.5) {\n"
    "        eye = puv.x >= 0.5 ? 1.0 : 0.0;\n"
    "        puv.x = puv.x * 2.0 - eye;\n"
    "    }\n"
    "    vec3 p = vec3(puv, 1.0);\n"
    "    vec3 h = (eye < 0.5)\n"
    "        ? vec3(dot(u_h0[0].xyz, p), dot(u_h0[1].xyz, p), dot(u_h0[2].xyz, p))\n"
    "        : vec3(dot(u_h1[0].xyz, p), dot(u_h1[1].xyz, p), dot(u_h1[2].xyz, p));\n"
    "    if (h.z <= 1e-6) { o_color = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
    "    vec2 s = h.xy / h.z;\n" // virtual-screen uv, v-down
    "    if (any(lessThan(s, vec2(0.0))) || any(greaterThan(s, vec2(1.0)))) {\n"
    "        o_color = vec4(0.0, 0.0, 0.0, 1.0); return;\n"
    "    }\n"
    "    float tile = (u_params.z > 1.5) ? eye : 0.0;\n"
    "    float col = mod(tile, tile_cols);\n"
    "    float row = floor(tile / tile_cols);\n"
    "    vec2 atlas_size = vec2(textureSize(u_atlas, 0));\n"
    "    vec2 half_texel = vec2(0.5 * tile_cols / atlas_size.x, 0.5 * tile_rows / atlas_size.y);\n"
    "    s = clamp(s, half_texel, vec2(1.0) - half_texel);\n"
    "    float local_v = 1.0 - s.y;\n" // flip 2: GL tile v is measured from the bottom
    "    vec2 src = vec2((col + s.x) / tile_cols, (local_v + (tile_rows - 1.0 - row)) / tile_rows);\n"
    "    o_color = texture(u_atlas, src);\n"
    "}\n";

struct glasses_dp_gl
{
	struct xrt_display_processor_gl base;
	GLuint program;
	GLuint vao;
	GLint loc_atlas, loc_h0, loc_h1, loc_params;
	bool requested_sbs; //!< AUTO_SBS asked for 3D at creation; undo it on destroy.
};

static inline struct glasses_dp_gl *
glasses_dp(struct xrt_display_processor_gl *xdp)
{
	return (struct glasses_dp_gl *)xdp;
}


/*
 *
 * Per-frame.
 *
 */

static void
glasses_dp_gl_process_atlas(struct xrt_display_processor_gl *xdp,
                            uint32_t atlas_texture,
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
	// SCANOUT scope: the whole panel is the canvas (see glasses_dp_d3d11.cpp).
	(void)canvas_offset_x;
	(void)canvas_offset_y;
	(void)canvas_width;
	(void)canvas_height;

	struct glasses_dp_gl *dp = glasses_dp(xdp);
	if (dp->program == 0) {
		return;
	}

	glasses_settings_poll();

	struct glasses_warp_constants c;
	glasses_dp_compute_warp(tile_columns * tile_rows, tile_columns, tile_rows, target_width, target_height, &c);

	// The caller bound the target framebuffer; draw over all of it.
	glViewport(0, 0, (GLsizei)target_width, (GLsizei)target_height);

	glUseProgram(dp->program);
	glActiveTexture(GL_TEXTURE0);
	glBindTexture(GL_TEXTURE_2D, (GLuint)atlas_texture);
	glUniform1i(dp->loc_atlas, 0);
	glUniform4fv(dp->loc_h0, 3, &c.h[0][0][0]);
	glUniform4fv(dp->loc_h1, 3, &c.h[1][0][0]);
	glUniform4f(dp->loc_params, c.tile_cols, c.tile_rows, c.view_count, c.mono);

	glBindVertexArray(dp->vao);
	glDrawArrays(GL_TRIANGLES, 0, 3);
	glBindVertexArray(0);

	glUseProgram(0);
	glBindTexture(GL_TEXTURE_2D, 0);
}


/*
 *
 * Optional slots.
 *
 */

static bool
glasses_dp_gl_get_predicted_eye_positions(struct xrt_display_processor_gl *xdp, struct xrt_eye_positions *out)
{
	(void)xdp;
	int64_t target = os_monotonic_get_ns() + (int64_t)(g_glasses.settings.prediction_ms * 1e6f);
	glasses_dp_fill_eye_positions(target, out);
	return true;
}

#ifdef XRT_DP_GL_HAS_EYE_POSITIONS_AT
static bool
glasses_dp_gl_get_eye_positions_at(struct xrt_display_processor_gl *xdp, int64_t target_ns, struct xrt_eye_positions *out)
{
	(void)xdp;
	glasses_dp_fill_eye_positions(target_ns, out);
	return true;
}
#endif

static bool
glasses_dp_gl_get_display_dimensions(struct xrt_display_processor_gl *xdp, float *out_width_m, float *out_height_m)
{
	(void)xdp;
	*out_width_m = g_glasses.geometry.width_m;
	*out_height_m = g_glasses.geometry.height_m;
	return true;
}

static bool
glasses_dp_gl_request_display_mode(struct xrt_display_processor_gl *xdp, bool enable_3d)
{
	(void)xdp;
	if (enable_3d) {
		glasses_imu_request_sbs(true); // stay in SBS for the session; see the D3D11 DP
	}
	return true;
}

static bool
glasses_dp_gl_get_hardware_3d_state(struct xrt_display_processor_gl *xdp, bool *out_is_3d)
{
	(void)xdp;
	int s = glasses_imu_get_sbs_state();
	if (s < 0) {
		return false;
	}
	*out_is_3d = s == 1;
	return true;
}

#ifdef XRT_DP_GL_HAS_SCANOUT_CAPS
static bool
glasses_dp_gl_get_scanout_caps(struct xrt_display_processor_gl *xdp, struct xrt_dp_scanout_caps *out_caps)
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
glasses_dp_gl_is_alpha_native(struct xrt_display_processor_gl *xdp)
{
	(void)xdp;
	return true;
}

static void
glasses_dp_gl_destroy(struct xrt_display_processor_gl *xdp)
{
	struct glasses_dp_gl *dp = glasses_dp(xdp);
	if (dp->requested_sbs) {
		glasses_imu_request_sbs(false);
	}
	if (dp->program != 0) {
		glDeleteProgram(dp->program);
	}
	if (dp->vao != 0) {
		glDeleteVertexArrays(1, &dp->vao);
	}
	free(dp);
}


/*
 *
 * Creation.
 *
 */

static GLuint
compile_shader(GLenum type, const char *src)
{
	GLuint s = glCreateShader(type);
	glShaderSource(s, 1, &src, NULL);
	glCompileShader(s);
	GLint ok = 0;
	glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
	if (!ok) {
		char log_buf[1024];
		glGetShaderInfoLog(s, sizeof(log_buf), NULL, log_buf);
		U_LOG_E("glasses GL: shader compile error: %s", log_buf);
		glDeleteShader(s);
		return 0;
	}
	return s;
}

static GLuint
create_program(void)
{
	GLuint vs = compile_shader(GL_VERTEX_SHADER, k_vs);
	if (vs == 0) {
		return 0;
	}
	GLuint fs = compile_shader(GL_FRAGMENT_SHADER, k_fs);
	if (fs == 0) {
		glDeleteShader(vs);
		return 0;
	}
	GLuint prog = glCreateProgram();
	glAttachShader(prog, vs);
	glAttachShader(prog, fs);
	glLinkProgram(prog);
	glDeleteShader(vs);
	glDeleteShader(fs);
	GLint ok = 0;
	glGetProgramiv(prog, GL_LINK_STATUS, &ok);
	if (!ok) {
		char log_buf[1024];
		glGetProgramInfoLog(prog, sizeof(log_buf), NULL, log_buf);
		U_LOG_E("glasses GL: program link error: %s", log_buf);
		glDeleteProgram(prog);
		return 0;
	}
	return prog;
}

#ifdef XRT_OS_WINDOWS
//! wglGetProcAddress first, then opengl32.dll — the runtime GL compositor's order.
static GLADapiproc
glasses_gl_get_proc_addr(void *userptr, const char *name)
{
	GLADapiproc ret = (GLADapiproc)wglGetProcAddress(name);
	if (ret == NULL) {
		ret = (GLADapiproc)GetProcAddress((HMODULE)userptr, name);
	}
	return ret;
}

//! Fill THIS module's GLAD table, once. The compositor has made its GL context
//! current before calling the factory.
static bool
glasses_gl_ensure_glad_loaded(void)
{
	static int loaded = 0;
	if (loaded != 0) {
		return true;
	}
	HMODULE opengl_dll = LoadLibraryW(L"opengl32.dll");
	if (opengl_dll == NULL) {
		U_LOG_E("glasses GL: LoadLibrary(opengl32.dll) failed (%lu)", GetLastError());
		return false;
	}
	int v = gladLoadGLUserPtr(glasses_gl_get_proc_addr, opengl_dll);
	if (v == 0) {
		U_LOG_E("glasses GL: gladLoadGLUserPtr failed — is a GL context current?");
		FreeLibrary(opengl_dll);
		return false;
	}
	// opengl32.dll stays referenced: GLAD's pointers point into it.
	loaded = v;
	U_LOG_I("glasses GL: GLAD loaded for the plug-in module (GL %d.%d)", GLAD_VERSION_MAJOR(v),
	        GLAD_VERSION_MINOR(v));
	return true;
}
#endif

xrt_result_t
glasses_dp_factory_gl(void *window_handle, struct xrt_display_processor_gl **out_xdp)
{
	(void)window_handle;
	if (out_xdp == NULL) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
#ifdef XRT_OS_WINDOWS
	if (!glasses_gl_ensure_glad_loaded()) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
#endif

	struct glasses_dp_gl *dp = calloc(1, sizeof(*dp));
	if (dp == NULL) {
		return XRT_ERROR_ALLOCATION;
	}
	dp->base.struct_size = (uint32_t)sizeof(struct xrt_display_processor_gl);
	dp->base.process_atlas = glasses_dp_gl_process_atlas;
	dp->base.destroy = glasses_dp_gl_destroy;
	dp->base.get_predicted_eye_positions = glasses_dp_gl_get_predicted_eye_positions;
	dp->base.request_display_mode = glasses_dp_gl_request_display_mode;
	dp->base.get_hardware_3d_state = glasses_dp_gl_get_hardware_3d_state;
	dp->base.get_display_dimensions = glasses_dp_gl_get_display_dimensions;
	dp->base.is_alpha_native = glasses_dp_gl_is_alpha_native;
#ifdef XRT_DP_GL_HAS_EYE_POSITIONS_AT
	dp->base.get_eye_positions_at = glasses_dp_gl_get_eye_positions_at;
#endif
#ifdef XRT_DP_GL_HAS_SCANOUT_CAPS
	dp->base.get_scanout_caps = glasses_dp_gl_get_scanout_caps;
#endif

	dp->program = create_program();
	if (dp->program == 0) {
		glasses_dp_gl_destroy(&dp->base);
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	dp->loc_atlas = glGetUniformLocation(dp->program, "u_atlas");
	dp->loc_h0 = glGetUniformLocation(dp->program, "u_h0");
	dp->loc_h1 = glGetUniformLocation(dp->program, "u_h1");
	dp->loc_params = glGetUniformLocation(dp->program, "u_params");
	glGenVertexArrays(1, &dp->vao); // core profile: drawing needs a bound VAO, even an empty one

	if (g_glasses.settings.auto_sbs) {
		glasses_imu_request_sbs(true);
		dp->requested_sbs = true;
	}
	U_LOG_I("glasses GL: SBS warp DP created (%s-locked)",
	        glasses_pose_get_mode() == GLASSES_LOCK_WORLD ? "world" : "head");
	*out_xdp = &dp->base;
	return XRT_SUCCESS;
}
