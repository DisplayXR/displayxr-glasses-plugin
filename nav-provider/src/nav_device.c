// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  The navigation device: XRT_DEVICE_TYPE_NAVIGATION, serving
 *         XRT_INPUT_GENERIC_NAVIGATION_POSE (N(t), the wearer's head
 *         orientation in F) and XRT_INPUT_GENERIC_NAVIGATION_RECENTER (a
 *         durable level). Discovery spec §4b.3.
 *
 * Rotation only: N's position is F's origin, sent with POSITION_VALID set (the
 * same convention as net_input's NAV for a rotation-only source).
 *
 * ABI note: `struct xrt_device` is not covered by the input-plugin ABI version,
 * so every slot of the header this was built against is filled, and the
 * provider must be rebuilt against the runtime release it targets.
 */

#include "nav.h"
#include "nav_os.h"

#include "xrt/xrt_tracking.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

//! A pose older than this is stale: the rig holds (validity), the role stays (presence).
#define NAV_STALE_NS (100LL * 1000 * 1000)
//! Forward prediction cap.
#define NAV_PREDICT_MAX_NS (50LL * 1000 * 1000)

enum nav_input_index
{
	IN_NAV_POSE,
	IN_NAV_RECENTER,
	IN_COUNT,
};

struct nav_device
{
	struct xrt_device base;
	struct xrt_tracking_origin origin;
	struct xrt_input inputs[IN_COUNT];
};

static inline struct nav_device *
nav_device(struct xrt_device *xdev)
{
	return (struct nav_device *)xdev;
}

//! q (x, y, z, w) advanced by angular velocity omega (world frame) over dt.
static void
predict(const float q[4], const float omega[3], double dt, struct xrt_quat *out)
{
	double wx = omega[0], wy = omega[1], wz = omega[2];
	double mag = sqrt(wx * wx + wy * wy + wz * wz);
	double angle = mag * dt;
	if (angle < 1e-9) {
		out->x = q[0], out->y = q[1], out->z = q[2], out->w = q[3];
		return;
	}
	double s = sin(angle * 0.5) / mag;
	double d[4] = {wx * s, wy * s, wz * s, cos(angle * 0.5)}; // x y z w
	// world-frame increment: d * q
	double x = d[3] * q[0] + d[0] * q[3] + d[1] * q[2] - d[2] * q[1];
	double y = d[3] * q[1] - d[0] * q[2] + d[1] * q[3] + d[2] * q[0];
	double z = d[3] * q[2] + d[0] * q[1] - d[1] * q[0] + d[2] * q[3];
	double w = d[3] * q[3] - d[0] * q[0] - d[1] * q[1] - d[2] * q[2];
	double n = sqrt(x * x + y * y + z * z + w * w);
	out->x = (float)(x / n), out->y = (float)(y / n), out->z = (float)(z / n), out->w = (float)(w / n);
}

static xrt_result_t
nav_update_inputs(struct xrt_device *xdev)
{
	struct nav_device *nd = nav_device(xdev);
	struct nav_snapshot s;
	nav_transport_snapshot(&s);
	const int64_t now = nav_now_ns();

	nd->inputs[IN_NAV_POSE].active = s.connected;
	nd->inputs[IN_NAV_POSE].timestamp = now;

	// Durable level with timestamp, never cleared (§4b.3).
	struct xrt_input *rc = &nd->inputs[IN_NAV_RECENTER];
	if (s.recenter_ns == 0) {
		rc->active = false;
		rc->value.boolean = false;
		rc->timestamp = now;
	} else {
		rc->active = true;
		rc->value.boolean = true;
		rc->timestamp = s.recenter_ns;
	}
	return XRT_SUCCESS;
}

static xrt_result_t
nav_get_tracked_pose(struct xrt_device *xdev,
                     enum xrt_input_name name,
                     int64_t at_timestamp_ns,
                     struct xrt_space_relation *out_relation)
{
	(void)xdev;
	memset(out_relation, 0, sizeof(*out_relation));
	out_relation->pose.orientation.w = 1.0f;
	if (name != XRT_INPUT_GENERIC_NAVIGATION_POSE) {
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	struct nav_snapshot s;
	nav_transport_snapshot(&s);
	if (!s.have) {
		return XRT_SUCCESS; // no pose yet: flags 0 = hold the rig
	}

	double dt = (double)(at_timestamp_ns - s.ts_ns) * 1e-9;
	if (dt < 0.0) {
		dt = 0.0; // one latched sample: no history to interpolate in
	}
	if (dt > NAV_PREDICT_MAX_NS * 1e-9) {
		dt = NAV_PREDICT_MAX_NS * 1e-9;
	}
	predict(s.q, s.omega, dt, &out_relation->pose.orientation);
	out_relation->angular_velocity.x = s.omega[0];
	out_relation->angular_velocity.y = s.omega[1];
	out_relation->angular_velocity.z = s.omega[2];

	const bool fresh = s.connected && (nav_now_ns() - s.ts_ns) <= NAV_STALE_NS;
	if (fresh) {
		out_relation->relation_flags = (enum xrt_space_relation_flags)(
		    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
		    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT |
		    XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
	}
	return XRT_SUCCESS;
}

static void
nav_destroy(struct xrt_device *xdev)
{
	free(nav_device(xdev)); // the transport is process-scoped and stays up
}


/*
 *
 * Every other slot: "not implemented". The runtime's inline helpers call them
 * without a NULL check, so none may be left NULL.
 *
 */

static xrt_result_t
ni_get_hand_tracking(struct xrt_device *x, enum xrt_input_name n, int64_t t, struct xrt_hand_joint_set *o, int64_t *ot)
{
	(void)x, (void)n, (void)t, (void)o, (void)ot;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_face_tracking(struct xrt_device *x, enum xrt_input_name n, int64_t t, struct xrt_facial_expression_set *o)
{
	(void)x, (void)n, (void)t, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_body_skeleton(struct xrt_device *x, enum xrt_input_name n, struct xrt_body_skeleton *o)
{
	(void)x, (void)n, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_body_joints(struct xrt_device *x, enum xrt_input_name n, int64_t t, struct xrt_body_joint_set *o)
{
	(void)x, (void)n, (void)t, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_reset_body_calibration(struct xrt_device *x)
{
	(void)x;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_body_calibration(struct xrt_device *x, float h)
{
	(void)x, (void)h;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_output(struct xrt_device *x, enum xrt_output_name n, const struct xrt_output_value *v)
{
	(void)x, (void)n, (void)v;
	return XRT_SUCCESS; // no outputs; never an error for the app
}
static xrt_result_t
ni_get_output_limits(struct xrt_device *x, struct xrt_output_limits *l)
{
	(void)x, (void)l;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_presence(struct xrt_device *x, bool *p)
{
	(void)x, (void)p;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_begin_plane_detection(struct xrt_device *x,
                         const struct xrt_plane_detector_begin_info_ext *b,
                         uint64_t id,
                         uint64_t *oid)
{
	(void)x, (void)b, (void)id, (void)oid;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_destroy_plane_detection(struct xrt_device *x, uint64_t id)
{
	(void)x, (void)id;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_get_plane_detection_state(struct xrt_device *x, uint64_t id, enum xrt_plane_detector_state_ext *o)
{
	(void)x, (void)id, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static enum xrt_result
ni_get_plane_detections(struct xrt_device *x, uint64_t id, struct xrt_plane_detections_ext *o)
{
	(void)x, (void)id, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_view_poses(struct xrt_device *x,
                  const struct xrt_vec3 *e,
                  int64_t t,
                  uint32_t c,
                  struct xrt_space_relation *h,
                  struct xrt_fov *f,
                  struct xrt_pose *p)
{
	(void)x, (void)e, (void)t, (void)c, (void)h, (void)f, (void)p;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_compute_distortion(struct xrt_device *x, uint32_t v, float u, float w, struct xrt_uv_triplet *o)
{
	(void)x, (void)v, (void)u, (void)w, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_visibility_mask(struct xrt_device *x, enum xrt_visibility_mask_type t, uint32_t v, struct xrt_visibility_mask **o)
{
	(void)x, (void)t, (void)v, (void)o;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_ref_space_usage(struct xrt_device *x, enum xrt_reference_space_type t, enum xrt_input_name n, bool u)
{
	(void)x, (void)t, (void)n, (void)u;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static bool
ni_is_form_factor_available(struct xrt_device *x, enum xrt_form_factor f)
{
	(void)x, (void)f;
	return false;
}
static xrt_result_t
ni_get_battery_status(struct xrt_device *x, bool *p, bool *c, float *ch)
{
	(void)x, (void)p, (void)c, (void)ch;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_brightness(struct xrt_device *x, float *b)
{
	(void)x, (void)b;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_brightness(struct xrt_device *x, float b, bool r)
{
	(void)x, (void)b, (void)r;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_begin_feature(struct xrt_device *x, enum xrt_device_feature_type t)
{
	(void)x, (void)t;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_end_feature(struct xrt_device *x, enum xrt_device_feature_type t)
{
	(void)x, (void)t;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_set_property(struct xrt_device *x, enum xrt_device_property_id p, int32_t v)
{
	(void)x, (void)p, (void)v;
	return XRT_ERROR_NOT_IMPLEMENTED;
}
static xrt_result_t
ni_get_property(struct xrt_device *x, enum xrt_device_property_id p, int32_t *v)
{
	(void)x, (void)p, (void)v;
	return XRT_ERROR_NOT_IMPLEMENTED;
}

struct xrt_device *
nav_device_create(void)
{
	struct nav_device *nd = calloc(1, sizeof(*nd));
	if (nd == NULL) {
		return NULL;
	}
	struct xrt_device *x = &nd->base;

	// A navigation device binds no interaction profile: the rig composer reads
	// it, never the action system (as net_input / sim_input).
	x->name = XRT_DEVICE_INVALID;
	x->device_type = XRT_DEVICE_TYPE_NAVIGATION;

	// TYPE_OTHER: N lives in the provider's private frame F, which the runtime
	// aligns against rather than anchors.
	nd->origin.type = XRT_TRACKING_TYPE_OTHER;
	snprintf(nd->origin.name, sizeof(nd->origin.name), "%s", "DisplayXR Glasses Navigation Frame");
	nd->origin.initial_offset.orientation.w = 1.0f;
	x->tracking_origin = &nd->origin;

	snprintf(x->str, sizeof(x->str), "%s", "DisplayXR Glasses navigation");
	snprintf(x->serial, sizeof(x->serial), "%s", "GLASSES-NAV");

	x->input_count = IN_COUNT;
	x->inputs = nd->inputs;
	nd->inputs[IN_NAV_POSE].name = XRT_INPUT_GENERIC_NAVIGATION_POSE;
	nd->inputs[IN_NAV_RECENTER].name = XRT_INPUT_GENERIC_NAVIGATION_RECENTER;
	x->output_count = 0;
	x->outputs = NULL;
	x->binding_profile_count = 0;
	x->binding_profiles = NULL;

	x->supported.orientation_tracking = true;
	x->supported.position_tracking = true;

	x->update_inputs = nav_update_inputs;
	x->get_tracked_pose = nav_get_tracked_pose;
	x->destroy = nav_destroy;

	x->get_hand_tracking = ni_get_hand_tracking;
	x->get_face_tracking = ni_get_face_tracking;
	x->get_body_skeleton = ni_get_body_skeleton;
	x->get_body_joints = ni_get_body_joints;
	x->reset_body_tracking_calibration_meta = ni_reset_body_calibration;
	x->set_body_tracking_calibration_override_meta = ni_set_body_calibration;
	x->set_output = ni_set_output;
	x->get_output_limits = ni_get_output_limits;
	x->get_presence = ni_get_presence;
	x->begin_plane_detection_ext = ni_begin_plane_detection;
	x->destroy_plane_detection_ext = ni_destroy_plane_detection;
	x->get_plane_detection_state_ext = ni_get_plane_detection_state;
	x->get_plane_detections_ext = ni_get_plane_detections;
	x->get_view_poses = ni_get_view_poses;
	x->compute_distortion = ni_compute_distortion;
	x->get_visibility_mask = ni_get_visibility_mask;
	x->ref_space_usage = ni_ref_space_usage;
	x->is_form_factor_available = ni_is_form_factor_available;
	x->get_battery_status = ni_get_battery_status;
	x->get_brightness = ni_get_brightness;
	x->set_brightness = ni_set_brightness;
	x->begin_feature = ni_begin_feature;
	x->end_feature = ni_end_feature;
	x->set_property = ni_set_property;
	x->get_property = ni_get_property;
	return x;
}
