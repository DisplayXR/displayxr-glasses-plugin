// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  XREAL One / One Pro IMU over the glasses' USB network link.
 *
 * Unlike the Air family (HID), the One brings up a USB NCM network adapter when
 * plugged in (host 169.254.2.10, glasses 169.254.2.1) and streams fixed 134-byte
 * little-endian frames on TCP 52998. Read off the wire from a real XREAL One
 * (3318:0438) on 2026-12-06; no vendor SDK involved:
 *
 *     [0..1]    magic 0x28 0x36
 *     [14..21]  u64 device timestamp, ns
 *     [30]      frame type: 0x0B = IMU (~1 kHz), 0x04 = magnetometer (~400 Hz)
 *     IMU:      [34..45] gyro xyz f32 rad/s, [46..57] accel xyz f32 m/s^2,
 *               [58..69] mag (unset, -3200), [70..73] temperature f32 deg C
 *
 * The sensor frame is X right, Y down, Z forward, with the accelerometer
 * reading +g upward at rest; the body frame here is X right, Y up, Z back, so
 * both vectors map as (x, -y, -z). Checked by a wearer on a Leia SR panel
 * (turn, nod and tilt all in the right direction).
 *
 * Portable sockets (Winsock / POSIX), so the same file serves Windows, Linux
 * and Android, where the One's NCM link comes up the same way.
 */

// Sockets first: winsock2.h must precede any windows.h a runtime header pulls in.
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define SOCK_BAD INVALID_SOCKET
#define sock_close closesocket
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define SOCK_BAD (-1)
#define sock_close close
#endif

#include "imu_backend.h"

#include "os/os_time.h"
#include "util/u_logging.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define XO_HOST "169.254.2.1"
#define XO_PORT 52998
#define XO_FRAME 134
#define XO_TYPE_IMU 0x0B
#define XO_BUF (XO_FRAME * 256)
#define XO_CONNECT_TIMEOUT_MS 800

struct imu_xreal_one
{
	struct glasses_imu_backend base;
	sock_t s;
	uint8_t buf[XO_BUF];
	size_t len;
	//! host_ns - device_ns, the smallest seen (lowest-latency estimate), relaxed slowly.
	int64_t offset_ns;
	bool have_offset;
	int64_t last_ts;
};

static float
rd_f32(const uint8_t *p)
{
	float f;
	memcpy(&f, p, sizeof(f)); // little-endian on every target we build
	return f;
}

static uint64_t
rd_u64(const uint8_t *p)
{
	uint64_t v;
	memcpy(&v, p, sizeof(v));
	return v;
}

/*!
 * Wait up to @p timeout_ms for the socket to be readable (or writable when
 * @p write). 1 ready, 0 timeout, -1 error.
 */
static int
wait_sock(sock_t s, int timeout_ms, bool write)
{
	fd_set set;
	FD_ZERO(&set);
	FD_SET(s, &set);
	struct timeval tv = {timeout_ms / 1000, (timeout_ms % 1000) * 1000};
	int r = select((int)s + 1, write ? NULL : &set, write ? &set : NULL, NULL, &tv);
	return r < 0 ? -1 : (r > 0 ? 1 : 0);
}

static sock_t
connect_glasses(void)
{
	sock_t s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s == SOCK_BAD) {
		return SOCK_BAD;
	}
	struct sockaddr_in a;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(XO_PORT);
	inet_pton(AF_INET, XO_HOST, &a.sin_addr);

	// Non-blocking connect so an absent link costs XO_CONNECT_TIMEOUT_MS, not the OS's ~20 s.
#ifdef _WIN32
	u_long nb = 1;
	ioctlsocket(s, FIONBIO, &nb);
#else
	int fl = fcntl(s, F_GETFL, 0);
	fcntl(s, F_SETFL, fl | O_NONBLOCK);
#endif
	int r = connect(s, (struct sockaddr *)&a, sizeof(a));
	if (r != 0) {
#ifdef _WIN32
		bool pending = WSAGetLastError() == WSAEWOULDBLOCK;
#else
		bool pending = errno == EINPROGRESS;
#endif
		if (!pending || wait_sock(s, XO_CONNECT_TIMEOUT_MS, true) != 1) {
			sock_close(s);
			return SOCK_BAD;
		}
		int err = 0;
		socklen_t el = sizeof(err);
		getsockopt(s, SOL_SOCKET, SO_ERROR, (char *)&err, &el);
		if (err != 0) {
			sock_close(s);
			return SOCK_BAD;
		}
	}
	int one = 1;
	setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
	return s;
}

//! Next IMU frame from the buffer into @p out. true when one was produced.
static bool
take_frame(struct imu_xreal_one *x, struct glasses_imu_sample *out)
{
	size_t i = 0;
	bool got = false;
	while (!got && i + XO_FRAME <= x->len) {
		if (x->buf[i] != 0x28 || x->buf[i + 1] != 0x36) {
			i++; // resync
			continue;
		}
		const uint8_t *f = x->buf + i;
		i += XO_FRAME;
		if (f[30] != XO_TYPE_IMU) {
			continue;
		}
		int64_t dev = (int64_t)rd_u64(f + 14);
		int64_t now = os_monotonic_get_ns();
		// Device clock -> host clock. The smallest host-minus-device seen is the
		// frame with the least transport delay; relax it 1 us per sample so a
		// clock drift or a one-off early estimate can't pin it forever.
		int64_t off = now - dev;
		if (!x->have_offset || off < x->offset_ns) {
			x->offset_ns = off;
			x->have_offset = true;
		} else {
			x->offset_ns += 1000;
		}
		int64_t ts = dev + x->offset_ns;
		if (ts <= x->last_ts) {
			ts = x->last_ts + 1;
		}
		x->last_ts = ts;

		float g[3], a[3];
		for (int k = 0; k < 3; k++) {
			g[k] = rd_f32(f + 34 + 4 * k);
			a[k] = rd_f32(f + 46 + 4 * k);
		}
		out->timestamp_ns = ts;
		out->has_raw = true;
		out->has_orientation = false;
		// sensor (X right, Y down, Z forward) -> body (X right, Y up, Z back)
		out->gyro[0] = g[0];
		out->gyro[1] = -g[1];
		out->gyro[2] = -g[2];
		out->accel[0] = a[0];
		out->accel[1] = -a[1];
		out->accel[2] = -a[2];
		got = true;
	}
	if (i > 0) {
		memmove(x->buf, x->buf + i, x->len - i);
		x->len -= i;
	}
	return got;
}

static int
imu_xreal_one_read(struct glasses_imu_backend *b, struct glasses_imu_sample *out, int timeout_ms)
{
	struct imu_xreal_one *x = (struct imu_xreal_one *)b;

	if (take_frame(x, out)) {
		return 1;
	}
	int w = wait_sock(x->s, timeout_ms, false);
	if (w < 0) {
		return -1;
	}
	if (w == 0) {
		return 0;
	}
	if (x->len >= XO_BUF) {
		x->len = 0; // garbage with no magic: drop it
	}
	int n = recv(x->s, (char *)x->buf + x->len, (int)(XO_BUF - x->len), 0);
	if (n <= 0) {
		return -1; // closed or error: the glasses were unplugged
	}
	x->len += (size_t)n;
	return take_frame(x, out) ? 1 : 0;
}

static void
imu_xreal_one_destroy(struct glasses_imu_backend *b)
{
	struct imu_xreal_one *x = (struct imu_xreal_one *)b;
	if (x->s != SOCK_BAD) {
		sock_close(x->s);
	}
	free(x);
}

struct glasses_imu_backend *
glasses_imu_xreal_one_create(void)
{
#ifdef _WIN32
	static bool wsa_up = false;
	if (!wsa_up) {
		WSADATA wd;
		if (WSAStartup(MAKEWORD(2, 2), &wd) != 0) {
			return NULL;
		}
		wsa_up = true; // WSACleanup is left to process teardown
	}
#endif
	sock_t s = connect_glasses();
	if (s == SOCK_BAD) {
		U_LOG_D("glasses xreal-one: no IMU stream at %s:%d (link not up yet?)", XO_HOST, XO_PORT);
		return NULL;
	}
	struct imu_xreal_one *x = calloc(1, sizeof(*x));
	if (x == NULL) {
		sock_close(s);
		return NULL;
	}
	x->base.name = "xreal-one";
	x->base.read = imu_xreal_one_read;
	x->base.destroy = imu_xreal_one_destroy;
	x->s = s;
	U_LOG_I("glasses xreal-one: IMU stream connected (%s:%d)", XO_HOST, XO_PORT);
	return &x->base;
}
