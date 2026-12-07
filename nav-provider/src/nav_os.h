// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  The OS services the navigation provider needs, carried in-tree: it
 *         builds against the runtime's public headers only (no aux libraries),
 *         like displayxr-input-template.
 *
 * Clock: nav_now_ns() is the runtime's os_monotonic_get_ns() domain, with the
 * same formula (QPC ticks times a whole number of ns per tick on Windows), so
 * the timestamps the runtime asks poses for compare directly with ours.
 */

#pragma once

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <pthread.h>
#include <time.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

struct nav_mutex
{
#ifdef _WIN32
	SRWLOCK lock;
#else
	pthread_mutex_t m;
#endif
};

#ifdef _WIN32
#define NAV_MUTEX_INIT {SRWLOCK_INIT}
#else
#define NAV_MUTEX_INIT {PTHREAD_MUTEX_INITIALIZER}
#endif

static inline void
nav_mutex_lock(struct nav_mutex *mtx)
{
#ifdef _WIN32
	AcquireSRWLockExclusive(&mtx->lock);
#else
	pthread_mutex_lock(&mtx->m);
#endif
}

static inline void
nav_mutex_unlock(struct nav_mutex *mtx)
{
#ifdef _WIN32
	ReleaseSRWLockExclusive(&mtx->lock);
#else
	pthread_mutex_unlock(&mtx->m);
#endif
}

static inline int64_t
nav_now_ns(void)
{
#ifdef _WIN32
	static int64_t ns_per_tick = 0;
	if (ns_per_tick == 0) {
		LARGE_INTEGER freq;
		QueryPerformanceFrequency(&freq);
		ns_per_tick = 1000000000LL / freq.QuadPart;
	}
	LARGE_INTEGER qpc;
	QueryPerformanceCounter(&qpc);
	return qpc.QuadPart * ns_per_tick;
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000000000LL + (int64_t)ts.tv_nsec;
#endif
}

static inline void
nav_sleep_ns(int64_t ns)
{
	if (ns <= 0) {
		return;
	}
#ifdef _WIN32
	DWORD ms = (DWORD)((ns + 999999) / 1000000);
	Sleep(ms);
#else
	struct timespec ts = {(time_t)(ns / 1000000000LL), (long)(ns % 1000000000LL)};
	nanosleep(&ts, NULL);
#endif
}

//! One-off lifecycle lines only, never per frame. stderr + the debugger.
void
nav_log(const char *level, const char *fmt, ...);

#ifdef __cplusplus
}
#endif
