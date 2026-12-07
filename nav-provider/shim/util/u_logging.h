// Copyright 2026, The DisplayXR Project
// SPDX-License-Identifier: Apache-2.0
/*!
 * @file
 * @brief  Stand-in for the runtime's util/u_logging.h (U_LOG_* only), so the IMU
 *         backends compile into the navigation provider without the runtime's
 *         aux library. Debug lines are dropped; the rest go to nav_log().
 */

#pragma once

#include "../../src/nav_os.h"

#define U_LOG_T(...) ((void)0)
#define U_LOG_D(...) ((void)0)
#define U_LOG_I(...) nav_log("info", __VA_ARGS__)
#define U_LOG_W(...) nav_log("warn", __VA_ARGS__)
#define U_LOG_E(...) nav_log("error", __VA_ARGS__)
