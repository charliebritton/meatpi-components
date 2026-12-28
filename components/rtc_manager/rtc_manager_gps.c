/*
 * This file is part of the MeatPi components project.
 *
 * Copyright (C) 2022-2026 MeatPi Electronics.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

/**
 * @file rtc_manager_gps.c
 * @brief PURE guard for the GNSS time (2026-12-28): when a fix's UTC may
 *        step the system clock (the rules are in rtc_manager_private.h).
 *        No RTOS, no clocks read here: host-testable.
 */
#include <string.h>

#include "rtc_manager_private.h"

void rtcm_gps_init(rtcm_gps_t *g)
{
    memset(g, 0, sizeof(*g));
}

rtcm_gps_verdict_t rtcm_gps_judge(rtcm_gps_t *g, int64_t gps_ms,
                                  int64_t wall_ms, int64_t mono_ms,
                                  bool clock_valid)
{
    if (gps_ms < RTCM_GPS_MIN_MS || gps_ms > RTCM_GPS_MAX_MS)
    {
        g->run = 0; /* a receiver that says 1980 breaks the run */
        g->have_last = false;
        return RTCM_GPS_REJECT;
    }

    if (!g->have_last || mono_ms - g->last_mono_ms > RTCM_GPS_MAX_GAP_MS)
    {
        g->run = 0;
        g->run_mono_ms = mono_ms;
    }

    g->have_last = true;
    g->last_mono_ms = mono_ms;
    g->run++;
    g->fixes++;
    g->have_drift = true;
    g->drift_ms = gps_ms - wall_ms;

    if (g->run < RTCM_GPS_MIN_FIXES)
    {
        return RTCM_GPS_WAIT;
    }

    if (!clock_valid)
    {
        return RTCM_GPS_STEP; /* 1970 + uptime: anything is better */
    }

    int64_t off = (g->drift_ms < 0) ? -g->drift_ms : g->drift_ms;

    if (off <= RTCM_GPS_TOLERANCE_MS)
    {
        return RTCM_GPS_AGREE;
    }

    if (g->stepped && mono_ms - g->step_mono_ms < RTCM_GPS_HOLDOFF_MS)
    {
        return RTCM_GPS_WAIT;
    }

    if (mono_ms - g->run_mono_ms < RTCM_GPS_SETTLE_MS)
    {
        return RTCM_GPS_WAIT;
    }

    return RTCM_GPS_STEP;
}

void rtcm_gps_stepped(rtcm_gps_t *g, int64_t mono_ms)
{
    g->stepped = true;
    g->step_mono_ms = mono_ms;
    g->steps++;
    g->drift_ms = 0;
}
