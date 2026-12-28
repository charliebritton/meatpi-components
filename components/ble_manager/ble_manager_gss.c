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
 * @file ble_manager_gss.c
 * @brief PURE value codec of the two Bluetooth SIG services the device
 *        serves beside FFF0 (2026-12-28): Current Time (0x1805, the
 *        characteristic 0x2A2B and the Local Time Information 0x2A0F) and
 *        Location and Navigation (0x1819, Location and Speed 0x2A67 and
 *        LN Feature 0x2A6A). Byte layouts per the GATT Specification
 *        Supplement; little-endian throughout. No BT stack, no clocks
 *        read here: host-testable. The NimBLE side is
 *        ble_manager_gatt_gss.c; the contract BLE_API.md section 3.3.
 */
#include <math.h>
#include <string.h>
#include <time.h>

#include "ble_manager_private.h"

static void put_u16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void put_u24(uint8_t *p, uint32_t v)
{
    put_u16(p, v);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    put_u16(p, v);
    put_u16(p + 2, v >> 16);
}

/* x * scale rounded half away from zero, clamped to [lo, hi] */
static int64_t scaled(double x, double scale, int64_t lo, int64_t hi)
{
    double v = x * scale;

    v = (v >= 0.0) ? v + 0.5 : v - 0.5;

    if (v < (double)lo)
    {
        return lo;
    }

    if (v > (double)hi)
    {
        return hi;
    }

    return (int64_t)v;
}

void blm_cts_encode(int64_t epoch_ms, bool valid, uint8_t adjust,
                    uint8_t out[BLM_CTS_LEN])
{
    memset(out, 0, BLM_CTS_LEN);

    if (valid && epoch_ms >= 0)
    {
        time_t secs = (time_t)(epoch_ms / 1000);
        struct tm t;

        gmtime_r(&secs, &t);
        put_u16(&out[0], (uint32_t)(t.tm_year + 1900));
        out[2] = (uint8_t)(t.tm_mon + 1);
        out[3] = (uint8_t)t.tm_mday;
        out[4] = (uint8_t)t.tm_hour;
        out[5] = (uint8_t)t.tm_min;
        out[6] = (uint8_t)t.tm_sec;
        out[7] = (uint8_t)((t.tm_wday == 0) ? 7 : t.tm_wday); /* 1 = Monday */
        out[8] = (uint8_t)(((epoch_ms % 1000) * 256) / 1000); /* 1/256 s */
    }

    /* a clock that was never set reads as "not known": year, month, day
       and the day of the week 0 (the Date Time / Day of Week rule) */
    out[9] = adjust;
}

void blm_cts_local_time_info(uint8_t out[BLM_LTI_LEN])
{
    out[0] = 0; /* time zone: UTC, the device's only time (sint8, 15 min) */
    out[1] = 0; /* DST offset: standard time                              */
}

void blm_lns_features(uint8_t out[BLM_LNF_LEN])
{
    put_u32(out, BLM_LNS_FEATURES);
}

size_t blm_lns_encode(const ble_manager_location_t *loc,
                      uint8_t out[BLM_LNS_LS_MAX])
{
    uint16_t flags = 0;
    size_t n = 2;

    if (loc == NULL || !loc->valid || !isfinite(loc->latitude) ||
        !isfinite(loc->longitude) || loc->latitude < -90.0 ||
        loc->latitude > 90.0 || loc->longitude < -180.0 ||
        loc->longitude > 180.0)
    {
        put_u16(out, BLM_LNS_POS_NONE << BLM_LNS_POS_SHIFT);
        return n; /* the flags only: Position Status "no position" */
    }

    flags |= BLM_LNS_POS_OK << BLM_LNS_POS_SHIFT;

    if (loc->has_speed && isfinite(loc->speed_kmph))
    {
        /* uint16, 1/100 m/s */
        put_u16(&out[n], (uint32_t)scaled(loc->speed_kmph, 100.0 / 3.6, 0,
                                          0xFFFF));
        flags |= BLM_LNS_F_SPEED;
        n += 2;
    }

    /* sint32 each, 1e-7 degree */
    put_u32(&out[n], (uint32_t)(int32_t)scaled(loc->latitude, 1e7,
                                               -900000000, 900000000));
    put_u32(&out[n + 4], (uint32_t)(int32_t)scaled(loc->longitude, 1e7,
                                                   -1800000000, 1800000000));
    flags |= BLM_LNS_F_LOCATION;
    n += 8;

    if (loc->has_altitude && isfinite(loc->altitude_m))
    {
        /* sint24, 1/100 m (elevation source 0: the positioning system) */
        put_u24(&out[n], (uint32_t)(int32_t)scaled(loc->altitude_m, 100.0,
                                                   -8388608, 8388607));
        flags |= BLM_LNS_F_ELEVATION;
        n += 3;
    }

    if (loc->has_heading && isfinite(loc->heading_deg) &&
        loc->heading_deg > -3600.0 && loc->heading_deg < 3600.0)
    {
        /* uint16, 1/100 degree, 0 <= heading < 360 (source 0: movement) */
        double h = loc->heading_deg - 360.0 * (double)(int)(loc->heading_deg / 360.0);

        if (h < 0.0)
        {
            h += 360.0;
        }

        put_u16(&out[n], (uint32_t)scaled(h, 100.0, 0, 35999));
        flags |= BLM_LNS_F_HEADING;
        n += 2;
    }

    put_u16(out, flags);
    return n;
}

bool blm_cts_changed(blm_cts_watch_t *w, bool valid, int64_t wall_ms,
                     int64_t mono_ms)
{
    int64_t offset = wall_ms - mono_ms;
    int64_t moved = offset - w->offset_ms;
    /* the first look (after a subscribe) is the baseline: nothing moved.
       A set of less than a second is taken into the baseline unannounced */
    bool changed = w->armed &&
                   (valid != w->valid || moved >= BLM_CTS_STEP_MS ||
                    moved <= -BLM_CTS_STEP_MS);

    w->armed = true;
    w->valid = valid;
    w->offset_ms = offset;
    return changed;
}
