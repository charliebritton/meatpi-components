/*
 * This file is part of the MeatPi components project.
 *
 * Copyright (C) 2022-2026 MeatPi Electronics.
 * Written by Ali Slim <ali@meatpi.com>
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
 * @file rtc_manager_private.h
 * @brief Internal contracts: the PURE time codec and the PURE clock-step
 *        bookkeeping (both host-testable) and the RX8130 chip layer.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include "esp_err.h"

#include "rtc_manager.h"

/* ---- pure time codec (rtc_manager_time.c) --------------------------------- */

/** Raw RX8130 time registers 0x10..0x16 in read order. */
#define RTC_REGS_LEN 7 /* sec min hour week day month year */

/** BCD-decode + plausibility gate (2020..2099, valid fields). The weekday
 *  register is ignored (the epoch conversion does not need it). */
bool rtc_time_decode(const uint8_t regs[RTC_REGS_LEN], struct tm *out);

/** Encode broken-down UTC into the register image (weekday one-hot). */
void rtc_time_encode(const struct tm *in, uint8_t regs[RTC_REGS_LEN]);

/** Broken-down UTC to epoch seconds: a pure days-from-civil conversion,
 *  no libc, no TZ dependence (mktime would follow whatever TZ is set:
 *  the legacy firmware's whole problem, issue #984). Valid for 1970 on. */
int64_t rtc_time_to_epoch(const struct tm *utc);

/* ---- pure clock-step bookkeeping (rtc_manager_clock.c) ---------------------
   The component keeps offset = wall - mono (both in ms). The system clock
   moves only when somebody calls settimeofday, so a change of the offset
   IS the step, exact to the millisecond, whoever wrote the clock (lwIP's
   SNTP included). The last RTCM_STEPS_KEEP steps are kept for consumers
   that catch up by generation (data_logger re-bases queued records). */

#define RTCM_STEPS_KEEP 8

typedef struct
{
    int64_t          offset_ms;        /* wall - mono as last seen         */
    uint32_t         generation;       /* bumps at every note              */
    uint32_t         steps_this_boot;
    uint8_t          source;           /* the latest set's source          */
    bool             valid;
    rtc_clock_step_t steps[RTCM_STEPS_KEEP]; /* ring by steps_this_boot    */
} rtcm_clock_t;

/** Start the bookkeeping from the clocks as they are (a warm reset keeps
 *  the system clock: that carried time is the baseline, not a step). */
void rtcm_clock_init(rtcm_clock_t *c, int64_t wall_ms, int64_t mono_ms);

/** The clock was set (or seen set): measure the step from the new wall
 *  and mono readings and record it. @p out (optional) gets the step. */
void rtcm_clock_note(rtcm_clock_t *c, int64_t wall_ms, int64_t mono_ms,
                     uint8_t source, rtc_clock_step_t *out);

void rtcm_clock_state(const rtcm_clock_t *c, rtc_clock_state_t *out);

/** Steps with generation > @p since, oldest first, at most @p cap. */
int rtcm_clock_steps_since(const rtcm_clock_t *c, uint32_t since,
                           rtc_clock_step_t *out, int cap);

/* ---- pure GNSS time guard (rtc_manager_gps.c, 2026-12-28) ------------------
   When may a GNSS fix's UTC step the system clock? Only a time offered by
   RTCM_GPS_MIN_FIXES fixes in a row (an offer more than RTCM_GPS_MAX_GAP_MS
   after the one before starts a new run). A clock that was never set this
   boot is stepped at once. A set clock is left alone while it agrees within
   RTCM_GPS_TOLERANCE_MS, and corrected only once the receiver has held its
   fix for RTCM_GPS_SETTLE_MS: a receiver that starts cold (no backup
   battery, a u-blox 7 dongle) reports UTC with the leap seconds of its
   firmware until it has received the GPS UTC parameters, which are sent
   every 12.5 minutes, so its first minutes may be a second or two out.
   Two GNSS steps are RTCM_GPS_HOLDOFF_MS apart at least, so a receiver
   that disagrees with SNTP cannot step the clock back and forth. */

#define RTCM_GPS_MIN_FIXES    3
#define RTCM_GPS_MAX_GAP_MS   3000
#define RTCM_GPS_TOLERANCE_MS 2000
#define RTCM_GPS_SETTLE_MS    (15 * 60 * 1000)
#define RTCM_GPS_HOLDOFF_MS   (10 * 60 * 1000)
#define RTCM_GPS_MIN_MS       1577836800000LL /* 2020-01-01T00:00:00Z */
#define RTCM_GPS_MAX_MS       4102444799999LL /* 2099-12-31T23:59:59Z */

typedef enum
{
    RTCM_GPS_WAIT = 0,  /* not (yet) trusted: too few fixes, hold, holdoff */
    RTCM_GPS_AGREE,     /* the clock is within the tolerance: leave it     */
    RTCM_GPS_STEP,      /* set the clock from this time                    */
    RTCM_GPS_REJECT,    /* outside 2020..2099: not a time at all           */
} rtcm_gps_verdict_t;

typedef struct
{
    uint32_t run;           /* fixes in the current run                  */
    int64_t  run_mono_ms;   /* the run's first fix                       */
    int64_t  last_mono_ms;  /* the latest offer (have_last)              */
    bool     have_last;
    bool     stepped;       /* a GNSS step this boot (step_mono_ms)      */
    int64_t  step_mono_ms;
    bool     have_drift;
    int64_t  drift_ms;      /* gps - wall at the latest plausible offer  */
    uint32_t fixes;         /* plausible offers this boot                */
    uint32_t steps;         /* GNSS steps this boot                      */
} rtcm_gps_t;

void rtcm_gps_init(rtcm_gps_t *g);

/** Judge one offer: @p gps_ms the fix's UTC, @p wall_ms the system clock
 *  and @p mono_ms the monotonic clock as the offer arrived, @p clock_valid
 *  whether the system clock was set this boot. Updates the run and the
 *  drift; the caller reports a step it took with rtcm_gps_stepped(). */
rtcm_gps_verdict_t rtcm_gps_judge(rtcm_gps_t *g, int64_t gps_ms,
                                  int64_t wall_ms, int64_t mono_ms,
                                  bool clock_valid);

/** The clock was stepped from the offer judged at @p mono_ms. */
void rtcm_gps_stepped(rtcm_gps_t *g, int64_t mono_ms);

/* ---- RX8130 chip layer (rtc_manager_rx8130.c) ------------------------------- */

esp_err_t rtc_rx8130_init(void);     /* attach + control-register bring-up */
esp_err_t rtc_rx8130_read(uint8_t regs[RTC_REGS_LEN]);  /* coherent read  */
esp_err_t rtc_rx8130_write(const uint8_t regs[RTC_REGS_LEN]);

/* ---- settings (rtc_manager_settings.c) -------------------------------------- */

/** Boot-applied config (written only by the settings on_apply). */
typedef struct
{
    bool     enabled;
    bool     sntp;
    char     ntp_server[64];
    char     ntp_server2[64];   /* fallback; "" = none                   */
    uint32_t sync_interval_h;
    bool     gps;               /* v2: GNSS time may set the clock       */
} rtcm_config_t;

/** Register the "rtc_manager" descriptor with settings_manager. */
esp_err_t rtcm_settings_register(void);

const rtcm_config_t *rtcm_settings_config(void);
bool rtcm_settings_is_configured(void); /* boot apply ran (standard 4.3) */

/* event_manager glue (rtc_manager_events.c) */
void rtcm_events_register(void);
void rtcm_events_step(const rtc_clock_step_t *step);  /* publish time.step */
