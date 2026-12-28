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
 * @file ble_manager_gatt_gss.c
 * @brief The two Bluetooth SIG services on NimBLE (2026-12-28): Current
 *        Time (0x1805) and Location and Navigation (0x1819), each behind
 *        its setting (`cts`, `lns`). They sit AFTER the FFF0 service, so
 *        every handle a bonded phone cached stays where it was. A 1 s
 *        esp_timer notifies what is subscribed on a secured link: Location
 *        and Speed every second, the Current Time when the clock was set.
 *        The values are ble_manager_gss.c's (pure); BLE_API.md 3.3.
 */
#include <stdbool.h>
#include <string.h>
#include <sys/time.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "host/ble_hs.h"

#include "dev_status_manager.h"

#include "ble_manager_private.h"

static const char *TAG = "ble_manager";

#define GSS_TICK_US (1000 * 1000)

static const ble_uuid16_t UUID_CTS = BLE_UUID16_INIT(0x1805);
static const ble_uuid16_t UUID_CT  = BLE_UUID16_INIT(0x2A2B); /* Current Time  */
static const ble_uuid16_t UUID_LTI = BLE_UUID16_INIT(0x2A0F); /* Local Time Info */
static const ble_uuid16_t UUID_LNS = BLE_UUID16_INIT(0x1819);
static const ble_uuid16_t UUID_LNF = BLE_UUID16_INIT(0x2A6A); /* LN Feature    */
static const ble_uuid16_t UUID_LS  = BLE_UUID16_INIT(0x2A67); /* Location and Speed */

static uint16_t s_ct_handle;
static uint16_t s_ls_handle;
static volatile bool s_ct_sub;
static volatile bool s_ls_sub;
static volatile bool s_ct_rearm;   /* a subscribe: take a new baseline */
static blm_cts_watch_t s_ct_watch; /* the esp_timer task's only */
static esp_timer_handle_t s_tick;

static int64_t wall_ms_now(void)
{
    struct timeval tv;

    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

static bool clock_valid(void)
{
    return dev_status_manager_any_set(DEV_STATUS_BIT_TIME_SYNCED);
}

/* ---- access ------------------------------------------------------------------- */

static int gss_access(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint8_t buf[BLM_CTS_LEN];
    size_t len = 0;

    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY; /* no writes: the flags offer none */
    }

    switch (ble_uuid_u16(ctxt->chr->uuid))
    {
        case 0x2A2B:
            /* a read is no adjustment: Adjust Reason 0 */
            blm_cts_encode(wall_ms_now(), clock_valid(), 0, buf);
            len = BLM_CTS_LEN;
            break;
        case 0x2A0F:
            blm_cts_local_time_info(buf);
            len = BLM_LTI_LEN;
            break;
        case 0x2A6A:
            blm_lns_features(buf);
            len = BLM_LNF_LEN;
            break;
        default:
            return BLE_ATT_ERR_UNLIKELY; /* 2A67 is notify-only */
    }

    return (os_mbuf_append(ctxt->om, buf, len) == 0)
               ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* the paired link for every read AND the subscribe, as the FFF0 table does
   (ble_manager_gatt_svc.c): a plain link discovers them and gets
   Insufficient Authentication, which makes the central pair */
#define GSS_READ   (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | \
                    BLE_GATT_CHR_F_READ_AUTHEN)
#define GSS_NOTIFY (BLE_GATT_CHR_F_NOTIFY | \
                    BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC | \
                    BLE_GATT_CHR_F_NOTIFY_INDICATE_AUTHEN)

/* characteristics only ever appended (coding standard 6c) */
static const struct ble_gatt_chr_def CTS_CHRS[] =
{
    { .uuid = &UUID_CT.u, .access_cb = gss_access, .val_handle = &s_ct_handle,
      .flags = GSS_READ | GSS_NOTIFY },
    { .uuid = &UUID_LTI.u, .access_cb = gss_access, .flags = GSS_READ },
    { 0 }
};

static const struct ble_gatt_chr_def LNS_CHRS[] =
{
    { .uuid = &UUID_LNF.u, .access_cb = gss_access, .flags = GSS_READ },
    { .uuid = &UUID_LS.u, .access_cb = gss_access, .val_handle = &s_ls_handle,
      .flags = GSS_NOTIFY },
    { 0 }
};

/* ---- the 1 s tick (esp_timer task) --------------------------------------------- */

static void notify_location(void)
{
    ble_manager_location_source_t src = blm_core_location_source();
    ble_manager_location_t loc;
    uint8_t buf[BLM_LNS_LS_MAX];

    memset(&loc, 0, sizeof(loc));

    if (src == NULL || !src(&loc))
    {
        loc.valid = false;
    }

    size_t n = blm_lns_encode(&loc, buf);

    /* no wait: a full controller drops this second's, the next one follows */
    (void)blm_gatt_notify_handle(s_ls_handle, buf, (uint16_t)n, 0);
}

static void notify_time_if_set(void)
{
    int64_t wall = wall_ms_now();
    bool valid = clock_valid();

    if (s_ct_rearm)
    {
        s_ct_rearm = false;
        memset(&s_ct_watch, 0, sizeof(s_ct_watch));
    }

    if (blm_cts_changed(&s_ct_watch, valid, wall,
                        esp_timer_get_time() / 1000))
    {
        uint8_t buf[BLM_CTS_LEN];

        /* who set it (RTC, SNTP, GNSS, the owner) is rtc_manager's to know;
           to the central every one is an external reference */
        blm_cts_encode(wall, valid, BLM_CTS_ADJ_EXTERNAL, buf);
        (void)blm_gatt_notify_handle(s_ct_handle, buf, BLM_CTS_LEN, 0);
    }
}

static void gss_tick(void *arg)
{
    (void)arg;

    if (!blm_gatt_connected() || !blm_gatt_secured())
    {
        return;
    }

    if (s_ls_sub)
    {
        notify_location();
    }

    if (s_ct_sub)
    {
        notify_time_if_set();
    }
}

/* ---- lifecycle ----------------------------------------------------------------- */

int blm_gss_add(struct ble_gatt_svc_def *svcs, int cap)
{
    const blm_config_t *cfg = blm_core_config();
    int n = 0;

    if (cfg->cts && n < cap)
    {
        svcs[n++] = (struct ble_gatt_svc_def)
        {
            .type = BLE_GATT_SVC_TYPE_PRIMARY,
            .uuid = &UUID_CTS.u,
            .characteristics = CTS_CHRS,
        };
    }

    if (cfg->lns && n < cap)
    {
        svcs[n++] = (struct ble_gatt_svc_def)
        {
            .type = BLE_GATT_SVC_TYPE_PRIMARY,
            .uuid = &UUID_LNS.u,
            .characteristics = LNS_CHRS,
        };
    }

    if (n > 0 && s_tick == NULL)
    {
        const esp_timer_create_args_t args =
        {
            .callback = gss_tick,
            .name = "blm_gss",
        };

        if (esp_timer_create(&args, &s_tick) != ESP_OK ||
            esp_timer_start_periodic(s_tick, GSS_TICK_US) != ESP_OK)
        {
            ESP_LOGW(TAG, "no timer for the standard services: they answer "
                     "reads but notify nothing");
        }
    }

    if (n > 0)
    {
        ESP_LOGI(TAG, "standard services:%s%s", cfg->cts ? " Current Time" : "",
                 cfg->lns ? " Location and Navigation" : "");
    }

    return n;
}

void blm_gss_on_subscribe(uint16_t attr_handle, bool notify)
{
    if (attr_handle == 0)
    {
        return;
    }

    if (attr_handle == s_ct_handle)
    {
        s_ct_rearm = true; /* the tick takes a fresh baseline */
        s_ct_sub = notify;
    }
    else if (attr_handle == s_ls_handle)
    {
        s_ls_sub = notify;
    }
}

void blm_gss_on_link_down(void)
{
    s_ct_sub = false;
    s_ls_sub = false;
}
