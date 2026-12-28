/**
 * @file test_gss.c
 * @brief Host tests for the standard services' value codec (2026-12-28):
 *        Current Time (0x2A2B) and Local Time Information (0x2A0F), LN
 *        Feature (0x2A6A) and Location and Speed (0x2A67) byte for byte,
 *        and when a set of the clock is notified. The vectors double as
 *        the examples of BLE_API.md 3.3.
 */
#include <math.h>
#include <string.h>

#include "unity.h"

#include "ble_manager_private.h"

#define WALL_MS 1798482615500LL /* 2026-12-28T18:30:15.500Z, a Monday */

static void test_cts_current_time_bytes(void)
{
    static const uint8_t want[BLM_CTS_LEN] =
        { 0xEA, 0x07, 12, 28, 18, 30, 15, 1, 0x80, BLM_CTS_ADJ_EXTERNAL };
    uint8_t out[BLM_CTS_LEN];

    blm_cts_encode(WALL_MS, true, BLM_CTS_ADJ_EXTERNAL, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, out, BLM_CTS_LEN);
    /* a Sunday is 7, not 0 (0 = "not known") */
    blm_cts_encode(WALL_MS - 86400000LL, true, 0, out);
    TEST_ASSERT_EQUAL_UINT8(27, out[3]);
    TEST_ASSERT_EQUAL_UINT8(7, out[7]);
    TEST_ASSERT_EQUAL_UINT8(0, out[9]);
}

static void test_cts_unset_clock_is_not_known(void)
{
    uint8_t out[BLM_CTS_LEN];
    static const uint8_t zero[BLM_CTS_LEN - 1] = { 0 };

    /* 1970 + uptime: year, month, day and weekday 0 = not known */
    blm_cts_encode(42000, false, BLM_CTS_ADJ_MANUAL, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(zero, out, BLM_CTS_LEN - 1);
    TEST_ASSERT_EQUAL_UINT8(BLM_CTS_ADJ_MANUAL, out[9]);
}

static void test_cts_local_time_and_ln_feature(void)
{
    uint8_t lti[BLM_LTI_LEN];
    uint8_t lnf[BLM_LNF_LEN];
    static const uint8_t want_lnf[BLM_LNF_LEN] = { 0x1D, 0x00, 0x10, 0x00 };

    blm_cts_local_time_info(lti);
    TEST_ASSERT_EQUAL_UINT8(0, lti[0]);
    TEST_ASSERT_EQUAL_UINT8(0, lti[1]);
    blm_lns_features(lnf);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want_lnf, lnf, BLM_LNF_LEN);
}

static void test_lns_moving_fix_bytes(void)
{
    /* Westminster at 50 km/h heading 270.5, 12.34 m up */
    const ble_manager_location_t loc =
    {
        .valid = true, .latitude = 51.5007, .longitude = -0.1246,
        .has_altitude = true, .altitude_m = 12.34,
        .has_speed = true, .speed_kmph = 50.0,
        .has_heading = true, .heading_deg = 270.5,
    };
    static const uint8_t want[17] =
    {
        0x9D, 0x00,                   /* speed, location, elevation, heading;
                                         position status 1 (ok)            */
        0x6D, 0x05,                   /* 1389 x 1/100 m/s = 50.0 km/h       */
        0x18, 0x62, 0xB2, 0x1E,       /* 515007000 x 1e-7 deg               */
        0xD0, 0xFC, 0xEC, 0xFF,       /* -1246000 x 1e-7 deg                */
        0xD2, 0x04, 0x00,             /* 1234 x 1/100 m                     */
        0xAA, 0x69,                   /* 27050 x 1/100 deg                  */
    };
    uint8_t out[BLM_LNS_LS_MAX];

    TEST_ASSERT_EQUAL_UINT32(17, (uint32_t)blm_lns_encode(&loc, out));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, out, 17);
}

static void test_lns_standing_still_without_altitude(void)
{
    const ble_manager_location_t loc =
    {
        .valid = true, .latitude = 51.5007, .longitude = -0.1246,
        .has_speed = true, .speed_kmph = 0.0,
    };
    static const uint8_t want[12] =
    {
        0x85, 0x00, 0x00, 0x00,
        0x18, 0x62, 0xB2, 0x1E, 0xD0, 0xFC, 0xEC, 0xFF,
    };
    uint8_t out[BLM_LNS_LS_MAX];

    TEST_ASSERT_EQUAL_UINT32(12, (uint32_t)blm_lns_encode(&loc, out));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, out, 12);
}

static void test_lns_no_fix_and_edges(void)
{
    ble_manager_location_t loc = { 0 };
    uint8_t out[BLM_LNS_LS_MAX];

    /* no fix: the flags alone, position status 0 */
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)blm_lns_encode(&loc, out));
    TEST_ASSERT_EQUAL_HEX8(0x00, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1]);
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)blm_lns_encode(NULL, out));
    /* a position that is no position */
    loc.valid = true;
    loc.latitude = NAN;
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)blm_lns_encode(&loc, out));
    loc.latitude = 91.0;
    TEST_ASSERT_EQUAL_UINT32(2, (uint32_t)blm_lns_encode(&loc, out));
    /* a heading of 360 or -90 wraps; a dive below sea level; a speed
       past the field's top clamps */
    loc.latitude = -33.8568;
    loc.longitude = 151.2153;
    loc.has_heading = true;
    loc.heading_deg = -90.0;
    loc.has_altitude = true;
    loc.altitude_m = -3.2;
    loc.has_speed = true;
    loc.speed_kmph = 9999.0;
    TEST_ASSERT_EQUAL_UINT32(17, (uint32_t)blm_lns_encode(&loc, out));
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[2]);   /* 65535 */
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[3]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[12]);  /* -320 as sint24 */
    TEST_ASSERT_EQUAL_HEX8(0xFE, out[13]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, out[14]);
    TEST_ASSERT_EQUAL_HEX8(0x78, out[15]);  /* 270.00 deg = 27000 = 0x6978 */
    TEST_ASSERT_EQUAL_HEX8(0x69, out[16]);
    loc.heading_deg = 360.0;
    (void)blm_lns_encode(&loc, out);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[15]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[16]);
}

static void test_cts_changed_only_on_a_set(void)
{
    blm_cts_watch_t w = { 0 };

    /* the first look after a subscribe is the baseline */
    TEST_ASSERT_FALSE(blm_cts_changed(&w, false, 5000, 5000));
    /* time runs: wall and mono move together */
    TEST_ASSERT_FALSE(blm_cts_changed(&w, false, 6000, 6000));
    /* the clock is set (from 1970 to 2026) and becomes valid */
    TEST_ASSERT_TRUE(blm_cts_changed(&w, true, WALL_MS, 7000));
    TEST_ASSERT_FALSE(blm_cts_changed(&w, true, WALL_MS + 1000, 8000));
    /* a correction of 400 ms is taken in quietly; a set back by 1 s is
       announced */
    TEST_ASSERT_FALSE(blm_cts_changed(&w, true, WALL_MS + 2400, 9000));
    TEST_ASSERT_TRUE(blm_cts_changed(&w, true, WALL_MS + 2400, 10000));
}

void run_gss_tests(void)
{
    RUN_TEST(test_cts_current_time_bytes);
    RUN_TEST(test_cts_unset_clock_is_not_known);
    RUN_TEST(test_cts_local_time_and_ln_feature);
    RUN_TEST(test_lns_moving_fix_bytes);
    RUN_TEST(test_lns_standing_still_without_altitude);
    RUN_TEST(test_lns_no_fix_and_edges);
    RUN_TEST(test_cts_changed_only_on_a_set);
}
