/** @file subsystem5_test.c
 * @brief Non-actuating on-target checks; execution requires explicit hardware
 * approval.
 *
 * Built only into the test image (make TEST=1 -> APP_TEST=1). The normal
 * firmware compiles this file to nothing. Only the pure obstacle logic is
 * called with recorded-style readings: no ultrasonic ping, no servo move.
 */
#include "subsystem5_test.h"
#include "subsystem5.h"
#include "../test_report.h"
#include "car_config.h"
#include "obstacle_logic.h"

#if APP_TEST
#define SCAN_POINTS (19U) /* 45..135 deg in 5 deg steps */
#define NO_ECHO     ((uint16_t)CAR_US_NO_ECHO_CM)

/* Readings of a 20-24 cm box 25 cm ahead (logic angle < 90 = left side). */
/* Cast: constant fits uint16_t. */
static uint16_t const g_box_right[SCAN_POINTS] = {
    NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO,
    NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, 25U,     26U,     27U,
    28U,     29U,     31U,     33U,     35U
};
/* Cast: constant fits uint16_t. */
static uint16_t const g_box_left[SCAN_POINTS] = {
    NO_ECHO, 33U,     31U,     29U,     28U,     27U,     26U,
    25U,     NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO,
    NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO, NO_ECHO
};

static void
profile_of (obs_cfg_t const * p_cfg, uint16_t const * p_dist,
            obs_profile_t * p_out)
{
    static obs_sample_t samples[SCAN_POINTS];
    uint32_t            idx;

    for (idx = 0U; idx < SCAN_POINTS; idx++)
    {
        samples[idx].angle_deg =
            (uint8_t)(45U + (5U * idx)); /* 45..135 fits uint8_t */
        /* Cast: constant fits uint16_t. */
        samples[idx].dist_cm = (NULL == p_dist) ? NO_ECHO : p_dist[idx];
    }
    obs_profile(p_cfg, samples, SCAN_POINTS, true, p_out);
}

void
subsystem5_test (void)
{
    TEST_INIT();
    obs_cfg_t            cfg = { .stop_cm      = 25,
                                 .confirm      = 3,
                                 .range_cm     = 60,
                                 .car_width_mm = 150,
                                 .margin_mm    = 80 };
    obs_cfg_t            car = { 0 };
    obs_monitor_t        monitor;
    static obs_profile_t profile;
    uint32_t             idx;
    bool                 b_still;

    obs_monitor_init(&monitor, &cfg);
    /* Cast: result deliberately unused. */
    (void)obs_monitor_step(&monitor, 20U);
    /* Cast: result deliberately unused. */
    (void)obs_monitor_step(&monitor, 20U);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S5-U01",
               !monitor.detected && obs_monitor_step(&monitor, 20U) &&
                   monitor.detected,
               "three close readings confirm obstacle");

    /* No echo is not "clear"; three far readings are. */
    b_still = true;
    for (idx = 0U; idx < 5U; idx++)
    {
        /* Casts: result deliberately unused; constant fits uint16_t. */
        (void)obs_monitor_step(&monitor, NO_ECHO);
        b_still = b_still && monitor.detected;
    }
    for (idx = 0U; idx < 3U; idx++)
    {
        /* Cast: result deliberately unused. */
        (void)obs_monitor_step(&monitor, 100U);
    }
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S5-U02", b_still && !monitor.detected,
               "no-echo keeps the obstacle; three far readings clear it");

    /* The same configuration as obstacle_task.c. */
    car.stop_cm         = CAR_OBSTACLE_STOP_CM;
    car.confirm         = CAR_OBSTACLE_CONFIRM;
    car.range_cm        = CAR_SCAN_RANGE_CM;
    car.car_width_mm    = CAR_CAR_WIDTH_MM;
    car.margin_mm       = CAR_BYPASS_MARGIN_MM;
    car.beam_half_deg10 = CAR_US_BEAM_HALF_DEG10;
    car.nav_beam_deg10  = CAR_US_NAV_BEAM_DEG10;
    car.body_left_mm    = CAR_BODY_LEFT_MM;
    car.body_right_mm   = CAR_BODY_RIGHT_MM;
    car.square_deg      = CAR_SCAN_SQUARE_DEG;

    profile_of(&car, g_box_right, &profile);
    b_still = profile.present && (AVOID_BYPASS_LEFT == profile.action) &&
              (25U == profile.closest_cm);
    profile_of(&car, g_box_left, &profile);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S5-U03",
               b_still && profile.present &&
                   (AVOID_BYPASS_RIGHT == profile.action),
               "scan picks the side away from the box");

    profile_of(&car, NULL, &profile);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S5-U04", !profile.present && (AVOID_CONTINUE == profile.action),
               "empty scan: no obstacle, continue");

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S5-U05",
               (12U == obs_isqrt(144U)) && (obs_cos_q15(0) >= 32700) &&
                   (obs_cos_q15(90) <= 100) && (obs_cos_q15(90) >= -100),
               "scan geometry helpers: square root and cosine");

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_SUMMARY("subsystem5");
}
#endif

/*** end of file ***/
