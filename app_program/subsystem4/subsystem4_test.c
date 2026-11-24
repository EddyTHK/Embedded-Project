/** @file subsystem4_test.c
 * @brief Non-actuating on-target checks; execution requires explicit hardware
 * approval.
 *
 * Built only into the test image (make TEST=1 -> APP_TEST=1). The normal
 * firmware compiles this file to nothing. The terrain logic is fed
 * synthetic accelerometer samples on a local copy: the IMU, I2C bus and
 * shared lift-fault bit are not touched.
 */
#include "subsystem4_test.h"
#include "subsystem4.h"
#include "../test_report.h"
#include "car_config.h"
#include "terrain.h"

#if APP_TEST
/* Feed @p samples 20 ms accelerometer samples; returns events of @p kind. */
static int32_t
feed_terrain (terrain_t * p_terrain, int16_t az_val, int32_t samples,
              terrain_evt_t kind)
{
    terrain_out_evt_t events[4];
    int32_t           found = 0;
    int32_t           sample;

    for (sample = 0; sample < samples; sample++)
    {
        terrain_in_t input = { 0 };
        int32_t      count;
        int32_t      idx;

        input.az    = az_val;
        input.dt_ms = 20;
        count       = terrain_step(p_terrain, &input, events);
        for (idx = 0; idx < count; idx++)
        {
            if (kind == events[idx].evt)
            {
                found++;
            }
        }
    }
    return (found);
}

void
subsystem4_test (void)
{
    TEST_INIT();
    static terrain_t terrain;
    terrain_cfg_t    cfg = { 0 };
    int32_t          angle;

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S4-U01",
               terrain_atan2_ddeg(0, 1000) == 0 && terrain_sin_q15(0) == 0,
               "level-terrain angle arithmetic");

    angle = terrain_atan2_ddeg(1000, 1000);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S4-U02",
               (angle >= 440) && (angle <= 460) &&
                   (terrain_sin_q15(900) >= 32700),
               "45 deg slope and sin(90 deg)");

    /* The same configuration as imu_task.c. */
    cfg.enter_ddeg            = CAR_HUMP_ENTER_DDEG;
    cfg.exit_ddeg             = CAR_HUMP_EXIT_DDEG;
    cfg.confirm               = CAR_HUMP_CONFIRM_SAMPLES;
    cfg.min_rise_mm           = CAR_HUMP_MIN_MM;
    cfg.max_len_mm            = CAR_HUMP_MAX_LEN_MM;
    cfg.tilt_ddeg             = CAR_TILT_DDEG;
    cfg.turn_rate_dps         = CAR_TURN_RATE_DPS;
    cfg.lift_invert_cos_milli = CAR_LIFT_INVERT_COS_MILLI;
    cfg.lift_confirm          = CAR_LIFT_CONFIRM_SAMPLES;
    cfg.lift_min_mg           = CAR_LIFT_MIN_MG;
    cfg.lift_max_mg           = CAR_LIFT_MAX_MG;
    cfg.mag_span              = CAR_MAG_SPAN_OK;
    cfg.wheelbase_mm          = CAR_WHEELBASE_MM;
    cfg.track_mm              = CAR_TRACK_MM;

    /* Calibrate flat and still (1 g on z), then stay level: no stop. */
    terrain_init(&terrain, &cfg);
    /* Cast: result deliberately unused. */
    (void)feed_terrain(&terrain, 1000, TERRAIN_CAL_SAMPLES + 5,
                       TERRAIN_EVT_LIFT);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S4-U03",
               terrain.calibrated &&
                   (0 == feed_terrain(&terrain, 1000, 100, TERRAIN_EVT_LIFT)),
               "calibrates at rest; level car never stops");

    /* Upside down (-1 g on z): exactly one inversion stop, latched. */
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S4-U04",
               (1 == feed_terrain(&terrain, -1000, 20, TERRAIN_EVT_LIFT)) &&
                   terrain.lifted,
               "inversion gives exactly one stop event");

    /* Disarm (off-run handling) clears the latch; upright again: no stop. */
    terrain_lift_disarm(&terrain);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S4-U05",
               !terrain.lifted &&
                   (0 == feed_terrain(&terrain, 1000, 50, TERRAIN_EVT_LIFT)),
               "disarm clears the stop; upright car stays running");

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_SUMMARY("subsystem4");
}
#endif

/*** end of file ***/
