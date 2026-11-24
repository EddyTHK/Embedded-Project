/** @file imu_task.c
 *
 * @brief Buddy 4 hardware glue: 50 Hz sampling, terrain logic, events.
 *
 * Axis convention (PROVISIONAL, set by mounting): sensor X = forward,
 * Y = left, Z = up.  If the GY-511 is mounted differently, change the
 * imu_axis_* mapping below; pitch must read positive when the nose rises.
 * The IMU is retried every 2 s if absent, so a late-connected sensor is
 * picked up without a reboot.
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "drv_lsm303.h"
#include "terrain.h"
#include "imu_task.h"

/* Sensor axis -> car axis (forward, left, up) for this mounting. */
static inline int16_t
imu_axis_fwd (int16_t sensor_x, int16_t sensor_y, int16_t sensor_z)
{
    /* Cast: result deliberately unused. */
    (void)sensor_y;
    /* Cast: result deliberately unused. */
    (void)sensor_z;
    return (sensor_x);
}

static inline int16_t
imu_axis_left (int16_t sensor_x, int16_t sensor_y, int16_t sensor_z)
{
    /* Cast: result deliberately unused. */
    (void)sensor_x;
    /* Cast: result deliberately unused. */
    (void)sensor_z;
    return (sensor_y);
}

static inline int16_t
imu_axis_up (int16_t sensor_x, int16_t sensor_y, int16_t sensor_z)
{
    /* Cast: result deliberately unused. */
    (void)sensor_x;
    /* Cast: result deliberately unused. */
    (void)sensor_y;
    return (sensor_z);
}
#define IMU_RETRY_MS  (2000U)
#define IMU_MAX_FAILS (5)
#define PI_NUM        (355)
#define PI_DEN        (113)

static terrain_t g_terrain;
static bool      gb_imu_ok = false;

/* Console report of every terrain event, so Buddy 4 can be tested from
 * the serial log alone (telemetry only shows the latest values). */
static void
report (terrain_out_evt_t const * p_e)
{
    int32_t p_val  = g_terrain.pitch;
    int32_t r_val  = g_terrain.roll;
    int32_t ap_val = (p_val < 0) ? -p_val : p_val;
    int32_t ar_val = (r_val < 0) ? -r_val : r_val;

    switch (p_e->evt)
    {
        case TERRAIN_EVT_HUMP_ASCENT:
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int. */
            tm_printf((UB *)"[imu] hump: climbing (pitch %s%d.%d, roll %s%d.%d "
                            "deg)\n",
                      (p_val < 0) ? "-" : "", (int)(ap_val / 10),
                      (int)(ap_val % 10), (r_val < 0) ? "-" : "",
                      (int)(ar_val / 10), (int)(ar_val % 10));
            break;
        case TERRAIN_EVT_HUMP_PEAK:
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint8_t always fits unsigned int. */
            tm_printf((UB *)"[imu] hump: at the top, rise so far %u mm "
                            "(provisional)\n",
                      (unsigned)p_e->height_mm);
            break;
        case TERRAIN_EVT_HUMP_COMPLETE:
            if (p_e->valid)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint8_t always fits unsigned int; widening,
                 * int32_t always fits int; widening, int always fits int. */
                tm_printf(
                    (UB *)"[imu] hump COMPLETE: height %u mm (highest so far "
                          "%u mm) "
                          "[path %d, pitch %d, roll %d mm | pitch %d.%d / "
                          "%d.%d, roll %d.%d deg]\n",
                    (unsigned)p_e->height_mm, (unsigned)g_terrain.best_mm,
                    (int)g_terrain.h_path_mm, (int)g_terrain.h_tilt_mm,
                    (int)g_terrain.h_roll_mm, (int)(g_terrain.max_pitch / 10),
                    (int)((g_terrain.max_pitch < 0 ? -g_terrain.max_pitch
                                                   : g_terrain.max_pitch) %
                          10),
                    (int)(g_terrain.min_pitch / 10),
                    (int)((g_terrain.min_pitch < 0 ? -g_terrain.min_pitch
                                                   : g_terrain.min_pitch) %
                          10),
                    (int)(g_terrain.max_roll / 10),
                    (int)(g_terrain.max_roll % 10));
            }
            else
            {
                static const char * const why[] = {
                    "?",
                    "stopped on the hump for more than 3 s",
                    "rolled back more than 20 mm",
                    "longer than 800 mm - not a hump",
                    "rise below 3 mm",
                    "car tipped (roll > 15 or pitch > 30 deg) - not a hump",
                    "too short or too little lean - steering rocking, not a "
                    "hump"
                };
                uint32_t w_val = g_terrain.discard_why;

                /* Cast: string literal passed as the T-Monitor UB pointer type.
                 */
                tm_printf((UB *)"[imu] hump measurement discarded: %s\n",
                          why[(w_val < 7U) ? w_val : 0U]);
            }
            break;
        case TERRAIN_EVT_TILT:
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int. */
            tm_printf((UB *)"[imu] TILT alarm: roll %s%d.%d deg\n",
                      (r_val < 0) ? "-" : "", (int)(ar_val / 10),
                      (int)(ar_val % 10));
            break;
        case TERRAIN_EVT_TURNING:
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int. */
            tm_printf((UB *)"[imu] turning detected (heading %d deg)\n",
                      (int)(g_terrain.heading_ddeg / 10));
            break;
        case TERRAIN_EVT_LIFT:
            /* Cast: string literal passed as the T-Monitor UB pointer type. */
            tm_printf((UB *)"[imu] robot inverted (confirmed beyond 120 deg "
                            "from upright) - stopping motors\n");
            break;
        default:
            break;
    }
}

bool
imu_init (void)
{
    terrain_cfg_t cfg = { .enter_ddeg            = CAR_HUMP_ENTER_DDEG,
                          .exit_ddeg             = CAR_HUMP_EXIT_DDEG,
                          .confirm               = CAR_HUMP_CONFIRM_SAMPLES,
                          .min_rise_mm           = CAR_HUMP_MIN_MM,
                          .max_len_mm            = CAR_HUMP_MAX_LEN_MM,
                          .tilt_ddeg             = CAR_TILT_DDEG,
                          .turn_rate_dps         = CAR_TURN_RATE_DPS,
                          .lift_invert_cos_milli = CAR_LIFT_INVERT_COS_MILLI,
                          .lift_confirm          = CAR_LIFT_CONFIRM_SAMPLES,
                          .lift_min_mg           = CAR_LIFT_MIN_MG,
                          .lift_max_mg           = CAR_LIFT_MAX_MG,
                          .mag_span              = CAR_MAG_SPAN_OK,
                          .wheelbase_mm          = CAR_WHEELBASE_MM,
                          .track_mm              = CAR_TRACK_MM };

    terrain_init(&g_terrain, &cfg);
    gb_imu_ok = lsm303_init();
    return (gb_imu_ok);
}

static void
set_imu_fault (bool b_fault)
{
    if (b_fault)
    {
        /* Casts: constant fits uint32_t; constant fits car_fault_t. */
        car_atomic_set_bits(&g_sys_status,
                            (uint32_t)FAULT_IMU << SYS_FAULT_SHIFT);
    }
    else
    {
        /* Casts: constant fits uint32_t; constant fits car_fault_t. */
        car_atomic_clear_bits(&g_sys_status,
                              (uint32_t)FAULT_IMU << SYS_FAULT_SHIFT);
    }
}

static void
publish (void)
{
    int32_t  pitch = g_terrain.pitch;
    uint32_t peak  = g_terrain.best_mm;
    uint32_t w_val;

    pitch = (pitch > 511) ? 511 : ((pitch < -512) ? -512 : pitch);
    /* Casts: pitch is clamped to -512..511 and masked to its 10-bit two's
     * complement field; heading_ddeg is 0..3599, so / 10 is 0..359 (9 bits).
     */
    w_val =
        (peak << TW_PEAK_SHIFT) |
        (((uint32_t)pitch & 0x3FFUL) << TW_PITCH_SHIFT) |
        (((uint32_t)(g_terrain.heading_ddeg / 10) & 0x1FFUL)
         << TW_HEADING_SHIFT) |
        ((gb_imu_ok ? 1UL : 0UL) << TW_IMU_OK_SHIFT) |
        (((peak != CAR_HUMP_INVALID_MM) ? 1UL : 0UL) << TW_PEAK_VALID_SHIFT);
    car_atomic_write(&g_terrain_word, w_val);
    /* Cast: every terrain_state_t value fits uint32_t. */
    car_atomic_write_field(&g_sys_status, SYS_TERRAIN_MASK, SYS_TERRAIN_SHIFT,
                           (uint32_t)g_terrain.state);
}

void
imu_task (INT stacd, void * p_exinf)
{
    int32_t  prev_pos = g_enc_l + g_enc_r;
    int32_t  prev_v   = 0;
    int32_t  fails    = 0;
    uint32_t retry_ms = 0U;
    /* mm per (left+right) count, Q16 = pi*D / (2*CPR) */
    /* Casts: constant fits int32_t; constant fits int64_t. */
    int32_t mm_q16 =
        (int32_t)(((int64_t)PI_NUM * CAR_WHEEL_DIAMETER_MM * 65536) /
                  ((int64_t)PI_DEN * 2 * CAR_ENC_COUNTS_PER_REV));

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;
    set_imu_fault(!gb_imu_ok);

    for (;;)
    {
        terrain_in_t      terrain_in = { 0 };
        terrain_out_evt_t ev_val[4];
        int16_t           x_val;
        int16_t           y_val;
        int16_t           z_val;
        int32_t           num;
        int32_t           idx;
        int32_t           pos;
        int32_t           v_val;
        uint32_t          mission;

        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(CAR_PERIOD_IMU_MS);

        if (!gb_imu_ok)
        {
            retry_ms += CAR_PERIOD_IMU_MS;
            if (retry_ms >= IMU_RETRY_MS)
            {
                retry_ms  = 0U;
                gb_imu_ok = lsm303_init();
                set_imu_fault(!gb_imu_ok);
                if (gb_imu_ok)
                {
                    /* Fresh calibration, but keep the best hump so far. */
                    uint8_t       best = g_terrain.best_mm;
                    terrain_cfg_t cfg  = g_terrain.cfg;

                    terrain_init(&g_terrain, &cfg);
                    g_terrain.best_mm = best;
                    /* Cast: string literal passed as the T-Monitor UB pointer
                     * type. */
                    tm_printf((UB *)"[imu] LSM303DLHC found - calibrating, "
                                    "keep the car still\n");
                }
            }
            publish();
            continue;
        }

        if (!lsm303_read_accel(&x_val, &y_val, &z_val))
        {
            if (++fails >= IMU_MAX_FAILS)
            {
                terrain_evt_t       e_val = TERRAIN_EVT_IMU_FAULT;
                terrain_event_msg_t msg   = { 0 };

                /* Cast: every terrain_evt_t value fits uint32_t. */
                msg.evt       = (uint32_t)e_val & 0x7U;
                msg.height_mm = CAR_HUMP_INVALID_MM;
                car_post(EVT_SRC_TERRAIN, &msg);
                gb_imu_ok = false;
                set_imu_fault(true);
                fails = 0;
            }
            continue;
        }
        fails = 0;

        terrain_in.ax     = imu_axis_fwd(x_val, y_val, z_val);
        terrain_in.ay     = imu_axis_left(x_val, y_val, z_val);
        terrain_in.az     = imu_axis_up(x_val, y_val, z_val);
        terrain_in.mag_ok = lsm303_read_mag(&x_val, &y_val, &z_val);
        terrain_in.mx     = imu_axis_fwd(x_val, y_val, z_val);
        terrain_in.my     = imu_axis_left(x_val, y_val, z_val);
        terrain_in.mz     = imu_axis_up(x_val, y_val, z_val);
        /* Cast: constant fits int32_t. */
        terrain_in.dt_ms = (int32_t)CAR_PERIOD_IMU_MS;

        /* Forward travel and acceleration from the encoders (Buddy 2). */
        pos = g_enc_l + g_enc_r;
        /* Cast: widening, int32_t always fits int64_t. */
        terrain_in.ds_mm_q8 =
            (int32_t)(((int64_t)(pos - prev_pos) * mm_q16) / 256);
        v_val =
            (terrain_in.ds_mm_q8 * 1000) / (terrain_in.dt_ms * 256); /* mm/s */
        terrain_in.lin_acc_mm_s2 = ((v_val - prev_v) * 1000) / terrain_in.dt_ms;
        prev_pos                 = pos;
        prev_v                   = v_val;

        mission = (car_atomic_read(&g_sys_status) & SYS_MISSION_MASK) >>
                  SYS_MISSION_SHIFT;
        /* Cast: constant fits uint32_t. */
        if (mission != (uint32_t)MISSION_OPERATIONAL)
        {
            /* Handling the car before START must not pre-arm the stop. */
            terrain_lift_disarm(&g_terrain);
        }
        num = terrain_step(&g_terrain, &terrain_in, ev_val);

        /* Re-level at the start of every run (READY -> OPERATIONAL) from
         * the last second before the press, if the car was still then.
         * 2026-10-29 run: the boot reference was taken while the car was
         * being handled, so pitch read +7 deg on flat ground all run and
         * no hump could be armed.                                        */
        {
            static uint32_t s_prev_mission = 0xFFU;

            /* Cast: constant fits uint32_t. */
            if (((uint32_t)MISSION_OPERATIONAL == mission) &&
                ((uint32_t)MISSION_READY == s_prev_mission))
            {
                int32_t old = g_terrain.pitch;

                if (terrain_relevel(&g_terrain))
                {
                    /* Casts: string literal passed as the T-Monitor UB pointer
                     * type; widening, int always fits int. */
                    tm_printf((UB *)"[imu] level reference re-taken at start "
                                    "(pitch was %d.%d deg)\n",
                              (int)(old / 10),
                              (int)(((old < 0) ? -old : old) % 10));
                }
                else
                {
                    /* Casts: string literal passed as the T-Monitor UB pointer
                     * type; widening, int always fits int. */
                    tm_printf(
                        (UB *)"[imu] car not still before start - keeping the "
                              "previous level reference (pitch %d.%d deg)\n",
                        (int)(old / 10), (int)(((old < 0) ? -old : old) % 10));
                }
            }
            s_prev_mission = mission;
        }
        for (idx = 0; idx < num; idx++)
        {
            terrain_event_msg_t msg = { 0 };

            /* Cast: constant fits uint32_t. */
            if ((TERRAIN_EVT_LIFT == ev_val[idx].evt) &&
                (mission != (uint32_t)MISSION_OPERATIONAL))
            {
                continue;
            }
            /* Cast: every terrain_evt_t value fits uint32_t. */
            msg.evt         = (uint32_t)ev_val[idx].evt & 0x7U;
            msg.height_mm   = ev_val[idx].height_mm;
            msg.valid       = ev_val[idx].valid ? 1U : 0U;
            msg.provisional = ev_val[idx].provisional ? 1U : 0U;
            /* Cast: heading_ddeg is 0..3599, so / 10 is 0..359; masked to the
             * 9-bit field. */
            msg.heading_deg = (uint32_t)(g_terrain.heading_ddeg / 10) & 0x1FFU;
            if (TERRAIN_EVT_LIFT == ev_val[idx].evt)
            {
                /* The shared bit survives a full mission queue.  Mission
                 * checks it on every event/tick before issuing new motion. */
                /* Casts: constant fits uint32_t; constant fits car_fault_t. */
                car_atomic_set_bits(&g_sys_status,
                                    (uint32_t)FAULT_LIFT << SYS_FAULT_SHIFT);
            }
            car_post(EVT_SRC_TERRAIN, &msg);
            report(&ev_val[idx]);
        }
        {
            static bool b_cal_said = false;
            static bool b_mag_said = false;

            if (g_terrain.calibrated && !b_cal_said)
            {
                b_cal_said = true;
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; constant fits int. */
                tm_printf((UB *)"[imu] level reference taken (keep the car "
                                "flat and still at power-on); wheelbase=%d mm "
                                "track=%d mm (measured)\n",
                          (int)CAR_WHEELBASE_MM, (int)CAR_TRACK_MM);
                /* Cast: string literal passed as the T-Monitor UB pointer type.
                 */
                tm_printf((UB *)"[imu] compass: turn the car slowly through "
                                "one full circle to calibrate heading\n");
            }
            static int32_t s_last_span = 0;
            /* Cast: widening, int16_t always fits int32_t. */
            int32_t sx_val = (int32_t)g_terrain.mmax[0] - g_terrain.mmin[0];
            /* Cast: widening, int16_t always fits int32_t. */
            int32_t sy_val = (int32_t)g_terrain.mmax[1] - g_terrain.mmin[1];
            int32_t smin   = (sx_val < sy_val) ? sx_val : sy_val;

            /* Calibration progress (only when the span has grown). */
            if (!b_mag_said && g_terrain.mag_init &&
                (smin >= (s_last_span + 25)))
            {
                s_last_span = smin;
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, int32_t always fits int; constant fits int.
                 */
                tm_printf(
                    (UB *)"[imu] compass span x=%d y=%d (need %d on both)\n",
                    (int)sx_val, (int)sy_val, (int)CAR_MAG_SPAN_OK);
            }
            if (!b_mag_said && terrain_compass_ready(&g_terrain))
            {
                b_mag_said = true;
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, int always fits int; widening, int16_t always
                 * fits int32_t. */
                tm_printf(
                    (UB *)"[imu] compass calibrated (span x=%d y=%d) - heading "
                          "is now usable\n",
                    (int)((int32_t)g_terrain.mmax[0] - g_terrain.mmin[0]),
                    (int)((int32_t)g_terrain.mmax[1] - g_terrain.mmin[1]));
            }
        }
        publish();
    }
}

/*** end of file ***/
