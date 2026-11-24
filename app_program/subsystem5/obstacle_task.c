/** @file obstacle_task.c
 *
 * @brief Buddy 5 hardware glue: HC-SR04 ping, servo, scan sequencing.
 *
 * HC-SR04 (datasheet in pack, VERIFIED): >= 10 us TRIG pulse; ECHO high time
 * = round trip; cm = us / 58; >= 60 ms between measurements.
 * Servo: 50 Hz PWM on GP12 (PWM6 A), 1 us resolution.
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_pins.h"
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "drv_gpio.h"
#include "obstacle_task.h"

#include "drv_obstacle.h"
#define FINE_HALF_SPAN_DEG (15)
/* 2026-10-30: the sensor fell off when swung far left; sweep narrowed
 * from 30-150 to 45-135 deg (coarse step 15).                         */
#define COARSE_FIRST_DEG (CAR_SCAN_FIRST_DEG)
#define COARSE_LAST_DEG  (CAR_SCAN_LAST_DEG)
static obs_profile_t g_last_profile;
/* Packed copy for the mission task (CR1).  Single writer: this task.
 * g_scan_seq is odd while the words are being written.               */
static volatile uint32_t g_scan_words[OBS_RESULT_WORDS];
static volatile uint32_t g_scan_seq = 0U;

/* Publish g_last_profile in packed form (seqlock: odd while writing).
 */
static void
scan_result_publish (void)
{
    uint32_t words[OBS_RESULT_WORDS];
    uint32_t idx;

    obs_result_pack(&g_last_profile, words);
    g_scan_seq = g_scan_seq + 1U;
    for (idx = 0U; idx < OBS_RESULT_WORDS; idx++)
    {
        g_scan_words[idx] = words[idx];
    }
    g_scan_seq = g_scan_seq + 1U;
}

void
obstacle_scan_result (obs_result_t * p_out)
{
    uint32_t words[OBS_RESULT_WORDS];
    uint32_t before;
    uint32_t after;
    uint32_t idx;

    /* The writer runs at a higher priority, so a retry can only follow
     * a rescan that pre-empted this copy; it ends after one more pass.
     */
    do
    {
        before = g_scan_seq;
        for (idx = 0U; idx < OBS_RESULT_WORDS; idx++)
        {
            words[idx] = g_scan_words[idx];
        }
        after = g_scan_seq;
    } while ((0U != (before & 1U)) || (before != after));
    obs_result_unpack(words, p_out);
}
static obs_monitor_t g_mon;
static obs_cfg_t     g_cfg;
static bool          gb_bench =
    false; /* v20.84: bench scan - report only, no mission event */

bool
obstacle_init (void)
{
    g_cfg.stop_cm         = CAR_OBSTACLE_STOP_CM;
    g_cfg.confirm         = CAR_OBSTACLE_CONFIRM;
    g_cfg.range_cm        = CAR_SCAN_RANGE_CM;
    g_cfg.car_width_mm    = CAR_CAR_WIDTH_MM;
    g_cfg.margin_mm       = CAR_BYPASS_MARGIN_MM;
    g_cfg.beam_half_deg10 = CAR_US_BEAM_HALF_DEG10;
    g_cfg.nav_beam_deg10  = CAR_US_NAV_BEAM_DEG10;
    g_cfg.body_left_mm    = CAR_BODY_LEFT_MM;
    g_cfg.body_right_mm   = CAR_BODY_RIGHT_MM;
    g_cfg.square_deg      = CAR_SCAN_SQUARE_DEG;
    obs_monitor_init(&g_mon, &g_cfg);

    return (drv_obstacle_init());
}

/* v20.30 FAST scan (timing requirement): one continuous sweep 45->135,
 * a single ping every CAR_SCAN_SWEEP_STEP_MS while the servo steps
 * CAR_SCAN_SWEEP_STEP_DEG - about 2 s instead of 10-13 s.  A 3-point
 * median along the sweep removes single-ping spikes but keeps the edges.
 * The servo is then pointed at the obstacle's side for the pass.     */
static void scan_report(bool b_retry_allowed, obs_sample_t const * p_s,
                        uint32_t num);

/* v20.36: move the servo in gentle CAR_SCAN_SERVO_STEP_DEG steps, settle,
 * then take the median of @p pings readings (60 ms apart, HC-SR04 rule). */
/* Cast: constant fits int32_t. */
static int32_t g_scan_cur = (int32_t)CAR_SERVO_CENTRE_DEG;

static void
scan_move_to (int32_t a_val)
{
    while (g_scan_cur != a_val)
    {
        int32_t d_val  = a_val - g_scan_cur;
        int32_t sd_val = CAR_SCAN_SERVO_STEP_DEG;
        /* 2026-11-18 team: "moves so fast to the left, normal on the right".
         * Each logic degree is 100/TRAVEL_PCT real servo degrees on that
         * side (left 70 -> 1.43), so equal logic steps swept the left ~1.4x
         * faster.  Same step, but wait longer per step on a stretched side
         * so the sensor turns at the same real speed both ways.          */
        int32_t pct = ((g_scan_cur > 90) || (a_val > 90))
                          ? CAR_SERVO_RIGHT_TRAVEL_PCT
                          : CAR_SERVO_LEFT_TRAVEL_PCT;
        int32_t ms_val =
            (CAR_SCAN_SERVO_STEP_MS * 100) / ((pct > 0) ? pct : 100);
        int32_t st_val;
        st_val =
            (d_val > sd_val) ? sd_val : ((d_val < -sd_val) ? -sd_val : d_val);
        g_scan_cur += st_val;
        /* Cast: g_scan_cur steps toward a target angle in 0..180, so it fits
         * uint32_t. */
        drv_obstacle_servo_set((uint32_t)g_scan_cur);
        /* Casts: result deliberately unused; value is at least 5, so it fits
         * RELTIM. */
        (void)tk_dly_tsk((RELTIM)((ms_val < 5) ? 5 : ms_val));
    }
}

static uint16_t
scan_ping_at (int32_t a_val, uint32_t pings)
{
    uint16_t v_val[3] = { 0U, 0U, 0U };
    uint32_t idx;

    /* v20.78 team 17:38: every probe angle is reached moving the SAME way
     * (increasing angle).  Gear slack makes a servo stop 1-2 deg apart
     * depending on the direction it came from; the left and right edges
     * used to be approached from opposite sides, shifting them in
     * opposite directions - a sideways bias in the left/right decision. */
    if ((CAR_SCAN_APPROACH_DEG > 0) && (a_val < g_scan_cur))
    {
        int32_t under = a_val - CAR_SCAN_APPROACH_DEG;
        /* 2026-11-20 12:55 video: never past the scan's left end - the
         * extra swing pushed the sensor into the wire bundle.            */
        /* Cast: constant fits int32_t. */
        under = (under < (int32_t)CAR_SCAN_FIRST_DEG)
                    ? (int32_t)CAR_SCAN_FIRST_DEG
                    : under;
        scan_move_to(under);
    }
    scan_move_to(a_val);
    /* Casts: result deliberately unused; constant fits TMO. */
    (void)tk_dly_tsk((TMO)CAR_SCAN_SETTLE_MS);
    pings = (pings > 3U) ? 3U : ((pings < 1U) ? 1U : pings);
    for (idx = 0U; idx < pings; idx++)
    {
        v_val[idx] = obstacle_ping_cm();
        /* v20.78: two pings that agree (within 1 cm) settle it - the third
         * is only needed to outvote a disagreement.                  */
        /* Cast: the difference is never negative, so it fits uint32_t. */
        if ((1U == idx) && (3U == pings) &&
            ((uint32_t)((v_val[0] > v_val[1]) ? (v_val[0] - v_val[1])
                                              : (v_val[1] - v_val[0])) <= 1U))
        {
            return (v_val[0] < v_val[1]) ? v_val[0] : v_val[1];
        }
        if ((idx + 1U) < pings)
        {
            /* Casts: result deliberately unused; constant fits TMO. */
            (void)tk_dly_tsk((TMO)CAR_SCAN_SWEEP_STEP_MS);
        }
    }
    if (pings < 3U)
    {
        return v_val[0];
    }
    {
        uint16_t lo_val = (v_val[0] < v_val[1]) ? v_val[0] : v_val[1];
        uint16_t hi_val = (v_val[0] < v_val[1]) ? v_val[1] : v_val[0];
        return (v_val[2] < lo_val)
                   ? lo_val
                   : ((v_val[2] > hi_val) ? hi_val
                                          : v_val[2]); /* median of 3 */
    }
}

static void
do_scan_fast (bool b_retry_allowed)
{
    obs_sample_t s_val[OBS_MAX_SAMPLES];
    uint32_t     num = 0U;
    int32_t      a_val;
    int32_t      lo_val = 181;
    int32_t      hi_val = -1;
    int32_t      box_cm = CAR_SCAN_RANGE_CM;

    /* v20.90 team 09:49: scans 2 and 3 swung "very fast" - this assumed
     * the sensor was at centre, but after scan 1 it was left pointing to
     * the side, so the first step was a full jump.  Start from where the
     * servo really is.                                                  */
    /* Cast: the servo angle is 0..180, fits int32_t. */
    g_scan_cur = (int32_t)drv_obstacle_servo_deg();
    /* 1. Coarse: every 15 deg (finds roughly where the obstacle is). */
    for (a_val = COARSE_FIRST_DEG;
         (a_val <= COARSE_LAST_DEG) && (num < OBS_MAX_SAMPLES);
         a_val += CAR_SCAN_COARSE_STEP_DEG)
    {
        /* Cast: a_val is a scan angle in 50..130, fits uint8_t. */
        s_val[num].angle_deg = (uint8_t)a_val;
        s_val[num].dist_cm   = scan_ping_at(a_val, CAR_SCAN_COARSE_PINGS);
        num++;
    }
    /* v20.73 team 16:43 log: the 60-deg probe hit a DIFFERENT object at
     * 50 cm (box at 21 cm) and the left edge was bisected between 45 and
     * 60 instead of 60 and 75 - left edge 25 mm too far out.  The box is
     * now only the run of coarse probes within SAME_OBJ_CM of the nearest
     * one, contiguous around it; the bisection uses the same test.      */
    {
        uint32_t kdx;
        uint32_t kmin = 0U;
        uint16_t dmin = 0xFFFFU;
        for (kdx = 0U; kdx < num; kdx++)
        {
            if (s_val[kdx].dist_cm < dmin)
            {
                dmin = s_val[kdx].dist_cm;
                kmin = kdx;
            }
        }
        /* Cast: widening, uint16_t always fits int32_t. */
        if ((int32_t)dmin <= CAR_SCAN_RANGE_CM)
        {
            /* Cast: widening, uint16_t always fits int32_t. */
            box_cm = (int32_t)dmin + CAR_SCAN_SAME_OBJ_CM;
            box_cm = (box_cm > CAR_SCAN_RANGE_CM) ? CAR_SCAN_RANGE_CM : box_cm;
            /* Cast: widening, uint8_t always fits int32_t. */
            lo_val = (int32_t)s_val[kmin].angle_deg;
            hi_val = lo_val;
            /* Cast: widening, uint16_t always fits int32_t. */
            for (kdx = kmin + 1U;
                 (kdx < num) && ((int32_t)s_val[kdx].dist_cm <= box_cm); kdx++)
            {
                /* Cast: widening, uint8_t always fits int32_t. */
                hi_val = (int32_t)s_val[kdx].angle_deg;
            }
            /* Cast: widening, uint16_t always fits int32_t. */
            for (kdx = kmin;
                 (kdx > 0U) && ((int32_t)s_val[kdx - 1U].dist_cm <= box_cm);
                 kdx--)
            {
                /* Cast: widening, uint8_t always fits int32_t. */
                lo_val = (int32_t)s_val[kdx - 1U].angle_deg;
            }
        }
    }
    /* 2. Each edge by bisection down to 1 deg, median of 3 pings each:
     *    the edge lies between the outermost coarse hit and the coarse
     *    miss next to it.  All probes are kept (the estimate uses the
     *    hit and the miss closest to each other).                      */
    if (hi_val >= 0)
    {
        int32_t side;
        for (side = 0; side < 2; side++)
        {
            int32_t in_val = (0 == side) ? hi_val : lo_val; /* hit  */
            int32_t out    = (0 == side) ? (hi_val + CAR_SCAN_COARSE_STEP_DEG)
                                         : (lo_val - CAR_SCAN_COARSE_STEP_DEG);

            if ((out > COARSE_LAST_DEG) || (out < COARSE_FIRST_DEG))
            {
                continue; /* edge beyond the sweep */
            }
            while (((out - in_val) > 1) || ((in_val - out) > 1))
            {
                int32_t  mid = (in_val + out) / 2;
                uint16_t d_val;

                if (num >= OBS_MAX_SAMPLES)
                {
                    break;
                }
                d_val = scan_ping_at(mid, CAR_SCAN_EDGE_PINGS);
                /* Cast: mid lies between two scan angles in 50..130, fits
                 * uint8_t. */
                s_val[num].angle_deg = (uint8_t)mid;
                s_val[num].dist_cm   = d_val;
                num++;
                /* Cast: widening, uint16_t always fits int32_t. */
                if ((int32_t)d_val <= box_cm)
                {
                    in_val = mid;
                }
                else
                {
                    out = mid;
                }
            }
        }
    }
    scan_report(b_retry_allowed, s_val, num);
    /* Point the sensor at the obstacle's side for the pass (fast steps). */
    {
        /* v20.90: same speed as the scan (scan_move_to), and back to the
         * centre when another scan follows (square-up, retry).         */
        /* v21.02 team 18:07: after the scan the sensor stayed pointing to
         * the side - point it straight ahead again.  The bypass turns it to
         * the box's side itself when the car is alongside (side look).  */
        /* Cast: constant fits int32_t. */
        int32_t target = (int32_t)CAR_SERVO_CENTRE_DEG;

        /* 2026-11-20 team video: coming back from the right end it stopped
         * ~10-15 deg short of straight (servo slack).  Arrive at the centre
         * the same way the probes do: from a little to the left.        */
        if ((CAR_SCAN_APPROACH_DEG > 0) && (target < g_scan_cur))
        {
            scan_move_to(target - CAR_SCAN_APPROACH_DEG);
        }
        scan_move_to(target);
        /* v21.03 team 18:13: it stopped short of the middle - the pulses
         * were switched off 120 ms after the last step, before the servo
         * (with the sensor and its cables) had got there.  Give it time. */
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(500);
        drv_obstacle_servo_hold_off();
    }
}

static void
do_scan (bool b_retry_allowed)
{
    obs_sample_t s_val[OBS_MAX_SAMPLES];
    uint32_t     num    = 0U;
    int32_t      lo_val = 181;
    int32_t      hi_val = -1;
    int32_t      a_val;

    /* Stage 1: coarse. */
    for (a_val = COARSE_FIRST_DEG; a_val <= COARSE_LAST_DEG;
         a_val += CAR_SCAN_COARSE_STEP_DEG)
    {
        /* Cast: a_val is a scan angle in 50..130, fits uint32_t. */
        drv_obstacle_servo_to((uint32_t)a_val);
        /* Cast: a_val is a scan angle in 50..130, fits uint8_t. */
        s_val[num].angle_deg = (uint8_t)a_val;
        s_val[num].dist_cm   = drv_obstacle_ping_median();
        /* Cast: widening, uint16_t always fits int32_t. */
        if ((int32_t)s_val[num].dist_cm <= CAR_SCAN_RANGE_CM)
        {
            lo_val = (a_val < lo_val) ? a_val : lo_val;
            hi_val = (a_val > hi_val) ? a_val : hi_val;
        }
        num++;
    }

    /* Stage 2 (v20.29): 2-deg steps across each EDGE region (between the
     * last coarse miss and the first coarse hit) for the width estimate,
     * 5-deg steps across the middle.                                     */
    if (hi_val >= 0)
    {
        int32_t from   = ((lo_val - FINE_HALF_SPAN_DEG) < COARSE_FIRST_DEG)
                             ? COARSE_FIRST_DEG
                             : (lo_val - FINE_HALF_SPAN_DEG);
        int32_t to_val = ((hi_val + FINE_HALF_SPAN_DEG) > COARSE_LAST_DEG)
                             ? COARSE_LAST_DEG
                             : (hi_val + FINE_HALF_SPAN_DEG);

        for (a_val = from; (a_val <= to_val) && (num < OBS_MAX_SAMPLES);)
        {
            bool b_edge = (a_val < lo_val) || (a_val > hi_val);
            if ((a_val % CAR_SCAN_COARSE_STEP_DEG) != 0)
            {
                /* Cast: a_val is a scan angle in 50..130, fits uint32_t. */
                drv_obstacle_servo_to((uint32_t)a_val);
                /* Cast: a_val is a scan angle in 50..130, fits uint8_t. */
                s_val[num].angle_deg = (uint8_t)a_val;
                s_val[num].dist_cm   = drv_obstacle_ping_median();
                num++;
            }
            a_val += b_edge ? CAR_SCAN_EDGE_STEP_DEG : CAR_SCAN_FINE_STEP_DEG;
        }
    }
    drv_obstacle_servo_to(CAR_SERVO_CENTRE_DEG);
    scan_report(b_retry_allowed, s_val, num);
}

static void
scan_report (bool b_retry_allowed, obs_sample_t const * p_s, uint32_t num)
{
    avoidance_req_msg_t req = { 0 };

    /* Stage 3/4: profile and plan. */
    obs_profile(&g_cfg, p_s, num, b_retry_allowed, &g_last_profile);
    scan_result_publish();

    /* v20.10: raw readings (scan order; logic angle below 90 = LEFT) and
     * the box edges, so a log shows exactly where the car thinks it is.  */
    {
        uint32_t kdx;
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"[obst] scan deg=cm (below 90 = LEFT):");
        for (kdx = 0U; kdx < num; kdx++)
        {
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint8_t always fits unsigned int; widening, uint16_t
             * always fits unsigned int. */
            tm_printf((UB *)" %u=%u", (unsigned)p_s[kdx].angle_deg,
                      (unsigned)p_s[kdx].dist_cm);
        }
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"\n");
        if (g_last_profile.present)
        {
            int32_t w_val  = g_last_profile.est_width_mm;
            int32_t el_val = g_last_profile.est_left_mm;
            int32_t er_val = g_last_profile.est_right_mm;

            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int always fits int; widening, int32_t always fits int;
             * widening, uint16_t always fits unsigned int; constant fits int.
             */
            tm_printf((UB *)"[obst] WIDTH ESTIMATE: %d.%d cm  (left edge %d "
                            "mm, right edge %d mm from the "
                            "car centre line, + = left; distance %u cm; beam "
                            "%d.%d deg)\n",
                      (int)(w_val / 10), (int)(w_val % 10), (int)el_val,
                      (int)er_val, (unsigned)g_last_profile.closest_cm,
                      (int)(CAR_US_BEAM_HALF_DEG10 / 10),
                      (int)(CAR_US_BEAM_HALF_DEG10 % 10));
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint16_t always fits unsigned int; widening, uint8_t
             * always fits unsigned int. */
            tm_printf(
                (UB *)"[obst] width calib: d0=%u cm, outer hits L=%u deg (gap "
                      "%u) R=%u deg (gap %u)%s\n",
                (unsigned)g_last_profile.closest_cm,
                (unsigned)g_last_profile.est_hit_l_deg,
                (unsigned)g_last_profile.est_step_l_deg,
                (unsigned)g_last_profile.est_hit_r_deg,
                (unsigned)g_last_profile.est_step_r_deg,
                ((0U == g_last_profile.est_step_l_deg) ||
                 (0U == g_last_profile.est_step_r_deg))
                    ? "  (an edge is at the scan limit - estimate unreliable)"
                    : "");
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int16_t always fits int; widening, int always fits int.
             */
            tm_printf((UB *)"[obst] box reaches %dcm to the LEFT and %dcm to "
                            "the RIGHT "
                            "of the car centre line; face %d deg off square (+ "
                            "= turn left to face it)\n",
                      (int)g_last_profile.left_edge_cm,
                      (int)(-g_last_profile.right_edge_cm),
                      (int)g_last_profile.face_yaw_deg);
        }
    }

    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * uint32_t always fits unsigned int; widening, _Bool always fits int;
     * widening, uint16_t always fits unsigned int; widening, uint8_t always
     * fits unsigned int; every avoid_action_t value fits int; widening, int16_t
     * always fits int. */
    tm_printf(
        (UB *)"[obst] %u samples, present=%d closest=%ucm@%udeg width=%ucm "
              "clearL=%u clearR=%u action=%d shift=%dmm\n",
        (unsigned)num, (int)g_last_profile.present,
        (unsigned)g_last_profile.closest_cm,
        (unsigned)g_last_profile.closest_deg, (unsigned)g_last_profile.width_cm,
        (unsigned)g_last_profile.clear_l_cm,
        (unsigned)g_last_profile.clear_r_cm, (int)g_last_profile.action,
        (int)g_last_profile.shift_mm);

    if (gb_bench)
    {
        return; /* bench: nobody to tell */
    }
    /* Cast: every avoid_action_t value fits uint32_t. */
    req.action     = (uint32_t)g_last_profile.action & 0x7U;
    req.width_cm   = g_last_profile.width_cm;
    req.clear_l_cm = g_last_profile.clear_l_cm;
    req.clear_r_cm = g_last_profile.clear_r_cm;
    car_post(EVT_SRC_AVOID, &req);
}

/* v20.84 bench: one full obstacle scan + decision, car stationary (sensor
 * test mode, GP20).  Lets the team place a box and see what the car
 * measures and which way it WOULD go, many times, without driving.   */
void
obstacle_bench_scan (void)
{
    gb_bench = true;
    do_scan_fast(false);
    gb_bench = false;
    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * int always fits int. */
    tm_printf((UB *)"[bench] box face %d deg off square (turn %s to face it)\n",
              (int)((g_last_profile.face_yaw_deg < 0)
                        ? -g_last_profile.face_yaw_deg
                        : g_last_profile.face_yaw_deg),
              (g_last_profile.face_yaw_deg < 0) ? "right" : "left");
    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * int16_t always fits int; widening, int always fits int. */
    tm_printf((UB *)"[bench] decision: %s   (box %d cm LEFT / %d cm RIGHT of "
                    "the sensor, width estimate %d.%d cm)\n",
              (AVOID_SQUARE_UP == g_last_profile.action)
                  ? "square up to the box, then rescan"
              : (AVOID_BYPASS_LEFT == g_last_profile.action)
                  ? "bypass LEFT"
                  : ((AVOID_BYPASS_RIGHT == g_last_profile.action)
                         ? "bypass RIGHT"
                         : ((AVOID_CONTINUE == g_last_profile.action)
                                ? "carry on (not in the path)"
                                : "no bypass")),
              (int)g_last_profile.left_edge_cm,
              (int)(-g_last_profile.right_edge_cm),
              (int)(g_last_profile.est_width_mm / 10),
              (int)(g_last_profile.est_width_mm % 10));
}

void
obstacle_task (INT stacd, void * p_exinf)
{
    uint32_t no_echo_run = 0U;

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;

    /* Boot self-test (v20.2): the servo did not sweep on the car.  Turn the
     * sensor right, left and back while printing a distance at each, so a
     * hand held to one side shows whether it really turns.               */
    {
        static const uint32_t angle[3] = { 45U, 135U, CAR_SERVO_CENTRE_DEG };
        uint16_t              d_val[3];
        int32_t               idx;

        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"[obst] servo self-test: pulse on GP12-GP15 (all servo "
                        "headers), "
                        "sweeping LEFT (45) -> RIGHT (135) -> centre (90) - "
                        "watch the sensor\n");
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * constant fits int. */
        tm_printf((UB *)"[obst] servo settings: trim=%d leftpct=%d rightpct=%d "
                        "hold=%d approach=%d\n",
                  (int)CAR_SERVO_TRIM_DEG, (int)CAR_SERVO_LEFT_TRAVEL_PCT,
                  (int)CAR_SERVO_RIGHT_TRAVEL_PCT, (int)CAR_SERVO_HOLD_ALWAYS,
                  (int)CAR_SCAN_APPROACH_DEG);
        for (idx = 0; idx < 3; idx++)
        {
            drv_obstacle_servo_to(angle[idx]);
            /* Cast: result deliberately unused. */
            (void)tk_dly_tsk(300);
            d_val[idx] = drv_obstacle_ping_median();
        }
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, uint16_t always fits unsigned int. */
        tm_printf((UB *)"[obst] servo self-test: left(45)=%ucm right(135)=%ucm "
                        "centre(90)=%ucm\n",
                  (unsigned)d_val[0], (unsigned)d_val[1], (unsigned)d_val[2]);
    }

    for (;;)
    {
        scan_req_msg_t req;
        uint16_t       cm_val;

        /* Cast: constant fits TMO. */
        if (CAR_MSG_BYTES == tk_rcv_mbf(g_scan_q, &req, (TMO)CAR_PERIOD_US_MS))
        {
            if (req.look != 0U)
            {
                /* Bypass check (v20.5): the car has stopped after a move;
                 * look straight ahead once and report the distance.      */
                avoidance_req_msg_t msg = { 0 };
                uint16_t            d_val;

                uint32_t deg =
                    (req.aim != 0U) ? req.aim_deg : CAR_SERVO_CENTRE_DEG;

                if (req.aim != 0U)
                {
                    /* 2026-11-20: get there at scan speed (~57 deg/s, not
                     * 25) - the side probe needs it aimed by the end of
                     * the car's spin.                                  */
                    /* Cast: the servo angle is 0..180, fits int32_t. */
                    g_scan_cur = (int32_t)drv_obstacle_servo_deg();
                    /* Cast: deg is the 8-bit aim angle or the 90 deg centre,
                     * fits int32_t. */
                    scan_move_to((int32_t)deg);
                    drv_obstacle_servo_hold(
                        deg); /* 2026-11-18: keep it facing the box */
                }
                else
                {
                    drv_obstacle_servo_to(deg);
                }
                d_val = drv_obstacle_ping_median();
                /* Cast: constant fits uint32_t. */
                msg.action = (uint32_t)AVOID_LOOK;
                /* Cast: value is clamped to 255, so it fits uint8_t. */
                msg.width_cm = (uint8_t)((d_val > 255U) ? 255U : d_val);
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int; widening,
                 * uint16_t always fits unsigned int. */
                tm_printf((UB *)"[obst] look at %u deg: %u cm\n", (unsigned)deg,
                          (unsigned)d_val);
                car_post(EVT_SRC_AVOID, &msg);
            }
            else if (CAR_SCAN_FAST != 0)
            {
                do_scan_fast(req.retry_allowed != 0U);
            }
            else
            {
                do_scan(req.retry_allowed != 0U);
            }
            obs_monitor_init(&g_mon, &g_cfg); /* fresh validation */
            continue;
        }

        cm_val = obstacle_ping_cm();
        {
            uint32_t w_val = car_atomic_read(&g_obstacle_word);
            uint32_t seq   = ((w_val >> OW_SEQ_SHIFT) + 1U) & 0xFFU;
            /* Cast: widening, uint16_t always fits uint32_t. */
            car_atomic_write(
                &g_obstacle_word,
                (w_val &
                 ~((0x1FFUL << OW_DIST_SHIFT) | (1UL << OW_DETECT_SHIFT) |
                   (0xFFUL << OW_SEQ_SHIFT))) |
                    ((uint32_t)cm_val << OW_DIST_SHIFT) |
                    ((g_mon.detected ? 1UL : 0UL) << OW_DETECT_SHIFT) |
                    (seq << OW_SEQ_SHIFT));
        }

        /* Persistent silence -> FAULT_US_NO_ECHO (sensor unplugged?).  Open
         * space beyond 4 m also gives no echo, so this is non-critical.    */
        /* Cast: constant fits uint16_t. */
        no_echo_run =
            ((uint16_t)CAR_US_NO_ECHO_CM == cm_val) ? (no_echo_run + 1U) : 0U;
        if (50U == no_echo_run)
        {
            /* Casts: constant fits uint32_t; constant fits car_fault_t. */
            car_atomic_set_bits(&g_sys_status,
                                (uint32_t)FAULT_US_NO_ECHO << SYS_FAULT_SHIFT);
        }
        else if (0U == no_echo_run)
        {
            /* Casts: constant fits uint32_t; constant fits car_fault_t. */
            car_atomic_clear_bits(&g_sys_status, (uint32_t)FAULT_US_NO_ECHO
                                                     << SYS_FAULT_SHIFT);
        }
        else
        {
            /* no change */
        }

        if (obs_monitor_step(&g_mon, cm_val))
        {
            obstacle_event_msg_t msg = { 0 };

            msg.detected = g_mon.detected ? 1U : 0U;
            /* Cast: widening to the field type, masked to the field width. */
            msg.distance_cm = (uint32_t)cm_val & 0x1FFU;
            /* Cast: widening to the field type, masked to the field width. */
            msg.valid_count = (uint32_t)g_cfg.confirm & 0x7U;
            car_post(EVT_SRC_OBSTACLE, &msg);
        }
    }
}

/*** end of file ***/
