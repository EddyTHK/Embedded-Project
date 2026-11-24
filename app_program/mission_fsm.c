/** @file mission_fsm.c
 *
 * @brief Mission Controller statechart (see mission_fsm.h).
 */
#include <stddef.h>
#include "mission_fsm.h"
#include "car_config.h"

#define SEQ_MASK         (0xFU)
#define RESET_ARG        (0xFFFU) /* STOP + this arg clears motion faults */
#define DEG_90           (90U)
#define DEG_180          (180U)
#define SEARCH_CREEP_MM  (80U)
#define SEARCH_MAX_DEG   (180U)
#define REVERSE_RETRY_MM (100U)
#define RESCAN_WINDOW_MM (300U)
/* v20.14: 2 car lengths */
#define BYPASS_MIN_SHIFT_MM (CAR_BYPASS_MIN_SHIFT_MM)
#define BYPASS_MAX_SHIFT_MM (700)
#define BYPASS_MIN_DEPTH_MM (150)
/* 2026-10-30: on turning back toward the line the car clipped the box -
 * the pass leg ended too early.  Car length + turning clearance raised. */
#define BYPASS_CAR_LEN_MM      (300)
#define BYPASS_MAX_PASS_MM     (1500)
#define BYPASS_SEARCH_EXTRA_MM (300)
#define BYPASS_FINAL_LEG       (5U)
/* Step-by-step bypass (v20.5, team request: stop after each move, scan
 * again, and make sure the car gets back to the black line).            */
#define BYP_NONE      (0U)
#define BYP_AHEAD     (1U) /* parallel to the line: is the way ahead clear? */
#define BYP_LINE      (2U) /* facing the line: is the box still in between? */
#define BYP_FINAL     (3U) /* driving to the line                   */
#define BYP_PASS_AIM  (4U) /* turning the sensor towards the box     */
#define BYP_PASS      (5U) /* driving past, watching the box live    */
#define BYP_PASS_SCAN (6U) /* v20.26: stopped mid-pass for a full scan */
#define BYP_FAST      (7U) /* v20.30: continuous S-curve, no stops      */
#define BYP_TRAP      (8U) /* v20.55: trapezium - out, along, back       */
#define BYP_SCAN_STEP_MM (100U) /* v20.26: drive this far between them      */
/* scan says "in the path" by less than this = clear * (scan edges are widened
 * ~3 cm for safety) */
#define BYP_SCAN_TOL_MM (35)
/* logic angle: sensor aimed left (bypass right) */
#define BYP_SIDE_LEFT_DEG (45U)
/* logic angle: sensor aimed right (bypass left) */
#define BYP_SIDE_RIGHT_DEG (135U)
#define BYP_SEEN_CM (80U) /* side reading nearer than this = box beside */
/* side clear for this much travel = box passed * (rides out single no-echo
 * readings) */
#define BYP_CLEAR_MM    (50)
#define BYP_NOT_SEEN_MM (400) /* never saw it within this = already past */
/* v20.12: travel past the box's back edge before the car may pivot
 * towards the line: sensor-to-axle + half the body + margin.  Pivoting on
 * the axle, nothing behind the axle swings towards the box, and the body
 * ahead of it must be clear of the box's back edge by this much.         */
#define BYP_TURN_CLEAR_MM                                                      \
    (CAR_SONAR_TO_AXLE_MM + (CAR_CAR_WIDTH_MM / 2) + CAR_BYPASS_MARGIN_MM)
#define BYP_LAT_MAX_MM    (450) /* cap on the 45-deg beam lead            */
#define BYP_CLOSE_CONFIRM (2U)  /* too-close readings in a row to act    */
#define BYP_CLOSE_STEP_MM (50U)
/* v20.24: turn at least this before the tape ends it */
#define BYP_REJOIN_MIN_DEG (45)
#define BYP_BACKOFF_MM     (80U) /* v20.22: reverse before stepping out */
/* one reading this close while moving = act */
#define BYP_VERY_CLOSE_CM (10U)
/* v20.21: search past the measured line position */
/* side-step when drifting too close */
#define BYP_FINAL_EXTRA_MM (150)
/* v20.13: at 45 deg a reading nearer than this would put the box inside
 * the car's own width - physically impossible without a crash.  The
 * 2026-10-30 log read 10-12 cm at 45 deg after three 6 cm step-outs (the
 * box would have moved away), so these are false echoes: ignore them.   */
#define BYP_SELF_CM        (14) /* 2026-10-30 logs: 10-13 cm false echoes */
#define BYP_CLOSE_AFTER_MM (30) /* too-close only once moving (fresh pings) */
/* Too close while passing: at 45 deg the box's side is d*0.71 from the
 * car's centre line; keep at least half the safe margin beside the body. */
#define BYP_TOO_CLOSE_CM                                                       \
    ((((CAR_CAR_WIDTH_MM / 2) + (CAR_BYPASS_MARGIN_MM / 2)) * 141) / 1000)
#define BYP_MAX_CLOSE_TRIES (3U)
#define BYP_AHEAD_CLEAR_CM  (35)  /* closer than this ahead = still blocked */
#define BYP_SIDE_STEP_MM    (50U) /* extra side-step when still blocked ahead */
#define BYP_PASS_STEP_MM    (150U) /* extra pass when the box is still beside */
/* box nearer than shift + this = in the way */
#define BYP_LINE_MARGIN_MM (100)
#define BYP_MAX_SIDE_TRIES (3U)
#define BYP_MAX_PASS_TRIES (6U)
#define JUNCTION_CLEAR_MM  (40U) /* straight on: past the crossing line */
/* Mean wheel travel for roughly 60 degrees of an in-place pivot. */
/* CAR_MM: see car_config.h */
#define RIGHT_CAPTURE_MIN_MM                                                   \
    ((uint32_t)CAR_MM((CAR_TRACK_MM * 355) / (6 * 113)))
#define RIGHT_CONTACT_MS (20U)

/* ---------------------------------------------------------------- helpers */
/* ------------------------------------------------------ dead reckoning
 * v20.21: track the car's position from the wheel encoders during the
 * whole bypass, so every move (side-steps, step-outs, drift) adds up into
 * one "how far off the line am I" figure, and the turns back are sized
 * from the measured heading instead of assuming each turn was exactly 90.
 * NOTE: wheel slip during on-the-spot turns is invisible to the encoders,
 * so this cannot correct turns that skid (needs the turn test / scale).   */
/* pi*D um *1000 */
#define ODO_UM_PER_COUNT_NUM (3141593LL * CAR_WHEEL_DIAMETER_MM)
#define ODO_UM_PER_COUNT_DEN (1000LL * CAR_ENC_COUNTS_PER_REV)
/* effective */
#define ODO_TRACK_L_UM ((int64_t)CAR_TRACK_MM * CAR_TURN_SCALE_L_PCT * 10)
#define ODO_TRACK_R_UM ((int64_t)CAR_TRACK_MM * CAR_TURN_SCALE_R_PCT * 10)
/* v20.30: rolling curves (both wheels forward) slip far less than spins. */
#define ODO_TRACK_ARC_UM  ((int64_t)CAR_TRACK_MM * CAR_ARC_TRACK_SCALE_PCT * 10)
#define ODO_MIN_TRAVEL_UM (20000U) /* less = no encoder data: use the plan */

static int32_t
odo_sin_q15 (int32_t deg) /* Bhaskara, any angle, Q15 */
{
    int32_t sgn = 1;
    int32_t p_val;

    deg %= 360;
    deg = (deg < 0) ? (deg + 360) : deg;
    if (deg > 180)
    {
        deg -= 180;
        sgn = -1;
    }
    p_val = deg * (180 - deg);
    return (sgn * ((4 * p_val * 32768) / (40500 - p_val)));
}

/** Heading in whole degrees, + = turned left (CCW) since the bypass began. */
static int32_t
odo_heading_deg (mission_fsm_t const * p_m)
{
    return p_m->byp_hd_mdeg / 1000;
}

static void
odo_reset (mission_fsm_t * p_m, mission_ctx_t const * p_ctx)
{
    p_m->byp_x_um    = 0;
    p_m->byp_y_um    = 0;
    p_m->byp_hd_mdeg = 0;
    p_m->byp_odo_um  = 0U;
    p_m->byp_prev_l  = p_ctx->enc_l;
    p_m->byp_prev_r  = p_ctx->enc_r;
    p_m->byp_odo_on  = true;
}

static void
odo_update (mission_fsm_t * p_m, mission_ctx_t const * p_ctx)
{
    int32_t dl_val;
    int32_t dr_val;
    int32_t ds_val;
    int32_t h_val;

    if (!p_m->byp_odo_on)
    {
        return;
    }
    /* Cast: widening, int32_t always fits int64_t. */
    dl_val = (int32_t)(((int64_t)(p_ctx->enc_l - p_m->byp_prev_l) *
                        ODO_UM_PER_COUNT_NUM) /
                       ODO_UM_PER_COUNT_DEN);
    /* Cast: widening, int32_t always fits int64_t. */
    dr_val          = (int32_t)(((int64_t)(p_ctx->enc_r - p_m->byp_prev_r) *
                                 ODO_UM_PER_COUNT_NUM) /
                                ODO_UM_PER_COUNT_DEN);
    p_m->byp_prev_l = p_ctx->enc_l;
    p_m->byp_prev_r = p_ctx->enc_r;
    h_val           = odo_heading_deg(p_m);
    ds_val          = (dl_val + dr_val) / 2;
    {
        /* Cast: widening, int32_t always fits int64_t. */
        int64_t dt_val =
            (int64_t)dr_val - (int64_t)dl_val; /* + = turning left */
        /* Cast: constant fits int64_t. */
        int64_t trk = p_m->odo_arc
                          ? ODO_TRACK_ARC_UM
                          : ((dt_val >= 0) ? ODO_TRACK_L_UM : ODO_TRACK_R_UM);
        /* Cast: per-tick heading change in millidegrees (wheel difference of a
         * few mm over the track), far inside int32_t. */
        p_m->byp_hd_mdeg += (int32_t)((dt_val * 57296LL) / trk);
    }
    /* Cast: widening, int32_t always fits int64_t. */
    p_m->byp_x_um += (int32_t)(((int64_t)ds_val * odo_sin_q15(h_val)) / 32768);
    /* Cast: widening, int32_t always fits int64_t. */
    p_m->byp_y_um +=
        (int32_t)(((int64_t)ds_val * odo_sin_q15(90 - h_val)) / 32768);
    /* Cast: the sum of two absolute values is non-negative, fits uint32_t. */
    p_m->byp_odo_um += (uint32_t)(((dl_val < 0) ? -dl_val : dl_val) +
                                  ((dr_val < 0) ? -dr_val : dr_val));
}

static bool
odo_valid (mission_fsm_t const * p_m)
{
    return (p_m->byp_odo_on && (p_m->byp_odo_um >= ODO_MIN_TRAVEL_UM));
}

/* v20.25: is tape seen now plausibly OUR line?  The mat has a curve and a
 * cross line beside the straight; 2026-10-30 21:43 log: the car met tape
 * after 3 cm while the encoders put it 17-21 cm from the line, turned
 * onto that other tape and drove off left.  Accept tape only when the
 * tracked offset says the line sensors (60 mm ahead) can be at the line. */
#define BYP_LINE_GATE_MM (130)

static bool
odo_near_line (mission_fsm_t const * p_m)
{
    int32_t x_val;

    if (!odo_valid(p_m))
    {
        return true; /* no encoder data: trust the sensors */
    }
    x_val = p_m->byp_x_um / 1000;
    x_val = (x_val < 0) ? -x_val : x_val;
    return (x_val <= BYP_LINE_GATE_MM);
}

/** Turn (deg, 30..150) that brings the heading to @p target_deg. */
static uint16_t
odo_turn_to (mission_fsm_t const * p_m, int32_t target_deg, uint16_t planned)
{
    int32_t t_val;

    if (!odo_valid(p_m))
    {
        return planned;
    }
    t_val = target_deg - odo_heading_deg(p_m);
    t_val = (t_val < 0) ? -t_val : t_val;
    /* Cast: clamped to 30..150 first, so it fits uint16_t. */
    return (uint16_t)((t_val < 30) ? 30 : ((t_val > 150) ? 150 : t_val));
}

/* v20.38: the turn ONTO the line is only an upper bound - it ends at the
 * first tape the line sensors find.  It used odo_turn_to(), which takes
 * the encoder heading at face value and can return as little as 30 deg:
 * 2026-11-04 10:43 run - the encoders said 13 deg, the car was really ~90
 * deg across the line, so the spin stopped after 30 deg ("no final turn").
 * Now: what the encoders think is needed + 60 deg, at least 120.        */
static uint16_t
rejoin_turn_deg (mission_fsm_t const * p_m)
{
    int32_t t_val = 120;

    if (odo_valid(p_m))
    {
        int32_t h_val = odo_heading_deg(p_m);
        h_val         = (h_val < 0) ? -h_val : h_val;
        t_val         = h_val + 60;
        t_val         = (t_val < 120) ? 120 : ((t_val > 160) ? 160 : t_val);
    }
    /* Cast: clamped to 120..160 first, so it fits uint16_t. */
    return (uint16_t)t_val;
}

static uint8_t
emit (mission_fsm_t * p_m, mission_out_t * p_out, motion_op_t op_val,
      uint32_t speed, uint32_t arg)
{
    motion_cmd_msg_t msg = { 0 };

    /* Cast: masked to 4 bits, fits uint8_t. */
    p_m->seq = (uint8_t)((p_m->seq + 1U) & SEQ_MASK);
    /* Cast: every motion_op_t value fits uint32_t. */
    msg.op    = (uint32_t)op_val & 0x7U;
    msg.speed = speed & 0x3FFU;
    msg.arg   = arg & 0xFFFU;
    /* Cast: widening to the field type, masked to the field width. */
    msg.seq = (uint32_t)p_m->seq & 0xFU;
    if (p_out->n_cmd < MISSION_MAX_OUT_CMDS)
    {
        p_out->cmd[p_out->n_cmd] = msg;
        p_out->n_cmd++;
    }
    return (p_m->seq);
}

static void
start_seq (mission_fsm_t * p_m, mission_out_t * p_out,
           mission_step_t const * p_steps, uint32_t num, after_seq_t after)
{
    uint32_t idx;

    num = (num > MISSION_MAX_STEPS) ? MISSION_MAX_STEPS : num;
    for (idx = 0U; idx < num; idx++)
    {
        p_m->steps[idx] = p_steps[idx];
    }
    p_m->n_steps      = num;
    p_m->step         = 0U;
    p_m->after        = after;
    p_m->seq_active   = (num > 0U);
    p_m->waiting_stop = false;
    if (num > 0U)
    {
        /* Cast: result deliberately unused. */
        (void)emit(p_m, p_out, (motion_op_t)p_steps[0].op, p_steps[0].speed,
                   p_steps[0].arg);
    }
}

static void
stop_and_wait (mission_fsm_t * p_m, mission_out_t * p_out)
{
    p_m->seq_active   = false;
    p_m->stop_seq     = emit(p_m, p_out, MOTION_OP_STOP, 0U, 0U);
    p_m->waiting_stop = true;
}

static void
enter_follow (mission_fsm_t * p_m, mission_out_t * p_out)
{
    p_m->nav               = NAV_LINE_FOLLOWING;
    p_m->seq_active        = false;
    p_m->waiting_stop      = false;
    p_m->realign_turn      = 0;
    p_m->search_final_leg  = false;
    p_m->byp_phase         = 0U; /* any bypass is over */
    p_m->waiting_look      = false;
    p_m->rejoin_active     = false;
    p_m->escape_leg        = false;
    p_m->return_leg        = false;
    p_m->trap_return       = false;
    p_m->acq_active        = false;
    p_m->acq_sweep         = false;
    p_m->junction_recovery = false;
    /* Cast: result deliberately unused. */
    (void)emit(p_m, p_out, MOTION_OP_FOLLOW_LINE, (uint32_t)p_m->cfg.cruise,
               0U);
    p_out->log = "follow line";
}

/* Change the line-follow speed without changing navigation state. */
static void
follow_at (mission_fsm_t * p_m, mission_out_t * p_out, int32_t speed)
{
    /* Cast: result deliberately unused. */
    (void)emit(p_m, p_out, MOTION_OP_FOLLOW_LINE, (uint32_t)speed, 0U);
}

static bool
scan_slowdown (mission_fsm_t const * p_m)
{
    return ((p_m->cfg.barcode_speed > 0) &&
            (p_m->cfg.barcode_speed < p_m->cfg.cruise));
}

static void
scan_forward (mission_fsm_t * p_m, mission_out_t * p_out)
{
    /* Continuous straight drive balances wheel travel using the encoders. */
    /* Cast: result deliberately unused. */
    (void)emit(p_m, p_out, MOTION_OP_FORWARD, (uint32_t)p_m->cfg.barcode_speed,
               0U);
}

static void
enter_fault (mission_fsm_t * p_m, mission_out_t * p_out, car_fault_t bits,
             bool b_estop, const char * p_why)
{
    p_m->mission           = MISSION_FAULT;
    p_m->seq_active        = false;
    p_m->waiting_look      = false;
    p_m->byp_phase         = 0U;
    p_m->waiting_stop      = false;
    p_m->dwelling          = false;
    p_m->barcode_count     = 0U;
    p_m->barcode_reversing = false;
    p_m->junction_recovery = false;
    /* Cast: result deliberately unused. */
    (void)emit(p_m, p_out, b_estop ? MOTION_OP_EMERGENCY_STOP : MOTION_OP_STOP,
               0U, 0U);
    p_out->set_faults |= bits;
    p_out->log = p_why;
}

/* One leg of the growing left/right line search. */
static void
next_search_step (mission_fsm_t * p_m, mission_out_t * p_out)
{
    /* Casts: constant fits uint8_t; constant fits uint16_t. */
    mission_step_t step = { (uint8_t)MOTION_OP_FORWARD,
                            (uint16_t)p_m->cfg.search_speed,
                            (uint16_t)SEARCH_CREEP_MM };
    uint32_t       kdx  = p_m->search_stage;
    /* Cast: sweep_deg is CAR_SEARCH_SWEEP_DEG (40), positive, fits uint32_t.
     */
    uint32_t deg = kdx * (uint32_t)p_m->cfg.sweep_deg;

    if ((kdx > 0U) && (deg <= SEARCH_MAX_DEG))
    {
        /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds
         * are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
         * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t; deg
         * <= SEARCH_MAX_DEG (180) here, fits uint16_t. */
        step.op = (uint8_t)((1U == (kdx % 2U)) ? MOTION_OP_TURN_LEFT
                                               : MOTION_OP_TURN_RIGHT);
        /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80),
         * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150), never changed,
         * so they fit uint16_t. */
        step.speed = (uint16_t)p_m->cfg.search_speed;
        /* Cast: deg <= SEARCH_MAX_DEG (180) here, fits uint16_t. */
        step.arg = (uint16_t)deg;
        p_m->search_stage++;
    }
    else
    {
        p_m->search_stage = 1U; /* creep, then restart sweeps */
    }
    start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_RECOVER);
}

static void
realign_then_follow (mission_fsm_t * p_m, mission_out_t * p_out)
{
    if (p_m->realign_turn != 0)
    {
        /* Cast: constant fits uint16_t. */
        mission_step_t step = { (uint8_t)((p_m->realign_turn > 0)
                                              ? MOTION_OP_TURN_LEFT
                                              : MOTION_OP_TURN_RIGHT),
                                (uint16_t)p_m->cfg.turn_speed,
                                (uint16_t)DEG_90 };

        p_m->realign_turn     = 0;
        p_m->search_final_leg = false;
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_FOLLOW);
        p_out->log = "line found - realigning";
    }
    else
    {
        enter_follow(p_m, p_out);
    }
}

/* 2026-10-30 car log: at the end of a bypass the car did not turn back
 * onto the line.  "Line found" is only reported after the line has been
 * declared lost (seconds of white), and the car had touched the tape while
 * turning back, so the event never came on the final leg.  The bypass now
 * watches the live line sensors instead: tape on the final leg -> creep the
 * sensor-to-axle distance so the wheels are on the line, turn back parallel
 * and follow; tape already seen during the turn -> the line is under the
 * car, so just turn back parallel and follow.                            */
/* v20.50: creep on until the sensors are off the tape */
#define REJOIN_CROSS_MM (130)

/* v20.71: final spin may go this far past the counted angle looking for tape */
#define REJOIN_SEEK_DEG (50)

static void
rejoin_line (mission_fsm_t * p_m, mission_out_t * p_out, bool b_creep)
{
    mission_step_t steps[3];
    uint32_t       num = 0U;

    p_m->rejoin_cross = 0xFFU;
    p_m->rejoin_seek  = 0xFFU;
    if (b_creep)
    {
        /* Casts: constant fits uint8_t; constant fits uint16_t. */
        steps[num] =
            (mission_step_t){ (uint8_t)MOTION_OP_FORWARD,
                              (uint16_t)p_m->cfg.search_speed,
                              (uint16_t)CAR_REJOIN_CREEP_MM }; /* v20.90: 60 */
        num++;
        /* v20.50 team (17:15 video): at a shallow meeting the sensors were
         * still on the tape when the final turn began, and the turn onto
         * the line never happened.  Keep creeping (up to REJOIN_CROSS_MM)
         * until the sensors are OFF the tape on the far side - then the
         * turn starts on white and stops on the tape, at any angle.  If
         * they never leave it, the car is running along the line: follow. */
        /* 2026-11-11 14:19 team log (left bypass, line reached at 59 deg):
         * the 60 creep ended with the sensors still ON the tape, the left
         * spin swept them back off the NEAR side (white = armed) and away
         * from the line - 108 deg later no tape, recovery.  The trapezium
         * now uses this too: creep on until the sensors are past the tape,
         * so the spin starts on white and sweeps them back onto it.     */
        if (p_m->cfg.byp_fast != 0U)
        {
            /* Cast: num indexes the small steps[] array (at most 6), fits
             * uint8_t. */
            p_m->rejoin_cross = (uint8_t)num;
            /* Casts: constant fits uint8_t; constant fits uint16_t. */
            steps[num] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD,
                                           (uint16_t)p_m->cfg.search_speed,
                                           (uint16_t)REJOIN_CROSS_MM };
            num++;
        }
    }
    /* v20.39: turn the SHORT way to the line's direction - the car can meet
     * the line from either side (e.g. after overshooting it).           */
    if (odo_valid(p_m) && (p_m->cfg.byp_fast != 0U))
    {
        int32_t hh_val = odo_heading_deg(p_m) % 360; /* -180..180 */
        hh_val = (hh_val > 180) ? (hh_val - 360)
                                : ((hh_val < -180) ? (hh_val + 360) : hh_val);
        if (hh_val >= 20)
        {
            p_m->realign_turn = -1;
        }
        else if (hh_val <= -20)
        {
            p_m->realign_turn = 1;
        }
        else
        {
            /* nearly parallel: keep the planned direction */
        }
    }
    /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds are
     * the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
     * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t. */
    steps[num] = (mission_step_t){
        (uint8_t)((p_m->realign_turn >= 0) ? MOTION_OP_TURN_LEFT
                                           : MOTION_OP_TURN_RIGHT),
        (uint16_t)p_m->cfg.turn_speed, rejoin_turn_deg(p_m)
    }; /* v20.38: up to; ends on the tape */
    /* v20.47 team (16:54): meeting the line at a SHALLOW angle (the right
     * side drifts back at 35 deg) the car did not follow it - the sensors
     * were still on the tape when the turn began, so it handed over to the
     * line follower at ~35 deg, which it cannot take.  Now: under 50 deg
     * turn the counted angle (calibrated spin, encoder heading) to line up
     * with the line, THEN follow.  Steeper meetings keep the turn that
     * ends on the tape.                                                 */
    p_m->rejoin_fixed = false;
    /* v20.56 team (19:37): with the trapezium the final turn did not work.
     * The car meets the line at a KNOWN angle (the 45-deg diagonal back),
     * so the last corner is the mirror of the first: creep until the axle
     * is on the tape, then spin back by the encoder heading (to parallel,
     * calibrated spin) and follow - no "stop on the tape" guessing.   */
    if ((CAR_BYPASS_TRAPEZIUM != 0) && b_creep && (p_m->cfg.byp_fast != 0U) &&
        odo_valid(p_m))
    {
        int32_t hh_val = odo_heading_deg(p_m) % 360;
        hh_val = (hh_val > 180) ? (hh_val - 360)
                                : ((hh_val < -180) ? (hh_val + 360) : hh_val);
        /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
        steps[num].op = (uint8_t)((hh_val > 0) ? MOTION_OP_TURN_RIGHT
                                               : MOTION_OP_TURN_LEFT);
        hh_val        = (hh_val < 0) ? -hh_val : hh_val;
        /* v20.70 team 15:52 log: spinning to the ORIGINAL direction left the
         * car beside the tape - the line curves just past the box, so its
         * direction there is not the original one.  Now: spin most of the
         * way by count, then keep spinning slowly and stop the moment a
         * line sensor touches the tape (the axle is on the tape, so the
         * sensors reach it when the car points along it).              */
        /* v20.71 team (16:02): no separate counted part - ONE slow spin,
         * up to the needed angle + REJOIN_SEEK_DEG, ending on the tape. */
        hh_val += REJOIN_SEEK_DEG;
        /* Cast: hh_val is |heading| + 50, clamped to at most 150 here, so it
         * fits uint16_t. */
        steps[num].arg = (uint16_t)((hh_val > 150) ? 150 : hh_val);
        /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80),
         * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150), never changed,
         * so they fit uint16_t. */
        steps[num].speed  = (uint16_t)p_m->cfg.search_speed;
        p_m->rejoin_fixed = true;
        /* Cast: num indexes the small steps[] array (at most 6), fits uint8_t.
         */
        p_m->rejoin_seek = (uint8_t)num;
    }
    /* v20.24: the turn onto the line ends as soon as the line sensors find
     * the tape (after at least BYP_REJOIN_MIN_DEG), not on wheel count -
     * 2026-10-30 21:43 log: the counted "90" came out ~160 deg and the car
     * followed the line the wrong way.                                   */
    p_m->rejoin_active = true;
    p_m->rejoin_hd0    = p_m->byp_hd_mdeg;
    p_m->rejoin_white  = false;
    p_m->escape_leg    = false;
    p_m->return_leg    = false;
    p_m->trap_return   = false;
    num++;
    p_m->realign_turn     = 0;
    p_m->search_final_leg = false;
    p_m->tape_in_turn     = false;
    p_m->byp_phase        = 0U;
    start_seq(p_m, p_out, steps, num, AFTER_SEQ_FOLLOW);
    p_out->log =
        p_m->rejoin_fixed
            ? "line reached - axle onto the tape, then turning parallel to it"
            : (b_creep ? "line reached - crossing it, then turning onto it"
                       : "line crossed while turning - turning back onto it");
}

/* v20.39: 2026-11-04 11:00 runs - the mat has curve tiles beside the line
 * just past the box.  The car met one first (its encoders put it 11 cm
 * PAST the line by then), turned onto it and followed the curve.  So after
 * every fast-bypass rejoin the first VERIFY_MM of following is checked:
 * our line is straight; a curve tile turns the car > VERIFY_TURN_DEG (or
 * ends, line lost).  On a curve: turn to face the line side at 60 deg,
 * drive off the curve (sensors must see white first) and take the next
 * tape - no encoder-position gate, the encoders are what was wrong.     */
#define VERIFY_SETTLE_MM (40)
#define VERIFY_MM        (260)
#define VERIFY_TURN_DEG  (45)
#define VERIFY_MAX_TRIES (2U)
#define ESCAPE_HDG_DEG   (75)
/* v20.44: shallow drift back on the right: up to 2 m */
#define RETURN_RUN_R_MM (2000)
/* v20.72 team 16:02: it was the counted 35-deg turn that was unnecessary, NOT
 * the sweep - sweep back on as a fallback */
#define ACQ_SWEEP_ENABLE (1)
/* v20.69: follow this far for a sensor to touch the tape */
#define ACQ_RUN_MM    (100)
#define ACQ_SWEEP_DEG (35) /* v20.69: sweep each way when it does not */
/* v20.63: trapezium return stops this far past the original line */
#define TRAP_RETURN_PAST_MM (120)

/* 2026-11-11 15:08 team log (v20.93): on the RIGHT bypass the car met the
 * original line while the encoders still put it 240-250 mm out on the
 * bypass side (14:34 run: ~290), then accepted tape 132 mm PAST the line -
 * the C curve on the far side - and followed it.  Its dead reckoning
 * overstates how far out it is (left bypass: ~65 mm, right: ~250 mm).
 * So on the return the window opens early on the bypass side, by side,
 * and stays tight beyond the line.                                     */
#define TRAP_GATE_NEAR_L_MM  (BYP_LINE_GATE_MM)
#define TRAP_GATE_NEAR_R_MM  (320)
#define TRAP_GATE_MIN_RUN_UM (50000U) /* 50 mm of the return diagonal first */
static bool
odo_return_gate (mission_fsm_t const * p_m)
{
    int32_t s_val;

    if (!odo_valid(p_m))
    {
        return true;
    }
    /* Cast: widening, int8_t always fits int32_t. */
    s_val = (int32_t)p_m->byp_dir *
            (p_m->byp_x_um / 1000); /* + = still on the bypass side */
    /* not while still in the spin back / the first 5 cm of the diagonal
     * (byp_odo_um counts both wheels: 2 x the distance) */
    if ((p_m->byp_odo_um - p_m->trap_ret_odo_um) < (2U * TRAP_GATE_MIN_RUN_UM))
    {
        return (s_val <= BYP_LINE_GATE_MM) && (s_val >= -TRAP_RETURN_PAST_MM);
    }
    return ((s_val <= ((p_m->byp_dir > 0) ? TRAP_GATE_NEAR_L_MM
                                          : TRAP_GATE_NEAR_R_MM)) &&
            (s_val >= -TRAP_RETURN_PAST_MM));
}

/* v20.55: return may run this far past the original position */
#define RETURN_PAST_MM (250)
/* v20.54: straight on until the tape - up to 2 m (wider side-steps) */
#define ESCAPE_RUN_MM (2000)

static void
verify_start (mission_fsm_t * p_m)
{
    /* v20.68 team 15:38: with the trapezium the return only accepts tape
     * where the encoders put the ORIGINAL line, so the curve-tile check is
     * not needed - and it was harmful: the original line curves just past
     * the box, the check took that bend for a curve tile and drove off it
     * ("tape ended right after rejoining - not our line").            */
    if ((CAR_BYPASS_TRAPEZIUM == 0) && (p_m->cfg.byp_fast != 0U) &&
        (p_m->verify_tries < VERIFY_MAX_TRIES) && (p_m->verify_dir != 0))
    {
        p_m->verify_active = true;
        p_m->verify_h_set  = false;
        p_m->verify_odo0   = p_m->byp_odo_um;
        p_m->odo_arc       = true; /* following = rolling curves */
    }
    else
    {
        p_m->verify_active = false;
    }
}

/* Turn (calibrated spin) to face the line at ESCAPE_HDG_DEG and drive
 * straight until the line sensors find tape (after seeing white). */
static void
head_for_line (mission_fsm_t * p_m, mission_out_t * p_out, char const * p_why,
               bool b_count_try, int32_t hdg, int32_t run_mm)
{
    mission_step_t st_val[2];
    uint32_t       num = 0U;
    /* Cast: widening, int8_t always fits int32_t. */
    int32_t want  = -(int32_t)p_m->verify_dir * hdg;     /* towards our line */
    int32_t t_val = (want - odo_heading_deg(p_m)) % 360; /* + = left */

    t_val = (t_val > 180) ? (t_val - 360)
                          : ((t_val < -180) ? (t_val + 360) : t_val);
    p_m->verify_active = false;
    if (b_count_try)
    {
        p_m->verify_tries++;
    }
    p_m->nav     = NAV_OBSTACLE_BYPASS;
    p_m->odo_arc = false;
    if ((t_val >= 15) || (t_val <= -15))
    {
        int32_t a_val = (t_val < 0) ? -t_val : t_val;
        /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds
         * are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
         * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t;
         * a_val = |t_val| <= 180 (t_val is normalised to -180..180), fits
         * uint16_t. */
        st_val[num] = (mission_step_t){
            (uint8_t)((t_val > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT),
            (uint16_t)p_m->cfg.turn_speed, (uint16_t)a_val
        };
        num++;
    }
    /* Cast: constant fits uint8_t. */
    st_val[num] =
        (mission_step_t){ (uint8_t)MOTION_OP_FORWARD,
                          (uint16_t)p_m->cfg.search_speed, (uint16_t)run_mm };
    num++;
    p_m->realign_turn = p_m->verify_dir; /* final turn: back along the line */
    p_m->byp_phase    = BYP_FINAL;
    p_m->search_final_leg = true;
    p_m->escape_leg       = true;
    p_m->escape_white     = false;
    p_m->return_leg       = !b_count_try;
    p_m->rejoin_active    = false;
    start_seq(p_m, p_out, st_val, num, AFTER_SEQ_RECOVER);
    p_out->log = p_why;
}

static void
wrong_tape_escape (mission_fsm_t * p_m, mission_out_t * p_out,
                   char const * p_why)
{
    head_for_line(p_m, p_out, p_why, true, ESCAPE_HDG_DEG, ESCAPE_RUN_MM);
}

/* Called every tick while verifying; true if it started an escape. */
static bool
verify_tick (mission_fsm_t * p_m, mission_out_t * p_out)
{
    uint32_t run   = (p_m->byp_odo_um - p_m->verify_odo0) / 2000U; /* mm */
    int32_t  h_val = odo_heading_deg(p_m);

    /* Cast: constant fits uint32_t. */
    if ((!p_m->verify_h_set) && (run >= (uint32_t)VERIFY_SETTLE_MM))
    {
        p_m->verify_h_set = true;
        p_m->verify_h0    = h_val;
    }
    if (p_m->verify_h_set)
    {
        int32_t dh_val = h_val - p_m->verify_h0;
        if ((dh_val >= VERIFY_TURN_DEG) || (dh_val <= -VERIFY_TURN_DEG))
        {
            wrong_tape_escape(p_m, p_out,
                              "this tape curves - not our line (a curve tile) "
                              "- heading for the line");
            return true;
        }
    }
    /* Cast: constant fits uint32_t. */
    if (run >= (uint32_t)VERIFY_MM)
    {
        p_m->verify_active = false;
        p_out->log         = "line confirmed straight - back on our line";
    }
    return false;
}

static void
enter_recovery (mission_fsm_t * p_m, mission_out_t * p_out,
                mission_ctx_t const * p_ctx)
{
    p_m->junction_recovery = false;
    p_m->nav               = NAV_LINE_RECOVERY;
    if (p_ctx->line_visible)
    {
        realign_then_follow(p_m, p_out);
        return;
    }
    p_m->recovery_start_ms = p_ctx->now_ms;
    p_m->search_stage      = 0U;
    next_search_step(p_m, p_out);
    p_out->log = "line recovery";
}

static void
enter_obstacle (mission_fsm_t * p_m, mission_out_t * p_out,
                mission_ctx_t const * p_ctx)
{
    /* Re-detected soon after a scan: count it as a retry. */
    if ((p_ctx->distance_mm - p_m->last_scan_mm) < RESCAN_WINDOW_MM)
    {
        p_m->retries++;
    }
    else
    {
        p_m->retries = 0U;
    }
    p_m->nav       = NAV_OBSTACLE_DETECTED;
    p_m->byp_t0_ms = p_ctx->now_ms; /* v20.30: bypass timer starts here */
    p_m->barcode_reversing = false;
    p_m->junction_recovery = false;
    p_m->dwelling          = false;
    stop_and_wait(p_m, p_out);
    p_out->log = "obstacle - stopping";
}

static void
request_scan (mission_fsm_t * p_m, mission_out_t * p_out,
              mission_ctx_t const * p_ctx)
{
    p_m->nav          = NAV_OBSTACLE_SCANNING;
    p_m->last_scan_mm = p_ctx->distance_mm;
    p_out->scan_req   = true;
    /* Cast: max_retries is CAR_MAX_BYPASS_RETRIES (2), non-negative, fits
     * uint32_t. */
    p_out->scan_retry_allowed = (p_m->retries < (uint32_t)p_m->cfg.max_retries);
    p_out->log                = "scanning obstacle";
}

static void
bypass_move (mission_fsm_t * p_m, mission_out_t * p_out, uint8_t turn1,
             uint16_t mm_val, uint8_t turn2)
{
    mission_step_t steps[3];
    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S
     * (60) and CAR_BYPASS_FAST_MM_S (150), never changed, so they fit
     * uint16_t. */
    uint16_t ts_val = (uint16_t)p_m->cfg.turn_speed;
    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S
     * (60) and CAR_BYPASS_FAST_MM_S (150), never changed, so they fit
     * uint16_t. */
    uint16_t cs_val = (uint16_t)p_m->cfg.search_speed;

    /* Cast: constant fits uint16_t. */
    steps[0] = (mission_step_t){ turn1, ts_val, (uint16_t)DEG_90 };
    /* Cast: constant fits uint8_t. */
    steps[1] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, cs_val, mm_val };
    /* Cast: constant fits uint16_t. */
    steps[2] = (mission_step_t){ turn2, ts_val, (uint16_t)DEG_90 };
    start_seq(p_m, p_out, steps, 3U, AFTER_SEQ_LOOK);
}

/* The car has stopped after a move and looked straight ahead. */
/* v20.17: depth (size along the line) from the side readings taken while
 * passing.  The front comes from the scan (closest distance).  A side echo
 * at along-track a and range d is returned last by the most sideways part
 * of the beam (45 + 15 = 60 deg off straight ahead), so the box's back is
 * a + d * cos 60 = a + d / 2.  Only the part of the side face more than
 * ~0.58 x (lateral gap) ahead of the sensor's starting point is visible at
 * all (sensor cannot turn past 45 deg); a box shorter than that is never
 * seen beside the car and only an upper bound can be given.             */
static void
measure_depth (mission_fsm_t * p_m)
{
    if (p_m->byp_back_mm > p_m->byp_front_mm)
    {
        p_m->byp_depth_mm   = p_m->byp_back_mm - p_m->byp_front_mm;
        p_m->byp_depth_kind = DEPTH_MEASURED;
    }
    else
    {
        int32_t lat =
            p_m->byp_shift_mm - p_m->byp_edge_mm; /* centre line to box side */
        int32_t upper = ((lat * 58) / 100) - p_m->byp_front_mm;

        p_m->byp_depth_mm   = upper;
        p_m->byp_depth_kind = (upper > 0) ? DEPTH_UPPER : DEPTH_UNKNOWN;
    }
    p_m->byp_depth_new = true;
}

/* The car is clear of the box: drive @p extra mm (0 = none), turn to
 * face the line, then stop and look (BYP_LINE).                         */
static void
pass_done (mission_fsm_t * p_m, mission_out_t * p_out, int32_t extra,
           const char * p_why)
{
    mission_step_t steps[2];
    uint32_t       num = 0U;
    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    uint8_t back = (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_RIGHT
                                                : MOTION_OP_TURN_LEFT);

    if (extra > 0)
    {
        /* Cast: constant fits uint8_t. */
        steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD,
                                         (uint16_t)p_m->cfg.search_speed,
                                         (uint16_t)extra };
    }
    /* Face the line: heading -90 (line to the right) after a left bypass,
     * +90 after a right bypass - sized from the measured heading.        */
    /* Cast: constant fits uint16_t. */
    steps[num++] =
        (mission_step_t){ back, (uint16_t)p_m->cfg.turn_speed,
                          odo_turn_to(p_m, (p_m->byp_dir > 0) ? -90 : 90,
                                      (uint16_t)DEG_90) };
    measure_depth(p_m);
    p_m->byp_phase = BYP_LINE;
    p_m->byp_tries = 0U;
    start_seq(p_m, p_out, steps, num, AFTER_SEQ_LOOK);
    p_out->log = p_why;
}

/* v20.15: side reading that can really be the box beside the car: the box
 * is about the side-step away, so at 45 deg d = shift * 1.41 (+5 cm).
 * Further echoes (2026-10-30 log: 73-137 cm after the box) are ignored. */
/* v20.22: angle (deg, 0..45) the car is closing in on the box at, from
 * the side-gap trend: atan(gap lost / distance driven).                 */
static int32_t
pass_drift_deg (mission_fsm_t const * p_m)
{
    int32_t ds_val;
    int32_t dl_val;
    int32_t deg;

    if (!p_m->trend_set)
    {
        return 0;
    }
    ds_val = p_m->trend_now_along - p_m->trend_along;
    dl_val = p_m->trend_lat - p_m->trend_now_lat; /* + = gap shrinking */
    if ((ds_val < 40) || (dl_val <= 0))
    {
        return 0;
    }
    deg =
        (57 * dl_val * ds_val) /
        ((ds_val * ds_val) + ((28 * dl_val * dl_val) / 100)); /* atan approx */
    return (deg > 45) ? 45 : deg;
}

static uint32_t
pass_seen_cm (mission_fsm_t const * p_m)
{
    /* Cast: byp_shift_mm is a positive sideways step (<= a few hundred mm), so
     * the result is positive and fits uint32_t. */
    return (uint32_t)(((p_m->byp_shift_mm * 141) / 1000) + 5);
}

static void
handle_look (mission_fsm_t * p_m, mission_out_t * p_out, uint32_t dist_cm,
             mission_ctx_t const * p_ctx)
{
    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    uint8_t away = (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_LEFT
                                                : MOTION_OP_TURN_RIGHT);
    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    uint8_t back = (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_RIGHT
                                                : MOTION_OP_TURN_LEFT);
    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S
     * (60) and CAR_BYPASS_FAST_MM_S (150), never changed, so they fit
     * uint16_t. */
    uint16_t cs_val = (uint16_t)p_m->cfg.search_speed;

    p_m->waiting_look = false;
    if (BYP_AHEAD == p_m->byp_phase)
    {
        /* Cast: constant fits uint32_t. */
        if ((dist_cm < (uint32_t)BYP_AHEAD_CLEAR_CM) &&
            (p_m->byp_tries < BYP_MAX_SIDE_TRIES))
        {
            p_m->byp_tries++;
            /* Cast: constant fits int32_t. */
            p_m->byp_shift_mm += (int32_t)BYP_SIDE_STEP_MM;
            /* Cast: constant fits uint16_t. */
            bypass_move(p_m, p_out, away, (uint16_t)BYP_SIDE_STEP_MM, back);
            p_out->log = "obstacle still ahead - stepping further out";
        }
        /* Cast: constant 35 fits uint32_t. */
        else if (dist_cm < (uint32_t)BYP_AHEAD_CLEAR_CM)
        {
            /* Cast: constant fits car_fault_t. */
            enter_fault(p_m, p_out, FAULT_NO_BYPASS_ROUTE, false,
                        "no bypass route");
        }
        else
        {
            /* Move 2 (v20.6, real time): point the sensor at the box's side,
             * then drive past it watching the box live; turn back as soon
             * as the car is clear of it, not after a fixed distance.      */
            p_m->byp_phase    = BYP_PASS_AIM;
            p_m->byp_tries    = 0U;
            p_m->waiting_look = true;
            p_out->aim_req    = true;
            /* Cast: the aim angles 45 and 135 fit uint8_t. */
            p_out->aim_deg = (uint8_t)((p_m->byp_dir > 0) ? BYP_SIDE_RIGHT_DEG
                                                          : BYP_SIDE_LEFT_DEG);
            p_out->log =
                "way ahead clear - watching the obstacle while passing";
        }
    }
    else if (BYP_PASS_AIM == p_m->byp_phase)
    {
        /* Casts: constant fits uint8_t; constant fits uint16_t. */
        mission_step_t step  = { (uint8_t)MOTION_OP_FORWARD, cs_val,
                                 (uint16_t)BYPASS_MAX_PASS_MM };
        after_seq_t    after = AFTER_SEQ_PASS_END;

        /* Cast: result deliberately unused. */
        (void)back;
        if (p_m->pass_scans_left > 0U)
        {
            p_m->pass_scans_left--;
            /* Cast: constant fits uint16_t. */
            step.arg =
                (uint16_t)BYP_SCAN_STEP_MM; /* short leg, then scan again */
            after = AFTER_SEQ_PASS_SCAN;
        }
        /* Cast: constant fits uint32_t. */
        if (dist_cm < (uint32_t)BYP_SELF_CM)
        {
            dist_cm = 511U; /* false echo, see above */
        }
        p_m->byp_phase     = BYP_PASS;
        p_m->pass_start_mm = p_ctx->distance_mm;
        p_m->pass_seen     = false;
        p_m->pass_seen_mm  = 0U;
        p_m->pass_min_cm   = 511U;
        p_m->trend_set     = false;
        p_m->close_run     = 0U;
        start_seq(p_m, p_out, &step, 1U, after);
        p_out->log = "passing the obstacle";
    }
    else if (BYP_LINE == p_m->byp_phase)
    {
        if (p_m->tape_in_turn)
        {
            rejoin_line(p_m, p_out, false); /* line under the car */
        }
        /* Cast: dist_cm is an echo distance (<= 511 cm), fits int32_t. */
        else if (((int32_t)dist_cm * 10 <
                  (p_m->byp_shift_mm + BYP_LINE_MARGIN_MM)) &&
                 (p_m->byp_tries < BYP_MAX_PASS_TRIES))
        {
            /* Box still between the car and the line: turn back parallel,
             * drive a bit further, face the line again and look.          */
            p_m->byp_tries++;
            /* Cast: constant fits uint16_t. */
            bypass_move(p_m, p_out, away, (uint16_t)BYP_PASS_STEP_MM, back);
            p_out->log = "obstacle still between car and line - moving further";
        }
        else
        {
            /* Move 3: drive to the line; the live sensors end this leg. */
            /* v20.21: drive the MEASURED distance back to the line (plus a
             * short search margin); the line sensors end it earlier.     */
            int32_t off =
                odo_valid(p_m)
                    ? (((p_m->byp_x_um < 0) ? -p_m->byp_x_um : p_m->byp_x_um) /
                       1000)
                    : p_m->byp_shift_mm;
            /* Casts: constant fits uint8_t; constant fits int32_t. */
            mission_step_t step = { (uint8_t)MOTION_OP_FORWARD, cs_val,
                                    (uint16_t)(off +
                                               (int32_t)BYP_FINAL_EXTRA_MM) };

            p_m->byp_phase        = BYP_FINAL;
            p_m->search_final_leg = true;
            start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_RECOVER);
            p_out->log = "clear - driving back to the line";
        }
    }
    else
    {
        /* not expecting a look */
    }
}

/* ===================================================== v20.30 fast bypass
 * The team's drawing (2026-11-04): leave the line in a smooth curve,
 * pass the obstacle, curve back and pick the line up behind it - no
 * stops.  Timing rubric: A < 3 s, B < 5 s, C < 7 s, D < 10 s from
 * detection to back on the line.
 *
 * Path (line frame, mm, origin = axle where the car stopped, + x = the
 * bypass side's direction is handled by dir):
 *   P0 (0,0) -> P1 (S, y1) out on the diagonal, clear before the box front
 *            -> P2 (S, y2) alongside, until the car body is past the back
 *            -> P3 (0, y3) diagonal back to the line
 *            -> P4 (0, y3 + 400) along the line
 * followed with pure pursuit on the encoder dead reckoning; each tick
 * re-sends a MOTION_OP_STEER (speed, +left differential).  The line
 * follower takes over as soon as the sensors find the tape near P3.   */
#define FAST_LOOK_MM  (120) /* pure-pursuit lookahead            */
#define FAST_FRONT_MM (CAR_SONAR_TO_AXLE_MM + 10) /* axle -> nose  */
#define FAST_REAR_MM  (CAR_CAR_LENGTH_MM - FAST_FRONT_MM)
#define FAST_BUMP_MM  (30) /* side gap lost -> path moves out    */
#define FAST_SIDE_HDG (25)
/* v20.39: any crossing (the spin aligns); 80 let a -81 deg crossing pass unseen
 */
#define FAST_CAPTURE_HDG (100)
/* v20.55: longest box the side look may extend the pass for */
#define FAST_MAX_DEPTH_MM (400)
/* v20.32: box seen this often alongside first */
#define FAST_MIN_SIGHTINGS (3U)
#define FAST_MAX_BUMPS     (3U) /* v20.32: at most +9 cm of live push-out */

static int32_t
isqrt64 (int64_t v_val)
{
    int64_t x_val = (v_val > 0) ? v_val : 0;
    int64_t r_val = 0;
    /* Cast: constant fits int64_t. */
    int64_t b_val = (int64_t)1 << 62;

    while (b_val > x_val)
    {
        b_val >>= 2;
    }
    while (b_val != 0)
    {
        if (x_val >= r_val + b_val)
        {
            x_val -= r_val + b_val;
            r_val = (r_val >> 1) + b_val;
        }
        else
        {
            r_val >>= 1;
        }
        b_val >>= 2;
    }
    /* Cast: the square root of an int64_t value used here (a squared mm
     * distance) is far below INT32_MAX. */
    return (int32_t)r_val;
}

static void
fast_path_set (mission_fsm_t * p_m)
{
    int32_t keep2 = p_m->fp_y[2];
    int32_t keep3 = p_m->fp_y[3];
    int32_t keep4 = p_m->fp_y[4];
    /* Cast: widening, int8_t always fits int32_t. */
    int32_t sx_val = p_m->fast_s_mm * (int32_t)p_m->byp_dir;
    int32_t y1_val =
        p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM - FAST_FRONT_MM - 30;
    /* v20.37: whole car + 4 cm past the ASSUMED back (as the live end-of-box
     * rule) - the side look can no longer shorten the pass, so the default
     * must clear a box as long as CAR_OBSTACLE_MIN_DEPTH_MM by itself.  */
    int32_t y2_val = p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM +
                     p_m->fast_depth_mm + FAST_REAR_MM +
                     300; /* v20.54: +30 cm past the back (was 23) - room for
                             the 80 deg turn back and the final turn */

    y1_val       = (y1_val < 80) ? 80 : y1_val;
    p_m->fp_x[0] = 0;
    p_m->fp_y[0] = 0;
    p_m->fp_x[1] = sx_val;
    p_m->fp_y[1] = y1_val;
    p_m->fp_x[2] = sx_val;
    p_m->fp_y[2] = y2_val;
    /* v20.36: aim PAST the line (by CAR_RETURN_OVERSHOOT_MM) so the car is
     * sure to cross it even if its position estimate is a few cm out -
     * 2026-11-04 10:29 log: it straightened up still left of the line and
     * never found it.  The line sensors end the leg at the tape anyway. */
    /* Cast: widening, int8_t always fits int32_t. */
    p_m->fp_x[3] = -(int32_t)p_m->byp_dir * CAR_RETURN_OVERSHOOT_MM;
    p_m->fp_y[3] = y2_val + ((p_m->fast_s_mm * CAR_RETURN_RUN_PCT) /
                             100); /* v20.33: steeper return */
    p_m->fp_x[4] = p_m->fp_x[3];
    p_m->fp_y[4] = p_m->fp_y[3] + 400;
    if (p_m->fast_live) /* keep the live end-of-box decision */
    {
        p_m->fp_y[2] = keep2;
        p_m->fp_y[3] = keep3;
        p_m->fp_y[4] = keep4;
    }
}

/* v20.55 trapezium, one leg at a time.  Each spin turns to an ABSOLUTE
 * heading (encoder dead reckoning, calibrated spin scales) and each
 * straight is sized from where the encoders say the car now is, so an
 * over- or under-turn in one spin is corrected by the next leg.
 *   0 spin to +dir*A   1 diagonal out to the side offset
 *   2 spin to 0        3 straight to trap_y3 (clear of the box)
 *   4 spin to -dir*A   5 diagonal back to the line (sensors end it)  */
static void
trap_spin_to (mission_fsm_t * p_m, mission_out_t * p_out, int32_t want)
{
    int32_t        t_val = (want - odo_heading_deg(p_m)) % 360;
    mission_step_t step;

    t_val = (t_val > 180) ? (t_val - 360)
                          : ((t_val < -180) ? (t_val + 360) : t_val);
    if ((t_val < 3) && (t_val > -3))
    {
        t_val = (t_val >= 0) ? 3 : -3; /* keep the sequence moving */
    }
    /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds are
     * the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
     * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t; |t_val|
     * <= 180 (normalised above), fits uint16_t. */
    step = (mission_step_t){
        (uint8_t)((t_val > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT),
        (uint16_t)p_m->cfg.turn_speed, (uint16_t)((t_val < 0) ? -t_val : t_val)
    };
    start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_TRAP_BACK);
}

static void
trap_fwd_at (mission_fsm_t * p_m, mission_out_t * p_out, int32_t mm_val,
             int32_t speed)
{
    mission_step_t step;

    mm_val = (mm_val < 30) ? 30 : ((mm_val > 4000) ? 4000 : mm_val);
    /* Cast: constant fits uint8_t. */
    step = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, (uint16_t)speed,
                             (uint16_t)mm_val };
    start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_TRAP_BACK);
}

static void
trap_fwd (mission_fsm_t * p_m, mission_out_t * p_out, int32_t mm_val)
{
    /* Cast: widening, int32_t always fits int32_t. */
    trap_fwd_at(p_m, p_out, mm_val, (int32_t)p_m->cfg.byp_fast_speed);
}

static void
peek_turned (mission_fsm_t * p_m)
{
    /* a peek turn finished: listen (peek_tick counts the pings) */
    p_m->peek_stage = (uint8_t)(p_m->peek_stage + 1U); /* 1 -> 2, 3 -> 4 */
    p_m->peek_n     = 0U;
    p_m->peek_hits  = 0U;
    p_m->peek_armed = false;
    p_m->peek_t0_ms = 0U; /* set on the first tick */
}

static void lbw_next(mission_fsm_t * p_m, mission_out_t * p_out);

static void
trap_next (mission_fsm_t * p_m, mission_out_t * p_out)
{
    if (p_m->lbw_stage != 0U)
    {
        lbw_next(p_m, p_out);
        return;
    }
    if ((1U == p_m->peek_stage) || (3U == p_m->peek_stage))
    {
        peek_turned(p_m);
        return;
    }
    /* Cast: widening, int8_t always fits int32_t. */
    int32_t dir    = (int32_t)p_m->byp_dir;
    int32_t px_val = p_m->byp_x_um / 1000;
    int32_t py_val = p_m->byp_y_um / 1000;
    int32_t h_val  = odo_heading_deg(p_m);
    int32_t sh_val = odo_sin_q15((h_val < 0) ? -h_val : h_val);
    uint8_t stg    = p_m->trap_stage;

    p_m->trap_stage++;
    p_m->odo_arc = false;
    if ((2U == stg) && p_m->probe_on)
    {
        /* the short check leg ended before the probe could decide: treat
         * it as "box ended this way", turn to the full diagonal angle. */
        p_m->probe_on       = false;
        p_m->probe_switched = true;
        p_m->trap_stage     = 1U;
        trap_spin_to(p_m, p_out, dir * CAR_TRAP_OUT_DEG);
        return;
    }
    if (stg != 1U)
    {
        p_m->probe_on = false; /* the probe only runs on the diagonal out */
    }
    switch (stg)
    {
        case 0U:
            /* 20:21: the probe checks at a shallower angle first */
            trap_spin_to(p_m, p_out,
                         dir *
                             (((CAR_PROBE_ENABLE != 0) && !p_m->probe_switched)
                                  ? CAR_PROBE_DEG
                                  : CAR_TRAP_OUT_DEG));
            break;
        case 1U:
        {
            int32_t lat =
                p_m->byp_shift_mm - (px_val * dir); /* still to go sideways */
            /* Cast: widening, int32_t always fits int64_t. */
            int32_t mm_val = (int32_t)(((int64_t)lat * 32768) /
                                       ((sh_val > 3000) ? sh_val : 3000));
            if ((CAR_PROBE_ENABLE != 0) && !p_m->probe_switched)
            {
                /* 2026-11-20: slow, with the sensor square at the box face
                 * (aimed at the start of the bypass) - see probe_tick.   */
                p_m->probe_on         = true;
                p_m->probe_armed      = false;
                p_m->probe_hits       = 0U;
                p_m->probe_judge_n    = 0U;
                p_m->probe_judge_hits = 0U;
                p_m->probe_end_lat    = 0;
                p_m->probe_odo0       = p_m->byp_odo_um;
                {
                    /* only as far as the check needs (+4 cm), never the whole
                     * diagonal */
                    /* Cast: constant fits int64_t. */
                    int32_t cap =
                        (int32_t)(((int64_t)CAR_MM(CAR_PROBE_SWITCH_MM + 40) *
                                   32768) /
                                  ((sh_val > 3000) ? sh_val : 3000));
                    mm_val = (mm_val > cap) ? cap : mm_val;
                }
                /* Cast: constant fits int32_t. */
                trap_fwd_at(p_m, p_out, mm_val, (int32_t)CAR_PROBE_SPEED_MM_S);
                p_out->log = "bypass: diagonal out - probing: does the box "
                             "face go on this way?";
            }
            else
            {
                trap_fwd(p_m, p_out, mm_val);
                p_out->log = "bypass: diagonal out";
            }
            break;
        }
        case 2U:
            /* v20.81 team 18:23: right bypass hit the box although it
             * planned a ~17 cm gap.  The leg alongside is ~1 m; if the
             * spin back to parallel comes out a few degrees towards the
             * box (right and left spins calibrated differently), the car
             * drifts into it (6 deg over 1 m = 10 cm).  Aim the leg
             * CAR_TRAP_ALONG_AWAY_DEG away from the box on both sides:
             * calibration errors then cancel instead of hitting.  The
             * return leg is sized from the encoder position, so the
             * extra offset is driven back automatically.               */
            /* Cast: widening, int8_t always fits int32_t. */
            trap_spin_to(p_m, p_out,
                         (int32_t)p_m->byp_dir *
                             ((p_m->byp_dir > 0) ? CAR_TRAP_ALONG_AWAY_L_DEG
                                                 : CAR_TRAP_ALONG_AWAY_DEG));
            break;
        case 3U:
            /* v21.08: drive alongside with no planned end - the side
             * readings end this leg (trap_y3 is only the safety stop). */
            trap_fwd(p_m, p_out, p_m->trap_y3_mm - py_val);
            p_out->log      = "bypass: alongside the obstacle";
            p_m->side_watch = (CAR_TRAP_SIDE_LOOK != 0);
            if (!p_m->side_keep)
            {
                p_m->side_seen   = false;
                p_m->side_lost_n = 0U;
                p_m->side_min_cm = 0xFFFFU;
            }
            p_m->side_keep   = false;
            p_m->side_none_n = 0U;
            p_m->side_ext    = 0U;
            if (p_m->side_watch)
            {
                /* logic angles: below 90 = LEFT.  Left bypass: box on the
                 * right. */
                p_out->aim_req = true;
                /* Cast: 90 +- 60 is 30..150, fits uint8_t. */
                p_out->aim_deg =
                    (uint8_t)((dir > 0) ? (90 + CAR_TRAP_SIDE_AIM_DEG)
                                        : (90 - CAR_TRAP_SIDE_AIM_L_DEG));
            }
            break;
        case 4U:
            if (p_m->side_watch)
            {
                /* the readings never ended the leg: safety stop reached */
                p_out->log = "bypass: WARNING safety stop alongside - turning "
                             "back without a back end";
            }
            p_m->side_watch = false;
            trap_spin_to(p_m, p_out, -dir * CAR_TRAP_BACK_DEG);
            break;
        case 5U:
        default:
        {
            /* Back to the ORIGINAL line: the same sideways distance, plus a
             * search margin; the line sensors end the leg on the tape.   */
            int32_t lat = px_val * dir;
            /* Cast: widening, int always fits int64_t. */
            int32_t mm_val =
                (int32_t)(((int64_t)((lat > 0) ? lat : 0) * 32768) /
                          ((sh_val > 3000) ? sh_val : 3000)) +
                CAR_TRAP_SEARCH_MM;
            /* Cast: constant fits uint8_t. */
            /* Casts: cfg speeds are the constants CAR_TURN_MM_S (80),
             * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150), never
             * changed, so they fit uint16_t; the distance is clamped to <=
             * 4000 mm (and >= CAR_TRAP_SEARCH_MM), fits uint16_t. */
            mission_step_t step = {
                (uint8_t)MOTION_OP_FORWARD, (uint16_t)p_m->cfg.byp_fast_speed,
                (uint16_t)((mm_val > 4000) ? 4000 : mm_val)
            };
            p_m->realign_turn     = p_m->byp_dir;
            p_m->byp_phase        = BYP_FINAL;
            p_m->search_final_leg = true;
            /* v20.63 team: STRICTLY the original line - tape counts only
             * where the encoders put the car on it (odo_near_line), and if
             * the car gets TRAP_RETURN_PAST_MM past it without tape, it
             * stops, lines up with the original direction and searches
             * there (return_leg) instead of driving on to other tape.    */
            p_m->escape_leg      = false;
            p_m->escape_white    = false;
            p_m->return_leg      = true;
            p_m->trap_return     = true;
            p_m->trap_tape_on    = false;
            p_m->trap_ret_odo_um = p_m->byp_odo_um;
            p_m->rejoin_active   = false;
            start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_RECOVER);
            p_out->look_req = true;
            p_out->log = "bypass: past the obstacle - diagonal back to the "
                         "original line";
            break;
        }
    }
}

/* 21:39 look both ways (CAR_LBW_ENABLE). */
static int32_t
lbw_sensor_lat (mission_fsm_t const * p_m, int32_t dir)
{
    int32_t hd_val = odo_heading_deg(p_m) * dir;
    hd_val         = (hd_val < 0) ? 0 : hd_val;
    /* Cast: constant fits int64_t. */
    return ((p_m->byp_x_um / 1000) * dir) +
           (int32_t)(((int64_t)CAR_MM(CAR_SONAR_TO_AXLE_MM) *
                      odo_sin_q15(hd_val)) /
                     32768);
}

static void
lbw_creep (mission_fsm_t * p_m, mission_out_t * p_out, int32_t limit)
{
    int32_t sh_val = odo_sin_q15(CAR_PROBE_DEG);
    /* Cast: widening, int always fits int64_t. */
    int32_t cap = (int32_t)(((int64_t)(limit + CAR_MM(40)) * 32768) /
                            ((sh_val > 3000) ? sh_val : 3000));

    p_m->lbw_hits  = 0U;
    p_m->lbw_miss  = 0U;
    p_m->lbw_armed = false;
    p_m->lbw_still = false;
    p_m->lbw_last  = -1;
    p_m->lbw_limit = limit;
    p_m->lbw_odo0  = p_m->byp_odo_um;
    /* Cast: constant fits int32_t. */
    trap_fwd_at(p_m, p_out, cap, (int32_t)CAR_PROBE_SPEED_MM_S);
}

static void
lbw_back (mission_fsm_t * p_m, mission_out_t * p_out)
{
    uint32_t back =
        (p_m->byp_odo_um - p_m->lbw_odo0) / 2000U; /* both wheels: /2 */
    /* Casts: constant fits uint8_t; constant fits uint16_t. */
    /* Cast: back is clamped to 20..1500 mm first, so it fits uint16_t. */
    mission_step_t step = {
        (uint8_t)MOTION_OP_REVERSE, (uint16_t)CAR_PROBE_BACK_MM_S,
        (uint16_t)((back < 20U) ? 20U : ((back > 1500U) ? 1500U : back))
    };
    start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_TRAP_BACK);
}

/* chosen: the trapezium on side dir, its first spin from wherever the car is */
static void
lbw_go (mission_fsm_t * p_m, mission_out_t * p_out, int32_t dir, int32_t end)
{
    char const * p_why = p_out->log;

    p_m->lbw_stage = 0U;
    /* Casts: dir is always +1 or -1, fits int8_t. */
    p_m->byp_dir = (int8_t)dir;
    /* Cast: dir is always +1 or -1, fits int8_t. */
    p_m->realign_turn = (int8_t)dir;
    /* Cast: dir is always +1 or -1, fits int8_t. */
    p_m->verify_dir     = (int8_t)dir;
    p_m->probe_switched = true; /* side decided: no more checks */
    if (end >= 0)
    {
        int32_t need =
            end + CAR_MM(((dir > 0) ? CAR_BODY_RIGHT_MM : CAR_BODY_LEFT_MM) +
                         CAR_BYPASS_GAP_MM +
                         ((dir > 0) ? CAR_BYPASS_EXTRA_LEFT_MM
                                    : CAR_BYPASS_EXTRA_RIGHT_MM));
        p_m->byp_shift_mm =
            (need > p_m->byp_shift_mm) ? need : p_m->byp_shift_mm;
        p_m->plan_shift_mm = p_m->byp_shift_mm;
    }
    p_m->trap_stage = 0U;
    trap_next(p_m, p_out); /* stage 0: spin to the diagonal */
    p_out->look_req = true;
    p_out->log      = p_why;
}

/* one side's creep has ended (face ended, limit reached, or leg done).
 * 21:55: generic first side (lbw_first), see CAR_LBW_FIRST_DIR.        */
static void
lbw_side_done (mission_fsm_t * p_m, mission_out_t * p_out)
{
    /* Cast: widening, int8_t always fits int32_t. */
    int32_t first = (int32_t)p_m->lbw_first;

    if (2U == p_m->lbw_stage)
    {
        p_m->lbw_end_l   = (p_m->lbw_hits > 0U) ? p_m->lbw_last : -1;
        p_m->lbw_still_l = p_m->lbw_still;
        if (p_m->lbw_end_l < 0)
        {
            p_out->log = (first > 0) ? "bypass look: no box face on the LEFT - "
                                       "going round the LEFT"
                                     : "bypass look: no box face on the RIGHT "
                                       "- going round the RIGHT";
            lbw_go(p_m, p_out, first, -1);
            return;
        }
        if (!p_m->lbw_still_l && (p_m->lbw_end_l < CAR_MM(CAR_LBW_SHORT_MM)))
        {
            p_out->log = (first > 0) ? "bypass look: box ends within 7 cm on "
                                       "the LEFT - going round the LEFT"
                                     : "bypass look: box ends within 7 cm on "
                                       "the RIGHT - going round the RIGHT";
            lbw_go(p_m, p_out, first, p_m->lbw_end_l);
            return;
        }
        p_m->lbw_stage = 3U;
        lbw_back(p_m, p_out);
        p_out->look_req = true;
        p_out->log = (first > 0)
                         ? "bypass look: box goes on on the LEFT - backing up"
                         : "bypass look: box goes on on the RIGHT - backing up";
        return;
    }
    /* stage 5: the other side, only as far as the first side's end */
    if (!p_m->lbw_still)
    {
        p_out->log = (first > 0) ? "bypass look: box ends sooner on the RIGHT "
                                   "- going round the RIGHT"
                                 : "bypass look: box ends sooner on the LEFT - "
                                   "going round the LEFT";
        lbw_go(p_m, p_out, -first, (p_m->lbw_hits > 0U) ? p_m->lbw_last : -1);
        return;
    }
    p_m->lbw_stage = 6U;
    lbw_back(p_m, p_out);
    p_out->look_req = true;
    p_out->log = (first > 0) ? "bypass look: box goes on as far on the RIGHT - "
                               "backing up, going round the LEFT"
                             : "bypass look: box goes on as far on the LEFT - "
                               "backing up, going round the RIGHT";
}

static void
lbw_next (mission_fsm_t * p_m, mission_out_t * p_out)
{
    /* Cast: widening, int8_t always fits int32_t. */
    int32_t first = (int32_t)p_m->lbw_first;

    switch (p_m->lbw_stage)
    {
        case 1U: /* turned to the first side: creep out */
            p_m->lbw_stage = 2U;
            lbw_creep(p_m, p_out, CAR_MM(CAR_LBW_MAX_MM));
            p_out->log =
                (first > 0)
                    ? "bypass look: creeping LEFT - where does the box end?"
                    : "bypass look: creeping RIGHT - where does the box end?";
            break;
        case 2U:
        case 5U: /* creep leg ran out */
            lbw_side_done(p_m, p_out);
            break;
        case 3U: /* back from the first side */
            if ((CAR_LBW_SKIP_MM > 0) &&
                (p_m->lbw_still_l ||
                 (p_m->lbw_end_l >= CAR_MM(CAR_LBW_SKIP_MM))))
            {
                p_out->log = (first > 0)
                                 ? "bypass look: box goes on past 8 cm on the "
                                   "LEFT - going round the RIGHT"
                                 : "bypass look: box goes on past 8 cm on the "
                                   "RIGHT - going round the LEFT";
                lbw_go(p_m, p_out, -first, -1);
            }
            else
            {
                p_m->lbw_stage = 4U;
                trap_spin_to(p_m, p_out, -first * CAR_PROBE_DEG);
                p_out->aim_req = true;
                /* Cast: first is +1 or -1, so 90 -+ 45 is 45 or 135, fits
                 * uint8_t. */
                p_out->aim_deg = (uint8_t)(90 - (first * CAR_PROBE_DEG));
                p_out->log     = (first > 0) ? "bypass look: now looking RIGHT"
                                             : "bypass look: now looking LEFT";
            }
            break;
        case 4U: /* turned the other way: creep, only as far as the first end */
            p_m->lbw_stage = 5U;
            lbw_creep(p_m, p_out,
                      p_m->lbw_still_l ? CAR_MM(CAR_LBW_MAX_MM)
                                       : p_m->lbw_end_l);
            p_out->log = (first > 0) ? "bypass look: creeping RIGHT - does the "
                                       "box end sooner here?"
                                     : "bypass look: creeping LEFT - does the "
                                       "box end sooner here?";
            break;
        case 6U: /* back from the other side: go the first way */
        default:
            lbw_go(p_m, p_out, first, p_m->lbw_still_l ? -1 : p_m->lbw_end_l);
            break;
    }
}

static bool
lbw_tick (mission_fsm_t * p_m, mission_out_t * p_out,
          mission_ctx_t const * p_ctx)
{
    int32_t  dir;
    int32_t  sl_val;
    uint16_t cm_val;

    if (!((MISSION_OPERATIONAL == p_m->mission) &&
          (NAV_OBSTACLE_BYPASS == p_m->nav) && (BYP_TRAP == p_m->byp_phase) &&
          ((2U == p_m->lbw_stage) || (5U == p_m->lbw_stage)) &&
          p_m->seq_active && (p_ctx->obstacle_seq != p_m->lbw_seq)))
    {
        return (false);
    }
    p_m->lbw_seq = p_ctx->obstacle_seq;
    if (!p_m->lbw_armed)
    {
        p_m->lbw_armed = true; /* skip one: may predate the aim */
        return (false);
    }
    /* Cast: widening, int8_t always fits int32_t. */
    dir    = (2U == p_m->lbw_stage) ? (int32_t)p_m->lbw_first
                                    : -(int32_t)p_m->lbw_first;
    sl_val = lbw_sensor_lat(p_m, dir);
    cm_val = p_ctx->obstacle_now_cm;
    /* Cast: constant fits uint16_t. */
    if ((cm_val > 0U) && (cm_val <= (uint16_t)CAR_PROBE_SEE_CM))
    {
        /* Cast: lbw_hits < 255 here, so lbw_hits + 1 fits uint8_t. */
        p_m->lbw_hits =
            (p_m->lbw_hits < 255U) ? (uint8_t)(p_m->lbw_hits + 1U) : 255U;
        p_m->lbw_last = sl_val;
        p_m->lbw_miss = 0U;
    }
    else
    {
        /* Cast: lbw_miss < 255 here, so lbw_miss + 1 fits uint8_t. */
        p_m->lbw_miss =
            (p_m->lbw_miss < 255U) ? (uint8_t)(p_m->lbw_miss + 1U) : 255U;
    }
    /* Cast: constant fits uint8_t. */
    if ((p_m->lbw_miss < (uint8_t)CAR_LBW_END_MISSES) &&
        (sl_val < p_m->lbw_limit))
    {
        return (false);
    }
    p_m->lbw_still = (sl_val >= p_m->lbw_limit) && (0U == p_m->lbw_miss);
    lbw_side_done(p_m, p_out);
    return (true);
}

/* 20:30 peek (see CAR_PEEK_ENABLE): listen while stopped, then turn to
 * the other side or decide.                                          */
static bool
peek_tick (mission_fsm_t * p_m, mission_out_t * p_out,
           mission_ctx_t const * p_ctx)
{
    bool b_done;

    if (!((MISSION_OPERATIONAL == p_m->mission) &&
          (NAV_OBSTACLE_BYPASS == p_m->nav) && (BYP_TRAP == p_m->byp_phase) &&
          ((2U == p_m->peek_stage) || (4U == p_m->peek_stage)) &&
          !p_m->seq_active))
    {
        return (false);
    }
    if (0U == p_m->peek_t0_ms)
    {
        p_m->peek_t0_ms = p_ctx->now_ms | 1U;
        p_m->peek_seq   = p_ctx->obstacle_seq; /* only pings from now on */
        return (false);
    }
    if (p_ctx->obstacle_seq != p_m->peek_seq)
    {
        p_m->peek_seq = p_ctx->obstacle_seq;
        if (!p_m->peek_armed)
        {
            p_m->peek_armed = true; /* skip one: may be mid-turn */
        }
        else
        {
            uint16_t cm_val = p_ctx->obstacle_now_cm;
            p_m->peek_n++;
            /* Cast: constant fits uint16_t. */
            if ((cm_val > 0U) && (cm_val <= (uint16_t)CAR_PEEK_SEE_CM))
            {
                p_m->peek_hits++;
            }
        }
    }
    /* Cast: constant fits uint8_t. */
    b_done = (p_m->peek_n >= (uint8_t)CAR_PEEK_PINGS) ||
             ((p_ctx->now_ms - p_m->peek_t0_ms) > CAR_PEEK_TIMEOUT_MS);
    if (!b_done)
    {
        return (false);
    }
    if (2U == p_m->peek_stage)
    {
        /* left done: turn right, sensor counter-turned (logic < 90 = left) */
        /* Cast: widening, uint8_t always fits uint32_t. */
        p_m->peek_hit_l =
            (p_m->peek_n > 0U) &&
            ((2U * (uint32_t)p_m->peek_hits) > (uint32_t)p_m->peek_n);
        p_m->peek_stage = 3U;
        trap_spin_to(p_m, p_out, -CAR_PEEK_DEG);
        p_out->aim_req = true;
        /* Cast: constant fits uint8_t. */
        p_out->aim_deg = (uint8_t)(90 - CAR_PEEK_DEG);
        p_out->log =
            p_m->peek_hit_l
                ? "bypass peek: box face heard on the LEFT - now peeking right"
                : "bypass peek: nothing on the LEFT - now peeking right";
        return (true);
    }
    {
        /* Cast: widening, uint8_t always fits uint32_t. */
        bool b_hit_r = (p_m->peek_n > 0U) && ((2U * (uint32_t)p_m->peek_hits) >
                                              (uint32_t)p_m->peek_n);
        int32_t dir;

        p_m->peek_stage = 0U;
        if (p_m->peek_hit_l != b_hit_r)
        {
            /* clear cut: the box is on the side that echoed - go round the
             * other side, no probe (the side look watches it while passing) */
            dir                 = p_m->peek_hit_l ? -1 : 1;
            p_m->probe_switched = true;
            p_out->log = p_m->peek_hit_l ? "bypass peek: box is on the LEFT "
                                           "only - going round the RIGHT"
                                         : "bypass peek: box is on the RIGHT "
                                           "only - going round the LEFT";
        }
        else
        {
            /* Cast: constant fits int32_t. */
            dir        = (int32_t)CAR_BYPASS_FIRST_DIR;
            p_out->log = b_hit_r ? "bypass peek: box heard on both sides - "
                                   "checking the first side as it goes"
                                 : "bypass peek: box heard on neither side - "
                                   "checking the first side as it goes";
        }
        /* Cast: dir is always +1 or -1, fits int8_t. */
        p_m->byp_dir = (int8_t)dir;
        /* Cast: dir is always +1 or -1, fits int8_t. */
        p_m->realign_turn = (int8_t)dir;
        /* Cast: dir is always +1 or -1, fits int8_t. */
        p_m->verify_dir = (int8_t)dir;
        p_m->trap_stage = 0U;
        {
            char const * p_why = p_out->log;
            trap_next(p_m, p_out); /* stage 0: spin to the start angle */
            p_out->log = p_why;
        }
        if ((CAR_PROBE_ENABLE != 0) && !p_m->probe_switched)
        {
            p_out->aim_req = true;
            /* Cast: 90 +- 45 is 45 or 135, fits uint8_t. */
            p_out->aim_deg = (uint8_t)((dir > 0) ? (90 + CAR_PROBE_DEG)
                                                 : (90 - CAR_PROBE_DEG));
        }
        else
        {
            p_out->look_req = true;
        }
    }
    return (true);
}

/* 2026-11-20 side probe (team: option B).  On the diagonal out the sensor
 * looks straight down the ORIGINAL line, square at the box face, so the
 * face echoes while the sensor is still in front of it (a smooth face is
 * a mirror: square-on or nothing).  Once the sensor is CAR_PROBE_SWITCH_MM
 * out to this side, a few pings decide: still echoing = the box goes on
 * this way -> back up and go round the other side; no echo = it ended
 * (the last echo says where) -> carry on, side-step wide enough for it. */
static bool
probe_tick (mission_fsm_t * p_m, mission_out_t * p_out,
            mission_ctx_t const * p_ctx)
{
    int32_t  dir;
    int32_t  hd_val;
    int32_t  sl_val;
    uint16_t cm_val;
    bool     b_hit;

    if (!((MISSION_OPERATIONAL == p_m->mission) &&
          (NAV_OBSTACLE_BYPASS == p_m->nav) && (BYP_TRAP == p_m->byp_phase) &&
          p_m->probe_on && p_m->seq_active && (2U == p_m->trap_stage) &&
          (p_ctx->obstacle_seq != p_m->probe_seq)))
    {
        return (false);
    }
    p_m->probe_seq = p_ctx->obstacle_seq;
    if (!p_m->probe_armed)
    {
        p_m->probe_armed = true; /* skip one: may predate the aim */
        return (false);
    }
    /* Cast: widening, int8_t always fits int32_t. */
    dir    = (int32_t)p_m->byp_dir;
    hd_val = odo_heading_deg(p_m) * dir; /* ~CAR_TRAP_OUT_DEG */
    hd_val = (hd_val < 0) ? 0 : hd_val;
    /* sensor's sideways position (encoder units, + = the bypass side) */
    /* Cast: constant fits int64_t. */
    sl_val = ((p_m->byp_x_um / 1000) * dir) +
             (int32_t)(((int64_t)CAR_MM(CAR_SONAR_TO_AXLE_MM) *
                        odo_sin_q15(hd_val)) /
                       32768);
    cm_val = p_ctx->obstacle_now_cm;
    /* Cast: constant fits uint16_t. */
    b_hit = (cm_val > 0U) && (cm_val <= (uint16_t)CAR_PROBE_SEE_CM);

    if (sl_val < CAR_MM(CAR_PROBE_SWITCH_MM))
    {
        if (b_hit)
        {
            /* Cast: probe_hits < 255 here, so probe_hits + 1 fits uint8_t. */
            p_m->probe_hits    = (p_m->probe_hits < 255U)
                                     ? (uint8_t)(p_m->probe_hits + 1U)
                                     : 255U;
            p_m->probe_end_lat = sl_val;
        }
        return (false);
    }
    p_m->probe_judge_n++;
    if (b_hit)
    {
        p_m->probe_judge_hits++;
        p_m->probe_end_lat = sl_val;
    }
    /* Cast: constant fits uint8_t. */
    if (p_m->probe_judge_n < (uint8_t)CAR_PROBE_JUDGE_PINGS)
    {
        return (false);
    }
    p_m->probe_on = false;
    /* Cast: widening, uint8_t always fits uint32_t. */
    if ((2U * (uint32_t)p_m->probe_judge_hits) > (uint32_t)p_m->probe_judge_n)
    {
        /* still in front of the face: the box goes on this way.  Reverse
         * back down the diagonal, then the trapezium starts again on the
         * other side (stage 0 spins to the new side's absolute heading). */
        uint32_t back =
            (p_m->byp_odo_um - p_m->probe_odo0) / 2000U; /* both wheels: /2 */
        /* Casts: constant fits uint8_t; constant fits uint16_t. */
        /* Cast: back is clamped to 20..1500 mm first, so it fits uint16_t. */
        mission_step_t step = {
            (uint8_t)MOTION_OP_REVERSE, (uint16_t)CAR_PROBE_BACK_MM_S,
            (uint16_t)((back < 20U) ? 20U : ((back > 1500U) ? 1500U : back))
        };

        p_m->probe_switched = true;
        /* Cast: dir is +1 or -1, so -dir fits int8_t. */
        p_m->byp_dir      = (int8_t)(-dir);
        p_m->realign_turn = p_m->byp_dir;
        p_m->verify_dir   = p_m->byp_dir;
        p_m->trap_stage   = 0U;
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_TRAP_BACK);
        p_out->look_req = true; /* sensor back to straight ahead */
        p_out->log = (dir > 0)
                         ? "bypass probe: box face still ahead - it goes on to "
                           "the LEFT; backing up to go round the RIGHT"
                         : "bypass probe: box face still ahead - it goes on to "
                           "the RIGHT; backing up to go round the LEFT";
        return (true);
    }
    {
        /* the face ended on this side: make sure the side-step clears where
         * the last echo was, then turn on to the full diagonal.        */
        if ((p_m->probe_hits + p_m->probe_judge_hits) > 0U)
        {
            int32_t need =
                p_m->probe_end_lat +
                CAR_MM(((dir > 0) ? CAR_BODY_RIGHT_MM : CAR_BODY_LEFT_MM) +
                       CAR_BYPASS_GAP_MM +
                       ((dir > 0) ? CAR_BYPASS_EXTRA_LEFT_MM
                                  : CAR_BYPASS_EXTRA_RIGHT_MM));
            p_m->byp_shift_mm =
                (need > p_m->byp_shift_mm) ? need : p_m->byp_shift_mm;
            p_m->plan_shift_mm = p_m->byp_shift_mm;
        }
        /* decided: turn on to the full diagonal angle, then the normal
         * diagonal out (stage 1, sized from where the car now is). */
        p_m->probe_switched = true;
        p_m->trap_stage     = 1U;
        trap_spin_to(p_m, p_out, dir * CAR_TRAP_OUT_DEG);
        p_out->log = ((p_m->probe_hits + p_m->probe_judge_hits) > 0U)
                         ? "bypass probe: box face ended on this side - "
                           "carrying on this way"
                         : "bypass probe: no box face on this side - carrying "
                           "on this way";
    }
    return (true);
}

static void
fast_plan (mission_fsm_t * p_m, mission_out_t * p_out,
           mission_ctx_t const * p_ctx, int32_t dir, int32_t shift,
           int32_t depth)
{
    p_m->nav       = NAV_OBSTACLE_BYPASS;
    p_m->byp_phase = BYP_FAST;
    /* Cast: dir is always +1 or -1, fits int8_t. */
    p_m->byp_dir = (int8_t)dir;
    /* Cast: dir is always +1 or -1, fits int8_t. */
    p_m->realign_turn    = (int8_t)dir;
    p_m->fast_s_mm       = shift;
    p_m->byp_shift_mm    = shift;
    p_m->fast_depth_mm   = depth;
    p_m->fp_k            = 0U;
    p_m->close_run       = 0U;
    p_m->pass_seen       = false;
    p_m->fast_live       = false;
    p_m->fast_sightings  = 0U;
    p_m->fast_bumps      = 0U;
    p_m->fast_fix_log_mm = 0U;
    /* Cast: dir is always +1 or -1, fits int8_t. */
    p_m->verify_dir    = (int8_t)dir;
    p_m->verify_tries  = 0U;
    p_m->verify_active = false;
    p_m->fast_edge_mm =
        (dir > 0) ? p_ctx->obstacle_est_l_mm : p_ctx->obstacle_est_r_mm;
    p_m->search_final_leg = false;
    p_m->seq_active       = false;
    /* Cast: widening, uint16_t always fits int32_t. */
    p_m->byp_front_mm  = (int32_t)p_ctx->obstacle_closest_cm * 10;
    p_m->plan_shift_mm = shift;
    odo_reset(p_m, p_ctx);
    fast_path_set(p_m);
    p_m->plan_pass_mm = p_m->fp_y[3];
    /* v20.34: start with a CALIBRATED spin of CAR_BYPASS_START_TURN_DEG
     * away (turn test scales), then follow the now much gentler curve.
     * 2026-11-04 10:13 run: the tight rolling swing-out (outer wheel 257,
     * inner 66 mm/s) slipped and the car ended angled into the box.    */
    p_m->odo_arc = false;
    if (CAR_BYPASS_TRAPEZIUM != 0)
    {
        /* v20.55 team (19:29): a TRAPEZIUM - calibrated spin away by
         * CAR_TRAP_ANGLE_DEG, straight diagonal out to the side offset,
         * spin back parallel, straight past the box, spin towards the line
         * and drive the SAME diagonal back to the original line (then the
         * line sensors end it and the car crosses and turns onto the tape).
         * Only spins (turn-test calibrated) and straight runs - no curves,
         * so no curve calibration and no dead-reckoning steering.        */
        p_m->byp_phase   = BYP_TRAP;
        p_m->trap_stage  = 0U;
        p_m->unseen_done = false;
        p_m->spin_chk    = 0U;
        /* 2026-11-11: the box front is a REAL distance - in encoder units */
        /* v21.08: only the SAFETY stop - the side readings decide where
         * the car really turns back.                                    */
        p_m->trap_y3_mm     = CAR_MM(p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM +
                                     CAR_TRAP_SIDE_MAX_RUN_MM);
        p_m->side_keep      = false;
        p_m->plan_pass_mm   = p_m->trap_y3_mm + shift;
        p_m->probe_on       = false;
        p_m->probe_switched = false;
        p_m->probe_odo0     = 0U;
        p_m->peek_stage     = 0U;
        p_m->lbw_stage      = 0U;
        if (CAR_LBW_ENABLE != 0)
        {
            /* 21:39: look both ways first - turn left, sensor up the line */
            p_m->lbw_stage = 1U;
            /* 22:04: 0 = the scan's side (dir) - no fixed side */
            /* Cast: the value is +1 or -1, fits int8_t. */
            p_m->lbw_first = (int8_t)((CAR_LBW_FIRST_DIR == 0)
                                          ? ((dir > 0) ? 1 : -1)
                                          : ((CAR_LBW_FIRST_DIR > 0) ? 1 : -1));
            p_m->lbw_end_l = -1;
            /* Cast: widening, int8_t always fits int32_t. */
            trap_spin_to(p_m, p_out, (int32_t)p_m->lbw_first * CAR_PROBE_DEG);
            p_out->aim_req = true;
            /* Cast: widening, int8_t always fits int32_t. */
            p_out->aim_deg =
                (uint8_t)(90 + ((int32_t)p_m->lbw_first * CAR_PROBE_DEG));
            p_out->log = "bypass: looking both ways - where does the box end "
                         "on each side?";
            return;
        }
        if ((CAR_PEEK_ENABLE != 0) && (CAR_PROBE_ENABLE != 0))
        {
            /* 20:30: peek left first (sensor counter-turned to the right) */
            p_m->peek_stage = 1U;
            trap_spin_to(p_m, p_out, CAR_PEEK_DEG);
            p_out->aim_req = true;
            /* Cast: constant fits uint8_t. */
            p_out->aim_deg = (uint8_t)(90 + CAR_PEEK_DEG);
            p_out->log =
                "bypass: peeking left and right - which side is the box on?";
            return;
        }
        trap_next(p_m, p_out);
        if (CAR_PROBE_ENABLE != 0)
        {
            /* turn the sensor while the car spins, so that on the diagonal
             * it already looks down the original line (square at the box) */
            p_out->aim_req = true;
            /* Cast: 90 +- 45 is 45 or 135, fits uint8_t. */
            p_out->aim_deg = (uint8_t)((dir > 0) ? (90 + CAR_PROBE_DEG)
                                                 : (90 - CAR_PROBE_DEG));
        }
        else
        {
            p_out->look_req = true; /* sensor straight ahead */
        }
        p_out->log =
            (dir > 0) ? "bypass left (trapezium)" : "bypass right (trapezium)";
        return;
    }
    {
        /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds
         * are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
         * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t; the
         * start-turn angles are 45 degrees, fit uint16_t. */
        mission_step_t step = {
            (uint8_t)((dir > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT),
            (uint16_t)p_m->cfg.turn_speed,
            (uint16_t)((dir > 0) ? CAR_BYPASS_START_TURN_DEG
                                 : CAR_BYPASS_START_TURN_R_DEG)
        };
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_FAST_GO);
    }
    p_out->log = (dir > 0) ? "bypass left (continuous curve)"
                           : "bypass right (continuous curve)";
}

static void
fast_tick (mission_fsm_t * p_m, mission_out_t * p_out,
           mission_ctx_t const * p_ctx)
{
    int32_t px_val = p_m->byp_x_um / 1000;
    int32_t py_val = p_m->byp_y_um / 1000;
    int32_t h_val  = p_m->byp_hd_mdeg / 1000;
    int32_t v_val =
        (p_m->fp_k >= 2U)
            ? ((p_m->cfg.byp_fast_speed * CAR_RETURN_SPEED_PCT) / 100)
            : p_m->cfg.byp_fast_speed; /* v20.33: slower, tighter turn back */
    int32_t  tx_val;
    int32_t  ty_val;
    int32_t  look = FAST_LOOK_MM;
    uint32_t kdx;
    uint32_t d_val = p_ctx->obstacle_now_cm;

    /* Side gap watch (sensor points at the obstacle): closing in -> move
     * the alongside part of the path out, live, without stopping.      */
    /* v20.32: only while ALONGSIDE and roughly parallel.  2026-11-04 log:
     * during the swing out the car is turned 45-80 deg and the sensor
     * looks at the box FRONT, read 13-19 cm and pushed the path out 7x. */
    bool b_alongside = (1U == p_m->fp_k) && (h_val > -FAST_SIDE_HDG) &&
                       (h_val < FAST_SIDE_HDG) &&
                       ((py_val + CAR_SONAR_TO_AXLE_MM) >=
                        (p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM));
    /* v20.34: no false-echo floor while moving alongside - 2026-11-04 10:13
     * log read 14 -> 8 -> 5 -> 4 cm as the car drifted into the box and the
     * old < 14 cm filter discarded all of them.                          */
    /* Cast: constant fits uint32_t. */
    if (b_alongside && (d_val >= 2U) && (d_val < (uint32_t)BYP_TOO_CLOSE_CM))
    {
        p_m->close_run++;
        if ((p_m->close_run >= 2U) && (p_m->fast_bumps < FAST_MAX_BUMPS))
        {
            p_m->fast_bumps++;
            p_m->close_run = 0U;
            p_m->fast_s_mm += FAST_BUMP_MM;
            p_m->byp_shift_mm = p_m->fast_s_mm;
            fast_path_set(p_m);
            p_out->log = "bypass: too close - curving further out";
        }
    }
    else
    {
        p_m->close_run = 0U;
    }

    /* v20.30 live depth: while alongside (segment 1) the sensor points at
     * the box.  Once it has seen the box and then loses it for 40 mm, the
     * box's back is at most (sensor position + d/2) - so the alongside
     * leg is cut to just past it (or lengthened if the box is longer).  */
    if (b_alongside)
    {
        int32_t sy_val =
            py_val + CAR_SONAR_TO_AXLE_MM; /* sensor along the line */
        if ((d_val >= 2U) && (d_val < pass_seen_cm(p_m)))
        {
            /* v20.34 position fix: the scan put the box's side at
             * fast_edge_mm; the side sensor's nearest echo comes from the
             * beam edge most nearly square to that side (45 + beam deg off
             * ahead), so the gap is d * sin(45 + beam).  Car centre =
             * edge + gap.  Pull the dead reckoning halfway to it each
             * reading: wheel slip on the curves is invisible to the
             * encoders, this is not.                                     */
            /* Cast: widening, uint32_t always fits int64_t. */
            int32_t gap = (int32_t)(((int64_t)d_val * 10 *
                                     odo_sin_q15(45 + CAR_US_SIDE_BEAM_DEG)) /
                                    32768);
            int32_t xm_val = (p_m->byp_dir > 0) ? (p_m->fast_edge_mm + gap)
                                                : (p_m->fast_edge_mm - gap);
            int32_t err    = xm_val - px_val;

            /* v20.50: only ever move the estimate TOWARDS the box (the car
             * then steers further out) - never away from it.  17:15 video:
             * on the right the car passed touching the box.             */
            /* Cast: widening, int8_t always fits int32_t. */
            if ((err * (int32_t)p_m->byp_dir) < 0)
            {
                p_m->byp_x_um += (err * 1000) / 2;
            }
            /* Casts: alongside the box the car has moved forward, so py_val >
             * 0 and fits uint32_t. */
            if (((err > 30) || (err < -30)) &&
                ((uint32_t)py_val >= (p_m->fast_fix_log_mm + 60U)))
            {
                /* Cast: py_val > 0 here (alongside the box), fits uint32_t. */
                p_m->fast_fix_log_mm = (uint32_t)py_val;
                p_out->log = "bypass: side sensor corrects the position "
                             "(wheels slipped)";
            }
            p_m->fast_sightings++;
            p_m->pass_seen = (p_m->fast_sightings >= FAST_MIN_SIGHTINGS);
            /* Cast: py_val > 0 here (alongside the box), fits uint32_t. */
            p_m->pass_seen_mm = (uint32_t)py_val;
            p_m->byp_back_mm  = sy_val + ((int32_t)d_val * 5); /* a + d/2 */
        }
        /* Cast: pass_seen_mm is a along-track distance of a few metres at
         * most, fits int32_t. */
        else if (p_m->pass_seen &&
                 ((py_val - (int32_t)p_m->pass_seen_mm) >= 40))
        {
            /* never curve back before the box front + 15 cm + half the car */
            int32_t y2_val = p_m->byp_back_mm + FAST_REAR_MM +
                             300; /* whole car + 30 cm past the back (v20.54) */
            int32_t y2min  = p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM + 150 +
                             (FAST_REAR_MM / 2);

            y2_val = (y2_val < y2min) ? y2min : y2_val;
            /* v20.55 team (19:26): on the RIGHT the car never turned back.
             * With the extra right clearance the side look accepts echoes
             * out to ~90 cm, so anything else on that side kept "seeing the
             * box" and pushed the turn-back further and further.  The box
             * is at most FAST_MAX_DEPTH_MM long: never extend beyond that. */
            {
                int32_t y2max = p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM +
                                FAST_MAX_DEPTH_MM + FAST_REAR_MM + 300;
                y2_val        = (y2_val > y2max) ? y2max : y2_val;
            }
            /* v20.37: the side look may only LENGTHEN the pass, never cut it
             * short.  2026-11-04 10:43 run + video: at 45 deg to a smooth
             * plastic box most pings glance off (side read 116-128 cm), so
             * the box was "lost" 6 cm after its front, the car curved back
             * at front + 19 cm, scraped along the box (which turned it ~90
             * deg unseen by the encoders) and met the line at the box's back
             * corner - no room for the final turn.  Default stays the
             * assumed 30 cm depth (CAR_OBSTACLE_MIN_DEPTH_MM).            */
            if (y2_val > p_m->fp_y[2])
            {
                int32_t dy_val = y2_val - p_m->fp_y[2];
                p_m->fp_y[2]   = y2_val;
                p_m->fp_y[3] += dy_val;
                p_m->fp_y[4] += dy_val;
                p_out->log = "bypass: end of the obstacle seen - curving back";
            }
            p_m->pass_seen = false; /* decided once per sighting */
            p_m->fast_live = true;
        }
        else
        {
            /* Nothing else to do. */
        }
    }

    /* Line found on the way back: hand over to the line follower. */
    /* v20.33: hand over only when roughly along the line (within
     * FAST_CAPTURE_HDG); a steeper crossing keeps curving onto it first. */
    if ((p_m->fp_k >= 2U) && p_ctx->line_tape && odo_near_line(p_m) &&
        (py_val > p_m->fp_y[2]) && (h_val > -FAST_CAPTURE_HDG) &&
        (h_val < FAST_CAPTURE_HDG))
    {
        uint32_t t_val = p_ctx->now_ms - p_m->byp_t0_ms;

        p_m->byp_time_ms  = t_val;
        p_m->byp_time_new = true;
        /* v20.35: the car meets the line at ~60 deg - the line follower
         * alone did not turn onto it (2026-11-04 10:24 log).  Creep the
         * wheels onto the line, then a calibrated spin that stops at the
         * first tape the sensors find (as the step-by-step bypass).      */
        p_m->odo_arc = false;
        rejoin_line(p_m, p_out, true);
        p_out->look_req = true; /* sensor back to straight ahead */
        p_out->log      = "line found behind the obstacle - turning onto it";
        return;
    }

    /* Safety: path run out without finding the line -> search for it. */
    /* v20.39: end BEFORE the lookahead runs off the path end - past that the
     * target is beside/behind the car and it circled (simulated with the
     * curve calibration 20 % off).                                      */
    if (py_val > (p_m->fp_y[4] - FAST_LOOK_MM))
    {
        /* v20.40: the car has turned LESS than planned and is still on the
         * bypass side - head for the line at 75 deg and take the first
         * tape (same as leaving a curve tile).                          */
        /* Cast: result deliberately unused. */
        (void)p_ctx;
        p_out->look_req = true;
        wrong_tape_escape(
            p_m, p_out,
            "bypass: path ended without the line - heading straight for it");
        return;
    }

    /* Advance past finished segments (projection beyond the segment end). */
    for (kdx = p_m->fp_k; kdx < 3U; kdx++)
    {
        int64_t ex_val = p_m->fp_x[kdx + 1U] - p_m->fp_x[kdx];
        int64_t ey_val = p_m->fp_y[kdx + 1U] - p_m->fp_y[kdx];
        /* Cast: widening, int32_t always fits int64_t. */
        int64_t dot = ((int64_t)(px_val - p_m->fp_x[kdx]) * ex_val) +
                      ((int64_t)(py_val - p_m->fp_y[kdx]) * ey_val);

        if (dot < (ex_val * ex_val) + (ey_val * ey_val))
        {
            break;
        }
    }
    /* Cast: kdx <= 3, fits uint8_t. */
    p_m->fp_k = (uint8_t)kdx;
    /* v20.41 team (11:24): the curve back did not turn far enough to reach
     * the line.  Past the box (end of the alongside leg) the return is now
     * a CALIBRATED spin to face the line at ESCAPE_HDG_DEG, then straight
     * on until the line sensors are on the tape - however far that is (up
     * to ESCAPE_RUN_MM) - then the usual turn onto it.  Spins use the
     * measured turn-test scales; the curve calibration no longer decides
     * where the car meets the line.                                     */
    if (kdx >= 2U)
    {
        p_m->odo_arc    = false;
        p_out->look_req = true;
        if (p_m->byp_dir > 0)
        {
            head_for_line(p_m, p_out,
                          "bypass: past the obstacle - turning to face the "
                          "line, straight on until it is under the car",
                          false, CAR_RETURN_HDG_L_DEG, ESCAPE_RUN_MM);
        }
        else
        {
            /* v20.44 team: right side - drift back gently, keep going until the
             * line */
            head_for_line(p_m, p_out,
                          "bypass: past the obstacle - turning to face the "
                          "line, straight on until it is under the car",
                          false, CAR_RETURN_HDG_R_DEG,
                          ESCAPE_RUN_MM); /* v20.51: as the left */
        }
        return;
    }

    /* Lookahead point: project onto segment k, walk FAST_LOOK_MM along. */
    {
        int64_t ex_val = p_m->fp_x[kdx + 1U] - p_m->fp_x[kdx];
        int64_t ey_val = p_m->fp_y[kdx + 1U] - p_m->fp_y[kdx];
        int64_t l2_val = (ex_val * ex_val) + (ey_val * ey_val);
        int32_t len    = isqrt64(l2_val);
        /* Cast: widening, int32_t always fits int64_t. */
        int64_t dot = ((int64_t)(px_val - p_m->fp_x[kdx]) * ex_val) +
                      ((int64_t)(py_val - p_m->fp_y[kdx]) * ey_val);
        /* Cast: dot / len is a projected length in mm along a bypass segment
         * (metres at most), fits int32_t. */
        int32_t at_val = (l2_val > 0) ? (int32_t)(dot / ((len > 0) ? len : 1))
                                      : 0; /* mm along */

        at_val = (at_val < 0) ? 0 : at_val;
        while ((at_val + look) > len)
        {
            look -= (len - at_val);
            if (kdx >= 3U)
            {
                look   = 0;
                at_val = len;
                break;
            }
            kdx++;
            ex_val = p_m->fp_x[kdx + 1U] - p_m->fp_x[kdx];
            ey_val = p_m->fp_y[kdx + 1U] - p_m->fp_y[kdx];
            len    = isqrt64((ex_val * ex_val) + (ey_val * ey_val));
            at_val = 0;
        }
        /* Cast: widening, int32_t always fits int64_t. */
        tx_val =
            p_m->fp_x[kdx] + (int32_t)(((int64_t)(at_val + look) * ex_val) /
                                       ((len > 0) ? len : 1));
        /* Cast: widening, int32_t always fits int64_t. */
        ty_val =
            p_m->fp_y[kdx] + (int32_t)(((int64_t)(at_val + look) * ey_val) /
                                       ((len > 0) ? len : 1));
    }

    /* Pure pursuit: curvature 2*lat/L^2, differential = v * lat * track / L^2.
     */
    {
        int32_t sh_val = odo_sin_q15(h_val);
        int32_t ch_val = odo_sin_q15(90 - h_val);
        int32_t dx_val = tx_val - px_val;
        int32_t dy_val = ty_val - py_val;
        /* Cast: widening, int32_t always fits int64_t. */
        int32_t fwd = (int32_t)((((int64_t)dx_val * sh_val) +
                                 ((int64_t)dy_val * ch_val)) /
                                32768);
        /* Cast: widening, int32_t always fits int64_t. */
        int32_t lat = (int32_t)((((int64_t)dx_val * ch_val) -
                                 ((int64_t)dy_val * sh_val)) /
                                32768);
        /* Cast: widening, int32_t always fits int64_t. */
        int64_t l2_val = ((int64_t)fwd * fwd) + ((int64_t)lat * lat);
        int32_t st_val;

        /* ratio r = steer / speed (Q10); |r| <= 1 keeps the inner wheel >= 0.
         */
        int32_t r_val;
        int32_t vr_val;

        if ((fwd <= 0) || (l2_val < 1))
        {
            r_val = (lat >= 0)
                        ? 1024
                        : -1024; /* target beside/behind: tightest curve */
        }
        else
        {
            /* v20.39: effective track on curves (CAR_ARC_TRACK_SCALE_PCT) -
             * the car turns less than the wheel geometry says, so command
             * the wheel difference that really gives the wanted curve.   */
            /* Cast: widening, int32_t always fits int64_t. */
            int64_t rr_val =
                ((int64_t)lat *
                 ((CAR_TRACK_MM * CAR_ARC_TRACK_SCALE_PCT) / 100) * 1024) /
                l2_val;
            /* Cast: clamped to -1024..1024 first, so it fits int32_t. */
            r_val = (int32_t)((rr_val > 1024)
                                  ? 1024
                                  : ((rr_val < -1024) ? -1024 : rr_val));
        }
        /* Slow down only where the curve is tight: outer wheel = v (1 + |r|)
         * must stay <= CAR_WHEEL_MAX_MM_S, the curve itself is kept.     */
        /* Cast: constant fits int64_t. */
        vr_val = (int32_t)(((int64_t)CAR_WHEEL_MAX_MM_S * 1024) /
                           (1024 + ((r_val < 0) ? -r_val : r_val)));
        v_val  = (v_val > vr_val) ? vr_val : v_val;
        /* Cast: widening, int32_t always fits int64_t. */
        st_val = (int32_t)(((int64_t)v_val * r_val) / 1024);
        /* Casts: result deliberately unused; constant fits int32_t. */
        (void)emit(p_m, p_out, MOTION_OP_STEER, (uint32_t)v_val,
                   (uint32_t)((int32_t)MOTION_STEER_BIAS + st_val));
    }
}

/* v20.26: a full scan taken during the bypass (after a side-step, or
 * stopped beside the obstacle early in the pass).  The scan is relative
 * to where the car is NOW: "continue" = nothing in its path.            */
static void
handle_byp_scan (mission_fsm_t * p_m, mission_out_t * p_out,
                 avoidance_req_msg_t const * p_a, mission_ctx_t const * p_ctx)
{
    /* Cast: 3-bit field; only avoid_action_t values are ever stored in it. */
    avoid_action_t act = (avoid_action_t)p_a->action;
    avoid_action_t ours =
        (p_m->byp_dir > 0) ? AVOID_BYPASS_LEFT : AVOID_BYPASS_RIGHT;
    int32_t shift = (p_ctx->bypass_shift_mm < 0) ? -p_ctx->bypass_shift_mm
                                                 : p_ctx->bypass_shift_mm;
    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    uint8_t away = (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_LEFT
                                                : MOTION_OP_TURN_RIGHT);
    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    uint8_t back    = (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_RIGHT
                                                   : MOTION_OP_TURN_LEFT);
    bool    b_clear = (AVOID_CONTINUE == act) ||
                      ((act == ours) && (shift <= BYP_SCAN_TOL_MM));

    p_m->waiting_scan = false;
    if (b_clear)
    {
        if (BYP_AHEAD == p_m->byp_phase)
        {
            p_m->pass_scans_left = p_m->cfg.byp_scans;
        }
        p_m->byp_phase    = BYP_PASS_AIM;
        p_m->byp_tries    = 0U;
        p_m->waiting_look = true;
        p_out->aim_req    = true;
        /* Cast: the aim angles 45 and 135 fit uint8_t. */
        p_out->aim_deg = (uint8_t)((p_m->byp_dir > 0) ? BYP_SIDE_RIGHT_DEG
                                                      : BYP_SIDE_LEFT_DEG);
        p_out->log = "scan: path clear - watching the obstacle while passing";
    }
    else if (p_m->byp_tries < BYP_MAX_SIDE_TRIES)
    {
        /* Cast: constant fits int32_t. */
        int32_t step = (act == ours) ? shift : (int32_t)BYP_SIDE_STEP_MM;

        step = (step < 30) ? 30 : ((step > 150) ? 150 : step);
        p_m->byp_tries++;
        p_m->byp_phase = BYP_AHEAD;
        p_m->byp_shift_mm += step;
        /* Cast: step is clamped to 30..150 above, so it fits uint16_t. */
        bypass_move(p_m, p_out, away, (uint16_t)step, back);
        p_out->log =
            "scan: obstacle still in the car's path - stepping further out";
    }
    else
    {
        /* Cast: constant fits car_fault_t. */
        enter_fault(p_m, p_out, FAULT_NO_BYPASS_ROUTE, false,
                    "no bypass route");
    }
}

static void
plan_bypass (mission_fsm_t * p_m, mission_out_t * p_out,
             avoidance_req_msg_t const * p_a, mission_ctx_t const * p_ctx)
{
    /* Cast: 3-bit field; only avoid_action_t values are ever stored in it. */
    avoid_action_t act = (avoid_action_t)p_a->action;
    mission_ctx_t  unseen;

    p_m->nav = NAV_BYPASS_PLANNING;

    /* 2026-11-20 19:37 test: the car stopped for a box off to one side, the
     * scan heard nothing (no square-on echo) and it drove on into it.
     * Something DID stop it: bypass, and let the side probe pick the way. */
    if ((CAR_BYPASS_WHEN_UNSEEN != 0) && (CAR_PROBE_ENABLE != 0) &&
        (p_m->cfg.byp_fast != 0U) && (AVOID_CONTINUE == act) &&
        (0U == p_ctx->obstacle_closest_cm))
    {
        unseen = *p_ctx;
        /* Cast: constant fits uint16_t. */
        unseen.obstacle_closest_cm = (uint16_t)CAR_OBSTACLE_STOP_CM;
        /* Cast: constant fits int16_t. */
        unseen.bypass_shift_mm   = (int16_t)CAR_BYPASS_UNSEEN_SHIFT_MM;
        unseen.obstacle_width_cm = 0U;
        p_ctx                    = &unseen;
        act = (CAR_BYPASS_UNSEEN_DIR > 0) ? AVOID_BYPASS_LEFT
                                          : AVOID_BYPASS_RIGHT;
    }
    /* 2026-11-20 20:04 team: with the probe on, always check the same side
     * first (CAR_BYPASS_FIRST_DIR); the probe switches if the box goes on
     * that way.  The scan's side pick is not used.                       */
    if ((CAR_BYPASS_USE_SCAN_SIDE == 0) && (CAR_PROBE_ENABLE != 0) &&
        (p_m->cfg.byp_fast != 0U) && (CAR_BYPASS_TRAPEZIUM != 0) &&
        ((AVOID_BYPASS_LEFT == act) || (AVOID_BYPASS_RIGHT == act)))
    {
        /* 20:08 team: "go right if it detects right clear".  Only a
         * clear-cut scan counts: NO echo on one side of the centre line
         * (edges +/- CAR_BYPASS_HINT_MM).  Then check that side first;
         * otherwise CAR_BYPASS_FIRST_DIR.  The probe still checks it.   */
        bool b_seen = (p_ctx->obstacle_closest_cm > 0U) && (p_ctx != &unseen);
        /* Casts: widening, int16_t always fits int32_t; constant fits int32_t.
         */
        bool b_r_clear = b_seen && ((int32_t)p_ctx->obstacle_est_r_mm >=
                                    (int32_t)CAR_BYPASS_HINT_MM);
        /* Casts: widening, int16_t always fits int32_t; constant fits int32_t.
         */
        bool b_l_clear = b_seen && ((int32_t)p_ctx->obstacle_est_l_mm <=
                                    -(int32_t)CAR_BYPASS_HINT_MM);

        if (b_r_clear && !b_l_clear)
        {
            act = AVOID_BYPASS_RIGHT;
        }
        else if (b_l_clear && !b_r_clear)
        {
            act = AVOID_BYPASS_LEFT;
        }
        else
        {
            act = (CAR_BYPASS_FIRST_DIR > 0) ? AVOID_BYPASS_LEFT
                                             : AVOID_BYPASS_RIGHT;
        }
    }

    if (AVOID_CONTINUE == act)
    {
        enter_follow(p_m, p_out);
        p_out->log = "obstacle not in path - continue";
    }
    else if ((AVOID_BYPASS_LEFT == act) || (AVOID_BYPASS_RIGHT == act))
    {
        int32_t s_val = (AVOID_BYPASS_LEFT == act) ? 1 : -1;
        int32_t shift = (p_ctx->bypass_shift_mm < 0) ? -p_ctx->bypass_shift_mm
                                                     : p_ctx->bypass_shift_mm;
        /* Cast: widening, uint8_t always fits int32_t. */
        int32_t depth = (int32_t)p_ctx->obstacle_width_cm * 10;
        int32_t edge =
            shift - ((CAR_CAR_WIDTH_MM / 2) +
                     CAR_BYPASS_MARGIN_MM); /* box edge on this side */
        int32_t pass;
        /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
        uint8_t away =
            (uint8_t)((s_val > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT);
        /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
        uint8_t back =
            (uint8_t)((s_val > 0) ? MOTION_OP_TURN_RIGHT : MOTION_OP_TURN_LEFT);
        mission_step_t steps[6];
        /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80),
         * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150), never changed,
         * so they fit uint16_t. */
        uint16_t ts_val = (uint16_t)p_m->cfg.turn_speed;
        /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80),
         * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150), never changed,
         * so they fit uint16_t. */
        uint16_t cs_val = (uint16_t)p_m->cfg.search_speed;

        shift =
            (shift < BYPASS_MIN_SHIFT_MM)
                ? BYPASS_MIN_SHIFT_MM
                : ((shift > BYPASS_MAX_SHIFT_MM) ? BYPASS_MAX_SHIFT_MM : shift);
        depth = (depth < BYPASS_MIN_DEPTH_MM) ? BYPASS_MIN_DEPTH_MM : depth;
        /* Cast: widening, uint16_t always fits int32_t. */
        pass = ((int32_t)p_ctx->obstacle_closest_cm * 10) + depth +
               BYPASS_CAR_LEN_MM;
        pass = (pass > BYPASS_MAX_PASS_MM) ? BYPASS_MAX_PASS_MM : pass;

        if (p_m->cfg.byp_fast != 0U)
        {
            int32_t dp_val =
                ((depth < CAR_OBSTACLE_MIN_DEPTH_MM) ? CAR_OBSTACLE_MIN_DEPTH_MM
                                                     : depth);
            /* 2026-11-11 15:29 team: "it works if it goes the right way, but
             * if it doesn't it will hit".  The shift is sized in REAL mm
             * (ultrasonic edge + measured body side + margin) but the
             * trapezium drives it in encoder units (1400 counts/rev, ~0.56
             * real mm each) - so the car only stepped out ~56 % of the
             * planned distance.  A small box edge left enough slack; the
             * longer (wrong) side did not.  Convert to encoder units.     */
            /* real gap beyond the (already +3 cm padded) box edge: GAP, not
             * the full planning MARGIN (that was sized for the 0.56 drive) */
            shift = CAR_MM(shift - (CAR_BYPASS_MARGIN_MM - CAR_BYPASS_GAP_MM));
            /* v20.42: per-side extra clearance (sensor mount not straight) */
            shift += CAR_MM(
                (s_val > 0)
                    ? CAR_BYPASS_EXTRA_LEFT_MM
                    : CAR_BYPASS_EXTRA_RIGHT_MM); /* 2026-11-18: real mm */
            /* v20.52: the side of the body that faces the box, if wider than
             * half */
            {
                /* v20.79 team 17:49: the right bypass must leave the SAME
                 * gap as the (flawless) left one.  Left bypass: the car's
                 * narrow right side (70 mm) faces the box; right bypass:
                 * its wide left side (100 mm).  Add the full difference,
                 * not just the excess over half the width (was +15 mm,
                 * leaving the right gap 15 mm smaller than the left).   */
                /* v20.83: the obstacle logic now sizes each side's shift
                 * with the real body side (from the sensor pivot), so no
                 * extra correction here (it would count it twice).     */
                int32_t extra = 0;
                shift += extra;
            }
            /* Cast: result deliberately unused. */
            (void)pass;
            /* Cast: result deliberately unused. */
            (void)away;
            /* Cast: result deliberately unused. */
            (void)back;
            /* Cast: result deliberately unused. */
            (void)steps;
            /* Cast: result deliberately unused. */
            (void)ts_val;
            /* Cast: result deliberately unused. */
            (void)cs_val;
            /* Cast: result deliberately unused. */
            (void)edge;
            p_m->byp_depth_kind = DEPTH_NONE;
            fast_plan(p_m, p_out, p_ctx, s_val, shift, dp_val);
            return;
        }

        /* Move 1: side-step and turn parallel, then STOP and look ahead. */
        /* Cast: constant fits uint16_t. */
        steps[0] = (mission_step_t){ away, ts_val, (uint16_t)DEG_90 };
        /* Cast: constant fits uint8_t. */
        steps[1] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, cs_val,
                                     (uint16_t)shift };
        /* Cast: constant fits uint16_t. */
        steps[2] = (mission_step_t){ back, ts_val, (uint16_t)DEG_90 };
        /* Cast: s_val is +1 or -1, fits int8_t. */
        p_m->realign_turn     = (int8_t)s_val;
        p_m->search_final_leg = false;
        p_m->tape_in_turn     = false;
        p_m->plan_shift_mm    = shift;
        /* v20.15: along-track distance the SENSOR must cover before the car
         * may pivot back: to the box's front, through its depth (scan width
         * as the estimate, at least 10 cm), then BYP_TURN_CLEAR_MM.  The
         * side-step pivots leave the sensor where it was along the line.  */
        /* Casts: widening, uint16_t always fits int32_t; constant fits int32_t.
         */
        p_m->byp_need_mm =
            ((int32_t)p_ctx->obstacle_closest_cm * 10) +
            ((depth < CAR_OBSTACLE_MIN_DEPTH_MM) ? CAR_OBSTACLE_MIN_DEPTH_MM
                                                 : depth) +
            (int32_t)
                BYP_TURN_CLEAR_MM; /* v20.28: assumed depth when not measured */
        p_m->byp_along_mm = 0;
        p_m->plan_pass_mm = p_m->byp_need_mm;
        /* Cast: widening, uint16_t always fits int32_t. */
        p_m->byp_front_mm    = (int32_t)p_ctx->obstacle_closest_cm * 10;
        p_m->byp_back_mm     = 0;
        p_m->byp_edge_mm     = (edge < 0) ? 0 : edge;
        p_m->byp_depth_kind  = DEPTH_NONE;
        p_m->pass_scans_left = 0U;
        p_m->waiting_scan    = false;
        odo_reset(p_m, p_ctx);
        /* Cast: result deliberately unused. */
        (void)pass;
        p_m->byp_phase = BYP_AHEAD;
        /* Cast: s_val is +1 or -1, fits int8_t. */
        p_m->byp_dir         = (int8_t)s_val;
        p_m->byp_tries       = 0U;
        p_m->byp_close_tries = 0U;
        p_m->byp_shift_mm    = shift;
        p_m->nav             = NAV_OBSTACLE_BYPASS;
        start_seq(p_m, p_out, steps, 3U, AFTER_SEQ_LOOK);
        p_out->log = (s_val > 0) ? "bypass left" : "bypass right";
    }
    else if (AVOID_SQUARE_UP == act)
    {
        /* v20.85: the car stopped at an angle to the box - turn to face it
         * squarely (the box sits square on the line, so the car then also
         * lines up with the line) and scan again.                      */
        /* v20.87 team 09:31: estimates run high (hard faces echo past their
         * edges) - the 09:31 run squared up -31 then +14 then decided on a
         * near-centred box.  Turn only CAR_SCAN_SQUARE_GAIN_PCT of it.   */
        int32_t y_val =
            (p_ctx->obstacle_yaw_deg * CAR_SCAN_SQUARE_GAIN_PCT) / 100;
        /* Casts: the MOTION_OP_* constants are 0..7, fit uint8_t; cfg speeds
         * are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S (60) and
         * CAR_BYPASS_FAST_MM_S (150), never changed, so they fit uint16_t;
         * |y_val| is a fraction of the scan's face yaw (|yaw| <= 128 deg),
         * fits uint16_t. */
        mission_step_t step = { (uint8_t)((y_val > 0) ? MOTION_OP_TURN_LEFT
                                                      : MOTION_OP_TURN_RIGHT),
                                (uint16_t)p_m->cfg.turn_speed,
                                (uint16_t)((y_val < 0) ? -y_val : y_val) };

        p_m->retries++;
        p_m->nav = NAV_OBSTACLE_DETECTED;
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_SCAN);
        p_out->log = (y_val > 0)
                         ? "car is at an angle to the box - turning left "
                           "to face it, then rescanning"
                         : "car is at an angle to the box - turning right "
                           "to face it, then rescanning";
    }
    else if (AVOID_REVERSE_RETRY == act)
    {
        /* Casts: constant fits uint8_t; constant fits uint16_t. */
        mission_step_t step = { (uint8_t)MOTION_OP_REVERSE,
                                (uint16_t)p_m->cfg.search_speed,
                                (uint16_t)REVERSE_RETRY_MM };

        p_m->retries++;
        p_m->nav = NAV_OBSTACLE_DETECTED;
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_SCAN);
        p_out->log = "no gap - reverse and rescan";
    }
    else
    {
        /* Cast: constant fits car_fault_t. */
        enter_fault(p_m, p_out, FAULT_NO_BYPASS_ROUTE, false,
                    "no bypass route");
    }
}

/* Stop at the junction, wait, line the axle up with it, then turn.
 * @p since_mm is how far the car has already gone past the junction. */
static void
execute_at_junction (mission_fsm_t * p_m, mission_out_t * p_out,
                     uint32_t since_mm, const char * p_why)
{
    mission_step_t steps[4];
    uint32_t       num = 0U;
    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S
     * (60) and CAR_BYPASS_FAST_MM_S (150), never changed, so they fit
     * uint16_t. */
    uint16_t ts_val = (uint16_t)p_m->cfg.turn_speed;
    /* Cast: since_mm is the short distance past the junction (mm), fits
     * int32_t. */
    int32_t delta = p_m->cfg.junction_to_axle_mm - (int32_t)since_mm;
    /* Cast: the value is made non-negative first, so it fits uint32_t. */
    uint32_t dwell =
        (uint32_t)((p_m->cfg.junction_dwell_ms > 0) ? p_m->cfg.junction_dwell_ms
                                                    : 0);

    dwell = (dwell >= RESET_ARG) ? (RESET_ARG - 1U) : dwell;
    /* Cast: constant fits uint8_t. */
    steps[num++] =
        (mission_step_t){ (uint8_t)MOTION_OP_STOP, 0U, (uint16_t)dwell };
    if (delta > 0)
    {
        /* Cast: constant fits uint8_t. */
        steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, ts_val,
                                         (uint16_t)delta };
    }
    else if (delta < 0)
    {
        /* Cast: constant fits uint8_t. */
        steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_REVERSE, ts_val,
                                         (uint16_t)(-delta) };
    }
    else
    {
        /* axle already over the junction */
    }
    p_m->active_barcode = p_m->barcode_queue[p_m->barcode_head];
    p_m->barcode_head   = mission_barcode_index(p_m, 1U);
    p_m->barcode_count--;
    /* Cast: 3-bit field; only nav_cmd_t values are ever stored in it. */
    switch ((nav_cmd_t)p_m->active_barcode.cmd)
    {
        case NAV_CMD_TURN_LEFT:
            /* Casts: constant fits uint8_t; constant fits uint16_t. */
            steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_TURN_LEFT,
                                             ts_val, (uint16_t)DEG_90 };
            break;
        case NAV_CMD_TURN_RIGHT:
            /* Casts: constant fits uint8_t; constant fits uint16_t. */
            steps[num++] =
                (mission_step_t){ (uint8_t)MOTION_OP_TURN_RIGHT,
                                  (uint16_t)((p_m->cfg.search_speed > 0 &&
                                              p_m->cfg.search_speed < ts_val)
                                                 ? p_m->cfg.search_speed
                                                 : ts_val),
                                  (uint16_t)DEG_90 };
            break;
        case NAV_CMD_U_TURN:
            /* Casts: constant fits uint8_t; constant fits uint16_t. */
            steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_TURN_LEFT,
                                             ts_val, (uint16_t)DEG_180 };
            break;
        case NAV_CMD_STRAIGHT:
        default:
            /* clear the crossing line, then pick the line up again */
            /* Casts: constant fits uint8_t; constant fits uint16_t. */
            steps[num++] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, ts_val,
                                             (uint16_t)JUNCTION_CLEAR_MM };
            break;
    }
    p_m->nav          = NAV_EXECUTE_NAVIGATION;
    p_m->realign_turn = 0;
    start_seq(p_m, p_out, steps, num, AFTER_SEQ_RECOVER);
    p_out->log = p_why;
}

static void
handle_barcode (mission_fsm_t * p_m, mission_out_t * p_out,
                nav_event_msg_t const * p_n)
{
    char sym = (p_n->symbol < 43U)
                   ? "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%"[p_n->symbol]
                   : '\0';

    if ((p_m->cfg.finish_symbol != '\0') && (sym == p_m->cfg.finish_symbol))
    {
        /* Cast: constant fits uint8_t. */
        mission_step_t step = { (uint8_t)MOTION_OP_STOP, 0U, 0U };

        p_m->barcode_count = 0U;
        p_m->mission       = MISSION_COMPLETE;
        start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_STOPPED);
        p_out->log = "finish barcode - mission complete";
        return;
    }

    p_m->nav = NAV_LINE_FOLLOWING;
    if (scan_slowdown(p_m))
    {
        follow_at(p_m, p_out, p_m->cfg.cruise);
    }
    /* Cast: 3-bit field; only nav_cmd_t values are ever stored in it. */
    if (NAV_CMD_NONE == (nav_cmd_t)p_n->cmd)
    {
        p_out->log = "barcode has no command - continue";
        return;
    }

    if (p_m->barcode_count >= MISSION_BARCODE_CAPACITY)
    {
        p_out->log = "barcode queue full - new command ignored";
        return;
    }
    uint8_t tail = mission_barcode_index(p_m, p_m->barcode_count);
    /* Casts: cmd is a nav_cmd_t (< 8) and sym an ASCII letter (< 128),
     * both masked to their field widths. */
    p_m->barcode_queue[tail] =
        (mission_barcode_t){ (uint16_t)((uint32_t)p_n->cmd & 0x7U),
                             (uint16_t)((uint32_t)(uint8_t)sym & 0x7FU) };
    p_m->barcode_count++;
    p_out->log = "barcode decoded - queued for a junction";
}

/* A right pivot may encounter the outgoing tape before its encoder goal.
 * Ignore the incoming crossing: first require white/white during the pivot
 * and roughly 60 degrees of wheel travel, then confirm fresh single tape. */
static bool
capture_right_tape (mission_fsm_t * p_m, mission_out_t * p_out,
                    mission_ctx_t const * p_ctx)
{
    bool b_single = (1U == p_ctx->line_ir) || (2U == p_ctx->line_ir);
    /* Cast: constant fits uint8_t. */
    if ((p_m->mission != MISSION_OPERATIONAL) ||
        (p_m->nav != NAV_EXECUTE_NAVIGATION) || !p_m->seq_active ||
        (p_m->active_barcode.cmd != (uint8_t)NAV_CMD_TURN_RIGHT) ||
        (p_m->steps[p_m->step].op != (uint8_t)MOTION_OP_TURN_RIGHT))
    {
        return (false);
    }
    if (0U == p_ctx->line_ir)
    {
        p_m->right_turn_clear = true;
    }
    /* Cast: constant fits uint32_t. */
    if (!p_m->right_turn_clear ||
        ((p_ctx->distance_mm - p_m->right_turn_start_mm) <
         RIGHT_CAPTURE_MIN_MM) ||
        !b_single)
    {
        p_m->junction_contact = false;
        return (false);
    }
    if (!p_m->junction_contact)
    {
        p_m->junction_contact    = true;
        p_m->junction_contact_ms = p_ctx->now_ms;
        return (false);
    }
    if ((p_ctx->now_ms - p_m->junction_contact_ms) < RIGHT_CONTACT_MS)
    {
        return (false);
    }
    p_m->nav                 = NAV_LINE_RECOVERY;
    p_m->junction_recovery   = true;
    p_m->junction_tape_seen  = true;
    p_m->seq_active          = false;
    p_m->recovery_start_ms   = p_ctx->now_ms;
    p_m->junction_follow_mm  = p_ctx->distance_mm;
    p_m->junction_contact_ms = p_ctx->now_ms;
    follow_at(p_m, p_out,
              scan_slowdown(p_m) ? p_m->cfg.barcode_speed
                                 : p_m->cfg.search_speed);
    p_out->log = "right turn tape captured - slow line follow";
    return (true);
}

/* Search around the encoder-completed heading. Right turns look back first
 * to avoid adding another 40 degrees of right pivot before reversing. */
static void
next_junction_search (mission_fsm_t * p_m, mission_out_t * p_out)
{
    static const int32_t offsets[] = { 10, 20, 30, 40, -10, -20, -30, -40, 0 };
    /* Cast: constant fits uint32_t. */
    uint32_t       num      = (uint32_t)(sizeof offsets / sizeof offsets[0]);
    uint32_t       kdx      = p_m->search_stage % num;
    int32_t        previous = (0U == kdx) ? 0 : offsets[kdx - 1U];
    int32_t        delta    = offsets[kdx] - previous;
    mission_step_t step;

    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
    step.op =
        (uint8_t)((delta > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT);
    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80), CAR_SEARCH_MM_S
     * (60) and CAR_BYPASS_FAST_MM_S (150), never changed, so they fit
     * uint16_t. */
    step.speed = (uint16_t)p_m->cfg.search_speed;
    /* Cast: |delta| <= 50 (offsets are -40..40), fits uint16_t. */
    step.arg = (uint16_t)((delta < 0) ? -delta : delta);
    p_m->search_stage++;
    start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_RECOVER);
    p_out->log = "post-turn search - waiting for fresh tape";
}

static void
begin_junction_recovery (mission_fsm_t * p_m, mission_out_t * p_out,
                         mission_ctx_t const * p_ctx)
{
    p_m->nav                = NAV_LINE_RECOVERY;
    p_m->junction_recovery  = true;
    p_m->junction_tape_seen = false;
    p_m->junction_contact   = false;
    p_m->recovery_start_ms  = p_ctx->now_ms;
    p_m->search_stage       = 0U;
    next_junction_search(p_m, p_out);
}

static void
junction_recovery_tick (mission_fsm_t * p_m, mission_out_t * p_out,
                        mission_ctx_t const * p_ctx)
{
    bool b_single = (1U == p_ctx->line_ir) || (2U == p_ctx->line_ir);
    /* Cast: constant fits uint32_t. */
    if (!p_m->junction_tape_seen)
    {
        if (!b_single)
        {
            p_m->junction_contact = false;
            return;
        }
        if (!p_m->junction_contact)
        {
            p_m->junction_contact    = true;
            p_m->junction_contact_ms = p_ctx->now_ms;
            return;
        }
        /* Cast: constant fits uint8_t. */
        if ((p_ctx->now_ms - p_m->junction_contact_ms) <
            (((uint8_t)NAV_CMD_TURN_RIGHT == p_m->active_barcode.cmd)
                 ? RIGHT_CONTACT_MS
                 : 60U))
        {
            return;
        }
        /* New motion sequence invalidates completion of the interrupted pivot.
         */
        p_m->junction_tape_seen  = true;
        p_m->seq_active          = false;
        p_m->junction_follow_mm  = p_ctx->distance_mm;
        p_m->junction_contact_ms = p_ctx->now_ms;
        follow_at(p_m, p_out,
                  scan_slowdown(p_m) ? p_m->cfg.barcode_speed
                                     : p_m->cfg.search_speed);
        p_out->log = "post-turn tape confirmed - slow line follow";
    }
    /* Cast: CAR_MM(10) is a small positive constant, fits uint32_t. */
    else if (p_ctx->line_visible && (p_ctx->line_ir != 3U) &&
             ((p_ctx->now_ms - p_m->junction_contact_ms) >= 300U) &&
             ((p_ctx->distance_mm - p_m->junction_follow_mm) >=
              (uint32_t)CAR_MM(10)))
    {
        enter_follow(p_m, p_out);
        p_out->log = "post-turn line reacquired - cruise";
    }
    else
    {
        /* Nothing else to do. */
    }
}

static void
sequence_done (mission_fsm_t * p_m, mission_out_t * p_out,
               mission_ctx_t const * p_ctx)
{
    p_m->seq_active = false;
    switch (p_m->after)
    {
        case AFTER_SEQ_SCAN:
            request_scan(p_m, p_out, p_ctx);
            break;
        case AFTER_SEQ_STOPPED:
            p_m->mission = MISSION_STOPPED;
            p_out->log   = "stopped";
            break;
        case AFTER_SEQ_FOLLOW:
        {
            bool   b_was_rejoin = p_m->rejoin_active;
            int8_t side         = p_m->byp_dir;
            bool   b_was_sweep  = p_m->acq_sweep;
            enter_follow(p_m, p_out);
            if (b_was_rejoin)
            {
                verify_start(p_m); /* v20.39: is it OUR line? */
                /* v20.69: the line sensors straddle the tape, so "both
                 * white" means centred OR beside the tape.  Right after the
                 * final corner nothing says which, and the 15:46 log shows
                 * the car driving on straight beside the line as it curved
                 * away.  Until a sensor has touched the tape, the line is
                 * not confirmed (acq_* in the tick).                     */
                p_m->acq_active =
                    (ACQ_SWEEP_ENABLE != 0); /* v20.71 team: sweep not needed */
                p_m->acq_d0_mm = p_ctx->distance_mm;
                p_m->acq_side  = side;
            }
            else if (b_was_sweep)
            {
                enter_recovery(p_m, p_out,
                               p_ctx); /* normal growing line search */
                p_out->log = "no tape found by the sweep - line search";
            }
            else
            {
                /* Nothing else to do. */
            }
            break;
        }
        case AFTER_SEQ_PASS_END:
            pass_done(p_m, p_out, 0,
                      "pass limit reached - turning towards the line");
            break;
        case AFTER_SEQ_LOOK:
            if ((BYP_AHEAD == p_m->byp_phase) && (p_m->cfg.byp_scans > 0U))
            {
                /* v20.26: after every side-step, a FULL left-right scan,
                 * not a single look straight ahead.                    */
                p_m->waiting_scan         = true;
                p_out->scan_req           = true;
                p_out->scan_retry_allowed = false;
                p_out->log                = "bypass: stopped - scanning again";
            }
            else
            {
                p_m->waiting_look = true;
                p_out->look_req   = true;
                p_out->log        = "bypass: stopped - looking ahead";
            }
            break;
        case AFTER_SEQ_TRAP_BACK:
            trap_next(p_m, p_out);
            break;
        case AFTER_SEQ_FAST_GO:
            p_m->odo_arc = true; /* rolling curves from here */
            p_out->log   = "bypass: turned away - following the curve";
            break;
        /* Cast: the distance run during one pass is a few metres at most, fits
         * int32_t. */
        case AFTER_SEQ_PASS_SCAN:
            /* v20.26: early in the pass, stop and scan again. */
            p_m->byp_along_mm +=
                (int32_t)(p_ctx->distance_mm - p_m->pass_start_mm);
            p_m->byp_phase            = BYP_PASS_SCAN;
            p_m->waiting_scan         = true;
            p_out->scan_req           = true;
            p_out->scan_retry_allowed = false;
            p_out->log = "bypass: stopped beside the obstacle - scanning again";
            break;
        case AFTER_SEQ_RECOVER:
        default:
            /* Cast: constant fits uint8_t. */
            if (p_m->junction_recovery)
            {
                next_junction_search(p_m, p_out);
            }
            /* Cast: NAV_CMD_STRAIGHT (3) fits uint8_t. */
            else if ((NAV_EXECUTE_NAVIGATION == p_m->nav) &&
                     (p_m->active_barcode.cmd != (uint8_t)NAV_CMD_STRAIGHT))
            {
                begin_junction_recovery(p_m, p_out, p_ctx);
            }
            else if ((NAV_LINE_RECOVERY == p_m->nav) && (!p_ctx->line_visible))
            {
                next_search_step(p_m, p_out); /* keep searching */
            }
            else
            {
                enter_recovery(p_m, p_out, p_ctx);
            }
            break;
    }
}

static void
advance_seq (mission_fsm_t * p_m, mission_out_t * p_out,
             mission_ctx_t const * p_ctx)
{
    p_m->step++;
    if (p_m->step < p_m->n_steps)
    {
        mission_step_t const * p_s = &p_m->steps[p_m->step];

        /* Cast: constant fits uint8_t. */
        if ((NAV_EXECUTE_NAVIGATION == p_m->nav) &&
            ((uint8_t)NAV_CMD_TURN_RIGHT == p_m->active_barcode.cmd) &&
            ((uint8_t)MOTION_OP_TURN_RIGHT == p_s->op))
        {
            p_m->right_turn_start_mm = p_ctx->distance_mm;
            p_m->right_turn_clear    = false;
            p_m->junction_contact    = false;
        }

        /* Cast: result deliberately unused. */
        (void)emit(p_m, p_out, (motion_op_t)p_s->op, p_s->speed, p_s->arg);
    }
    else
    {
        sequence_done(p_m, p_out, p_ctx);
    }
}

/* ------------------------------------------------------ event handlers */
static void
on_motion (mission_fsm_t * p_m, mission_out_t * p_out,
           motion_status_msg_t const * p_s, mission_ctx_t const * p_ctx)
{
    /* Cast: 3-bit field, all 8 values are motion states. */
    if ((p_s->faults != 0U) || (MOTION_FAULT == (motion_state_t)p_s->state))
    {
        /* Cast: constant fits car_fault_t. */
        car_fault_t bits =
            (car_fault_t)(((p_s->faults & 1U) ? FAULT_MOTOR_STALL_L : 0U) |
                          ((p_s->faults & 2U) ? FAULT_MOTOR_STALL_R : 0U) |
                          ((p_s->faults & 4U) ? FAULT_ENCODER_L : 0U) |
                          ((p_s->faults & 8U) ? FAULT_ENCODER_R : 0U));
        if ((MISSION_OPERATIONAL == p_m->mission) ||
            (MISSION_PAUSED == p_m->mission))
        {
            enter_fault(p_m, p_out, bits, false, "motion fault");
        }
        else
        {
            p_out->set_faults |= bits;
        }
        return;
    }
    /* Cast: 4-bit field, fits uint8_t. */
    if ((0U == p_s->complete) || ((uint8_t)p_s->done_seq != p_m->seq))
    {
        return; /* stale / not ours */
    }

    if (p_m->waiting_stop)
    {
        p_m->waiting_stop = false;
        if ((MISSION_OPERATIONAL == p_m->mission) &&
            (NAV_OBSTACLE_DETECTED == p_m->nav))
        {
            request_scan(p_m, p_out, p_ctx);
        }
        else if (p_m->barcode_reversing)
        {
            p_m->barcode_reversing = false;
            p_m->barcode_start_ms  = p_ctx->now_ms;
            scan_forward(p_m, p_out);
            p_out->log = "barcode backup complete - scanning straight ahead";
        }
        else
        {
            /* Nothing else to do. */
        }
        return;
    }

    if (p_m->seq_active && (MISSION_OPERATIONAL == p_m->mission ||
                            MISSION_COMPLETE == p_m->mission))
    {
        if (capture_right_tape(p_m, p_out, p_ctx))
        {
            return;
        }
        mission_step_t const * p_done = &p_m->steps[p_m->step];

        /* A STOP step with an argument is a timed pause (junction dwell). */
        /* Cast: constant fits uint8_t. */
        if (((uint8_t)MOTION_OP_STOP == p_done->op) && (p_done->arg != 0U) &&
            (p_done->arg != RESET_ARG) && ((p_m->step + 1U) < p_m->n_steps))
        {
            p_m->dwelling       = true;
            p_m->dwell_until_ms = p_ctx->now_ms + p_done->arg;
            return;
        }
        advance_seq(p_m, p_out, p_ctx);
    }
}

static void
on_nav (mission_fsm_t * p_m, mission_out_t * p_out, nav_event_msg_t const * p_n,
        mission_ctx_t const * p_ctx)
{
    /* Cast: 3-bit field; only nav_evt_t values are ever stored in it. */
    nav_evt_t e_val = (nav_evt_t)p_n->evt;

    if (p_m->mission != MISSION_OPERATIONAL)
    {
        return;
    }
    if (p_m->barcode_reversing && (e_val != NAV_EVT_SENSOR_FAULT))
    {
        return;
    }
    switch (p_m->nav)
    {
        case NAV_LINE_FOLLOWING:
        case NAV_BARCODE_PROCESSING:
            if (NAV_EVT_BARCODE_START == e_val)
            {
                if (p_m->barcode_count >= MISSION_BARCODE_CAPACITY)
                {
                    break;
                }
                /* Retries belong to the same slow scan episode. An invalid
                 * fragment must not accelerate through the remaining bars,
                 * restart the episode deadline. */
                if (NAV_LINE_FOLLOWING == p_m->nav)
                {
                    p_m->barcode_start_ms = p_ctx->now_ms;
                    if (scan_slowdown(p_m) &&
                        (p_m->cfg.barcode_reverse_ms > 0U))
                    {
                        p_m->barcode_reversing = true;
                        /* Cast: result deliberately unused. */
                        (void)emit(p_m, p_out, MOTION_OP_REVERSE,
                                   (uint32_t)p_m->cfg.barcode_speed, 0U);
                        p_out->log =
                            "barcode detected - backing up before scan";
                    }
                    else if (scan_slowdown(p_m))
                    {
                        scan_forward(p_m, p_out);
                    }
                    else
                    {
                        /* Nothing else to do. */
                    }
                }
                p_m->nav = NAV_BARCODE_PROCESSING;
            }
            else if (NAV_EVT_BARCODE_VALID == e_val)
            {
                handle_barcode(p_m, p_out, p_n);
            }
            else if (NAV_EVT_BARCODE_INVALID == e_val)
            {
                p_out->log = (NAV_BARCODE_PROCESSING == p_m->nav)
                                 ? "barcode incomplete - retaining scan speed"
                                 : "barcode invalid - ignored";
            }
            else if (NAV_EVT_LINE_JUNCTION == e_val)
            {
                if (p_m->nav != NAV_LINE_FOLLOWING)
                {
                    break;
                }
                if (p_m->barcode_count != 0U)
                {
                    execute_at_junction(p_m, p_out, 0U,
                                        "junction - stopping to turn");
                }
                else if (NULL == p_out->log)
                {
                    p_out->log =
                        "junction - no pending barcode, continue following";
                }
                else
                {
                    /* Nothing else to do. */
                }
            }
            else if ((NAV_EVT_LINE_LOST == e_val) && p_m->verify_active)
            {
                wrong_tape_escape(p_m, p_out,
                                  "tape ended right after rejoining - not our "
                                  "line (a curve tile) - heading for the line");
            }
            else if (NAV_EVT_LINE_LOST == e_val)
            {
                p_m->realign_turn = 0;
                enter_recovery(p_m, p_out, p_ctx);
            }
            else if (NAV_EVT_SENSOR_FAULT == e_val)
            {
                /* Cast: constant fits car_fault_t. */
                enter_fault(p_m, p_out, FAULT_IR_SENSOR, false,
                            "IR sensor fault");
            }
            else
            {
                /* junction without a barcode: go straight over it */
            }
            break;

        case NAV_LINE_RECOVERY:
            if ((NAV_EVT_LINE_FOUND == e_val) && !p_m->junction_recovery)
            {
                realign_then_follow(p_m, p_out);
            }
            break;

        case NAV_OBSTACLE_BYPASS:
            if ((NAV_EVT_LINE_FOUND == e_val) && p_m->escape_leg)
            {
                /* the tick watches the live sensors for the escape leg */
            }
            else if ((NAV_EVT_LINE_FOUND == e_val) && p_m->search_final_leg &&
                     (!odo_near_line(p_m)))
            {
                p_out->log = "tape found but too far from our line (other tape "
                             "on the mat) - ignored";
            }
            else if ((NAV_EVT_LINE_FOUND == e_val) && p_m->search_final_leg)
            {
                /* v20.13: creep the axle onto the line before turning.  The
                 * 2026-10-30 run turned the moment the sensors (60 mm ahead
                 * of the axle) touched the tape, so the car ended up beside
                 * the line and lost it.                                    */
                rejoin_line(p_m, p_out, true);
            }
            else
            {
                /* Nothing else to do. */
            }
            break;

        default:
            break; /* turning / scanning */
    }
}

static void
on_remote (mission_fsm_t * p_m, mission_out_t * p_out, remote_cmd_t c_val,
           mission_ctx_t const * p_ctx)
{
    switch (c_val)
    {
        case REMOTE_CMD_EMERGENCY_STOP:
            p_m->mission           = MISSION_SAFE_STOP;
            p_m->junction_recovery = false;
            p_m->seq_active        = false;
            p_m->waiting_look      = false; /* drop any bypass in progress */
            p_m->byp_phase         = 0U;
            p_m->search_final_leg  = false;
            p_m->tape_in_turn      = false;
            p_m->verify_active     = false;
            p_m->escape_leg        = false;
            p_m->waiting_stop      = false;
            p_m->dwelling          = false;
            p_m->barcode_count     = 0U;
            p_m->barcode_reversing = false;
            /* Cast: result deliberately unused. */
            (void)emit(p_m, p_out, MOTION_OP_EMERGENCY_STOP, 0U, 0U);
            p_out->log = "EMERGENCY STOP";
            break;

        case REMOTE_CMD_CLEAR_FAULT:
            if ((MISSION_FAULT == p_m->mission) ||
                (MISSION_SAFE_STOP == p_m->mission) ||
                (MISSION_STOPPED == p_m->mission))
            {
                /* Cast: result deliberately unused. */
                (void)emit(p_m, p_out, MOTION_OP_STOP, 0U, RESET_ARG);
                p_m->mission = MISSION_READY; /* via INITIALISING */
                p_m->nav     = NAV_LINE_FOLLOWING;
                p_m->retries = 0U;
                /* Cast: constant fits car_fault_t. */
                p_out->clear_faults = FAULT_LIFT;
                p_out->log          = "fault cleared - READY";
            }
            break;

        case REMOTE_CMD_START_RUN:
        case REMOTE_CMD_RESUME:
            if ((MISSION_READY == p_m->mission) &&
                (REMOTE_CMD_START_RUN == c_val))
            {
                /* Cast: constant fits car_fault_t. */
                if (p_m->cfg.require_all_sensors &&
                    ((p_ctx->faults & FAULT_CRITICAL_MASK) != 0U))
                {
                    p_out->log = "start refused - critical fault present";
                    break;
                }
                p_m->mission      = MISSION_OPERATIONAL;
                p_m->retries      = 0U;
                p_m->realign_turn = 0;
                enter_recovery(p_m, p_out,
                               p_ctx); /* follows at once if line seen */
            }
            else if (MISSION_PAUSED == p_m->mission)
            {
                p_m->mission = MISSION_OPERATIONAL;
                if ((p_m->paused_nav >= NAV_OBSTACLE_DETECTED) &&
                    (p_m->paused_nav <= NAV_BYPASS_PLANNING))
                {
                    request_scan(p_m, p_out, p_ctx);
                }
                else
                {
                    enter_recovery(p_m, p_out, p_ctx);
                }
            }
            else
            {
                /* ignored in other states */
            }
            break;

        case REMOTE_CMD_PAUSE:
            if (MISSION_OPERATIONAL == p_m->mission)
            {
                p_m->paused_nav        = p_m->nav;
                p_m->mission           = MISSION_PAUSED;
                p_m->junction_recovery = false;
                p_m->seq_active        = false;
                p_m->waiting_look      = false;
                p_m->byp_phase         = 0U;
                p_m->waiting_stop      = false;
                p_m->dwelling          = false;
                p_m->barcode_reversing = false;
                /* Cast: result deliberately unused. */
                (void)emit(p_m, p_out, MOTION_OP_STOP, 0U, 0U);
                p_out->log = "paused";
            }
            break;

        case REMOTE_CMD_NONE:
        case REMOTE_CMD_COUNT:
        default:
            break;
    }
}

/* ------------------------------------------------------------- public */
void
mission_init (mission_fsm_t * p_m, mission_cfg_t const * p_cfg)
{
    *p_m         = (mission_fsm_t){ 0 };
    p_m->cfg     = *p_cfg;
    p_m->mission = MISSION_INITIALISING;
    p_m->nav     = NAV_LINE_FOLLOWING;
}

void
mission_step (mission_fsm_t * p_m, car_evt_t evt, mission_ctx_t const * p_ctx,
              mission_out_t * p_out)
{
    *p_out = (mission_out_t){ 0 };

    /* Buddy 4 latches this bit as well as posting an event.  A full event
     * queue cannot discard the stop request. */
    /* Cast: constant fits car_fault_t. */
    if ((MISSION_OPERATIONAL == p_m->mission) &&
        ((p_ctx->faults & FAULT_LIFT) != 0U))
    {
        /* Cast: constant fits car_fault_t. */
        enter_fault(p_m, p_out, FAULT_LIFT, true, "robot lifted");
        return;
    }

    if ((NAV_OBSTACLE_BYPASS == p_m->nav) ||
        (p_m->verify_active && (NAV_LINE_FOLLOWING == p_m->nav)))
    {
        odo_update(p_m, p_ctx);
    }
    else
    {
        p_m->byp_odo_on = false;
    }

    switch (car_evt_src(evt))
    {
        case EVT_SRC_MOTION:
        {
            motion_status_msg_t msg;
            car_evt_payload(evt, &msg);
            on_motion(p_m, p_out, &msg, p_ctx);
            break;
        }
        case EVT_SRC_NAV:
        {
            nav_event_msg_t num;
            car_evt_payload(evt, &num);
            on_nav(p_m, p_out, &num, p_ctx);
            break;
        }
        case EVT_SRC_TERRAIN:
        {
            terrain_event_msg_t msg;
            car_evt_payload(evt, &msg);
            /* Cast: 3-bit field; only terrain_evt_t values are ever stored in
             * it. */
            if ((TERRAIN_EVT_LIFT == (terrain_evt_t)msg.evt) &&
                (MISSION_OPERATIONAL == p_m->mission))
            {
                /* Cast: constant fits car_fault_t. */
                enter_fault(p_m, p_out, FAULT_LIFT, true, "robot lifted");
            }
            /* Cast: 3-bit field; only terrain_evt_t values are ever stored in
             * it. */
            else if ((TERRAIN_EVT_IMU_FAULT == (terrain_evt_t)msg.evt) &&
                     p_m->cfg.require_all_sensors &&
                     (MISSION_OPERATIONAL == p_m->mission))
            {
                /* Cast: constant fits car_fault_t. */
                enter_fault(p_m, p_out, FAULT_IMU, false, "IMU fault");
            }
            else
            {
                /* hump / tilt / turning: reported via telemetry */
            }
            break;
        }
        case EVT_SRC_OBSTACLE:
        {
            obstacle_event_msg_t msg;
            bool                 b_moving_state;

            car_evt_payload(evt, &msg);
            /* Cast: constant fits uint8_t. */
            b_moving_state =
                (NAV_LINE_FOLLOWING == p_m->nav) ||
                (NAV_BARCODE_PROCESSING == p_m->nav) ||
                (NAV_LINE_RECOVERY == p_m->nav) ||
                ((NAV_OBSTACLE_BYPASS == p_m->nav) &&
                 ((uint8_t)MOTION_OP_FORWARD == p_m->steps[p_m->step].op));
            /* While passing, the sensor points at the box on purpose. */
            b_moving_state = b_moving_state && (p_m->byp_phase != BYP_PASS) &&
                             (p_m->byp_phase != BYP_PASS_AIM) &&
                             (p_m->byp_phase != BYP_FAST) &&
                             (p_m->byp_phase != BYP_TRAP);
            if ((msg.detected != 0U) && (MISSION_OPERATIONAL == p_m->mission) &&
                b_moving_state)
            {
                enter_obstacle(p_m, p_out, p_ctx);
            }
            break;
        }
        case EVT_SRC_AVOID:
        {
            avoidance_req_msg_t msg;
            car_evt_payload(evt, &msg);
            /* Cast: 3-bit field; only avoid_action_t values are ever stored in
             * it. */
            if ((AVOID_LOOK == (avoid_action_t)msg.action) &&
                (MISSION_OPERATIONAL == p_m->mission) &&
                (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->waiting_look)
            {
                handle_look(p_m, p_out, msg.width_cm, p_ctx);
            }
            /* Cast: 3-bit field; only avoid_action_t values are ever stored in
             * it. */
            else if (((avoid_action_t)msg.action != AVOID_LOOK) &&
                     (MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_SCANNING == p_m->nav))
            {
                plan_bypass(p_m, p_out, &msg, p_ctx);
            }
            /* Cast: 3-bit field; only avoid_action_t values are ever stored in
             * it. */
            else if (((avoid_action_t)msg.action != AVOID_LOOK) &&
                     (MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->waiting_scan)
            {
                handle_byp_scan(p_m, p_out, &msg, p_ctx);
            }
            else
            {
                /* Nothing else to do. */
            }
            break;
        }
        case EVT_SRC_REMOTE:
        {
            command_event_msg_t msg;
            car_evt_payload(evt, &msg);
            /* Cast: 3-bit field; only valid remote_cmd_t values are posted
             * (checked when decoded). */
            on_remote(p_m, p_out, (remote_cmd_t)msg.cmd, p_ctx);
            break;
        }
        case EVT_SRC_TICK:
        default:
            if (capture_right_tape(p_m, p_out, p_ctx))
            {
                break;
            }
            /* 21:20 team log: restarted with the box already 22 cm ahead -
             * the obstacle monitor only reports the MOMENT something comes
             * close (it was still "detected" from before), so no event came
             * and the car drove on to 3 cm.  Also stop on the LEVEL: close
             * pings in a row while following.                           */
            if (p_ctx->obstacle_seq != p_m->near_seq)
            {
                bool     b_following = (MISSION_OPERATIONAL == p_m->mission) &&
                                       ((NAV_LINE_FOLLOWING == p_m->nav) ||
                                        (NAV_BARCODE_PROCESSING == p_m->nav) ||
                                        (NAV_LINE_RECOVERY == p_m->nav)) &&
                                       !p_m->barcode_reversing;
                uint16_t cm_val      = p_ctx->obstacle_now_cm;

                p_m->near_seq = p_ctx->obstacle_seq;
                /* Cast: constant fits uint16_t. */
                p_m->near_n =
                    (b_following && (cm_val > 0U) &&
                     (cm_val <= (uint16_t)CAR_OBSTACLE_STOP_CM))
                        ? (uint8_t)((p_m->near_n < 255U) ? (p_m->near_n + 1U)
                                                         : 255U)
                        : 0U;
                /* Cast: constant fits uint8_t. */
                if (b_following &&
                    (p_m->near_n >= (uint8_t)CAR_OBSTACLE_CONFIRM))
                {
                    p_m->near_n = 0U;
                    enter_obstacle(p_m, p_out, p_ctx);
                    break;
                }
            }
            if (lbw_tick(p_m, p_out, p_ctx))
            {
                break;
            }
            if (peek_tick(p_m, p_out, p_ctx))
            {
                break;
            }
            if (probe_tick(p_m, p_out, p_ctx))
            {
                break;
            }
            /* v20.98: spinning back to the line with the sensor still turned
             * to the box's side - a close echo means the car is still beside
             * it: straighten up, drive on a little, then turn back again.   */
            /* Cast: constant fits uint16_t. */
            if ((MISSION_OPERATIONAL == p_m->mission) &&
                (NAV_OBSTACLE_BYPASS == p_m->nav) &&
                (BYP_TRAP == p_m->byp_phase) && (5U == p_m->trap_stage) &&
                p_m->seq_active && (CAR_TRAP_SIDE_LOOK != 0) &&
                (p_m->spin_chk < CAR_TRAP_SPIN_CHK_MAX) &&
                (p_ctx->obstacle_now_cm > 0U) &&
                (p_ctx->obstacle_now_cm < (uint16_t)CAR_TRAP_SPIN_CLOSE_CM))
            {
                p_m->spin_chk++;
                /* the close echo IS a reading of the box beside the car:
                 * straighten up and let the side readings find its end. */
                p_m->side_seen    = true;
                p_m->side_lost_n  = 0U;
                p_m->side_last_y  = p_m->byp_y_um / 1000;
                p_m->side_last_cm = p_ctx->obstacle_now_cm;
                /* Cast: constant fits uint32_t. */
                p_m->side_seen_um =
                    p_m->byp_odo_um -
                    (2U * 1000U * (uint32_t)CAR_MM(CAR_TRAP_SIDE_MIN_SEEN_MM));
                p_m->side_keep = true;
                p_m->trap_y3_mm =
                    (p_m->byp_y_um / 1000) + CAR_MM(CAR_TRAP_SIDE_MAX_RUN_MM);
                p_m->trap_stage =
                    2U; /* spin parallel, alongside (watching), back */
                trap_next(p_m, p_out);
                p_out->log = "bypass: box still close while turning back - "
                             "straighten, watch for its end";
                break;
            }
            /* 2026-11-11: passing the box with the sensor turned towards it.
             * v21.08: the readings decide the turn back - nothing fixed.  */
            if ((MISSION_OPERATIONAL == p_m->mission) &&
                (NAV_OBSTACLE_BYPASS == p_m->nav) &&
                (BYP_TRAP == p_m->byp_phase) && p_m->side_watch &&
                p_m->seq_active && (4U == p_m->trap_stage) &&
                (p_ctx->obstacle_seq != p_m->side_seq))
            {
                uint16_t cm_val = p_ctx->obstacle_now_cm;
                int32_t  py_val = p_m->byp_y_um / 1000;
                /* echoes count only once the sensor is level with the box's
                 * front face (a smooth box glances: its front corner alone
                 * echoes, and must not read as "box ended") */
                bool    b_alongside = (py_val >= CAR_MM(p_m->byp_front_mm));
                int32_t back        = -1; /* box back end, axle frame (units) */

                p_m->side_seq = p_ctx->obstacle_seq; /* one new ping */
                /* Cast: constant fits uint16_t. */
                if (!b_alongside)
                {
                    /* still approaching the box's front */
                }
                /* Cast: CAR_TRAP_SIDE_SEE_CM is a small positive constant,
                 * fits uint16_t. */
                else if ((cm_val > 0U) &&
                         (cm_val <= (uint16_t)CAR_TRAP_SIDE_SEE_CM))
                {
                    /* Cast: constant fits uint16_t. */
                    if (!p_m->side_seen)
                    {
                        p_m->side_seen_um = p_m->byp_odo_um;
                        p_out->log        = "bypass: box seen beside the car - "
                                            "watching for its back end";
                    }
                    /* Cast: CAR_TRAP_SIDE_CLOSE_CM is a small positive
                     * constant, fits uint16_t. */
                    else if ((cm_val < (uint16_t)CAR_TRAP_SIDE_CLOSE_CM) &&
                             (cm_val < p_m->side_min_cm))
                    {
                        p_out->log =
                            "bypass: WARNING box very close to the car's side";
                    }
                    else
                    {
                        /* Nothing else to do. */
                    }
                    p_m->side_seen    = true;
                    p_m->side_lost_n  = 0U;
                    p_m->side_last_y  = py_val;
                    p_m->side_last_cm = cm_val;
                    p_m->side_min_cm =
                        (cm_val < p_m->side_min_cm) ? cm_val : p_m->side_min_cm;
                }
                else if (p_m->side_seen)
                {
                    p_m->side_lost_n++;
                    /* only trust "gone" after a real stretch of box side: a
                     * glancing echo off the front corner alone is not the
                     * box's depth (byp_odo_um counts both wheels: 2x).     */
                    /* Casts: constant fits uint8_t; constant fits uint32_t. */
                    if ((p_m->side_lost_n >= (uint8_t)CAR_TRAP_SIDE_LOST_N) &&
                        ((p_m->byp_odo_um - p_m->side_seen_um) >=
                         (2U * 1000U *
                          (uint32_t)CAR_MM(CAR_TRAP_SIDE_MIN_SEEN_MM))))
                    {
                        /* the last echo hit the box side this far AHEAD of
                         * the sensor (beam at AIM, its back edge 6 deg on) */
                        /* Cast: widening, uint16_t always fits int32_t. */
                        int32_t lead =
                            ((int32_t)p_m->side_last_cm * 10 *
                             odo_sin_q15(90 -
                                         ((p_m->byp_dir > 0)
                                              ? CAR_TRAP_SIDE_AIM_DEG
                                              : CAR_TRAP_SIDE_AIM_L_DEG) -
                                         ((CAR_US_BEAM_HALF_DEG10 + 5) / 10))) /
                            32768;
                        back       = p_m->side_last_y +
                                     CAR_MM(CAR_SONAR_TO_AXLE_MM + lead);
                        p_out->log = "bypass: box's back end found - turning "
                                     "back once the car's rear is past it";
                    }
                }
                else
                {
                    /* never seen: nothing beside the car from the start - the
                     * readings say the box ends at its front face (a low or
                     * shiny one is caught by the check while turning back) */
                    p_m->side_none_n++;
                    /* Cast: constant fits uint8_t. */
                    if (p_m->side_none_n >= (uint8_t)CAR_TRAP_SIDE_LOST_N)
                    {
                        back = CAR_MM(p_m->byp_front_mm + CAR_SONAR_TO_AXLE_MM);
                        p_out->log = "bypass: nothing beside the car - turning "
                                     "back once the rear is past the box front";
                    }
                }
                if (back >= 0)
                {
                    /* drive until the car's REAR is past the back end by the
                     * same gap the side-step keeps, then spin back.       */
                    p_m->side_watch =
                        false; /* trap_stage stays 4: spin back next */
                    trap_fwd(p_m, p_out,
                             back + CAR_MM(FAST_REAR_MM + CAR_BYPASS_GAP_MM) -
                                 py_val);
                    break;
                }
            }
            if ((MISSION_OPERATIONAL == p_m->mission) &&
                (NAV_LINE_FOLLOWING == p_m->nav) && p_m->verify_active &&
                verify_tick(p_m, p_out))
            {
                break;
            }
            /* v20.70: final corner - stop spinning on the tape. */
            if ((MISSION_OPERATIONAL == p_m->mission) && p_m->seq_active &&
                p_m->rejoin_active && (p_m->rejoin_seek != 0xFFU) &&
                (p_m->step == p_m->rejoin_seek) && (!p_ctx->line_tape))
            {
                p_m->rejoin_white = true; /* sensors off the tape: arm */
            }
            if ((MISSION_OPERATIONAL == p_m->mission) && p_m->seq_active &&
                p_m->rejoin_active && (p_m->rejoin_seek != 0xFFU) &&
                (p_m->step == p_m->rejoin_seek) && p_ctx->line_tape &&
                p_m->rejoin_white)
            {
                p_m->rejoin_seek = 0xFFU;
                enter_follow(p_m, p_out);
                verify_start(p_m);
                p_m->acq_active = false; /* a sensor is on the tape */
                p_out->log      = "final turn stopped on the tape - following";
                break;
            }
            /* v20.69: confirm the line after the trapezium rejoin. */
            if ((MISSION_OPERATIONAL == p_m->mission) && p_m->acq_active &&
                (NAV_LINE_FOLLOWING == p_m->nav))
            {
                /* Cast: constant fits uint32_t. */
                if (p_ctx->line_tape)
                {
                    p_m->acq_active =
                        false; /* a sensor touched it: on the line */
                }
                /* Cast: ACQ_RUN_MM is a small positive constant, fits
                 * uint32_t. */
                else if ((p_ctx->distance_mm - p_m->acq_d0_mm) >=
                         (uint32_t)ACQ_RUN_MM)
                {
                    /* Sweep for the tape: first towards the line side the
                     * car came from the bypass side of, then the other.  */
                    mission_step_t st_val[3];
                    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t.
                     */
                    uint8_t first =
                        (uint8_t)((p_m->acq_side > 0) ? MOTION_OP_TURN_RIGHT
                                                      : MOTION_OP_TURN_LEFT);
                    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t.
                     */
                    uint8_t second =
                        (uint8_t)((p_m->acq_side > 0) ? MOTION_OP_TURN_LEFT
                                                      : MOTION_OP_TURN_RIGHT);
                    /* Cast: cfg speeds are the constants CAR_TURN_MM_S (80),
                     * CAR_SEARCH_MM_S (60) and CAR_BYPASS_FAST_MM_S (150),
                     * never changed, so they fit uint16_t. */
                    uint16_t ts_val = (uint16_t)p_m->cfg.search_speed;
                    /* Cast: constant fits uint16_t. */
                    st_val[0] = (mission_step_t){ first, ts_val,
                                                  (uint16_t)ACQ_SWEEP_DEG };
                    /* Cast: constant fits uint16_t. */
                    st_val[1] =
                        (mission_step_t){ second, ts_val,
                                          (uint16_t)(2 * ACQ_SWEEP_DEG) };
                    /* Cast: constant fits uint16_t. */
                    st_val[2] = (mission_step_t){ first, ts_val,
                                                  (uint16_t)ACQ_SWEEP_DEG };
                    p_m->acq_active        = false;
                    p_m->acq_sweep         = true;
                    p_m->nav               = NAV_LINE_RECOVERY;
                    p_m->recovery_start_ms = p_ctx->now_ms;
                    start_seq(p_m, p_out, st_val, 3U, AFTER_SEQ_FOLLOW);
                    p_out->log = "rejoined but no sensor has touched the tape "
                                 "- sweeping for it";
                    break;
                }
                else
                {
                    /* keep following */
                }
            }
            if ((MISSION_OPERATIONAL == p_m->mission) && p_m->acq_sweep &&
                p_m->seq_active && p_ctx->line_tape)
            {
                p_m->acq_sweep = false;
                enter_follow(p_m, p_out);
                p_out->log = "tape found by the sweep - following";
                break;
            }
            if ((MISSION_OPERATIONAL == p_m->mission) && p_m->seq_active &&
                p_m->rejoin_active && (p_m->rejoin_cross != 0xFFU) &&
                (p_m->step == p_m->rejoin_cross) && (!p_ctx->line_tape))
            {
                p_m->rejoin_cross = 0xFFU; /* sensors past the tape: turn now */
                advance_seq(p_m, p_out, p_ctx);
                p_out->log = "past the line - turning onto it";
                break;
            }
            /* v20.55 team: come back by the SAME sideways distance it went
             * out.  If the car is back at its original position across the
             * line (+ RETURN_PAST_MM) and the sensors have not found the
             * tape, stop there, line up with the original direction and
             * search for the line locally - do not drive on for metres.  */
            /* Casts: constant fits uint8_t; widening, int8_t always fits
             * int32_t. */
            if ((MISSION_OPERATIONAL == p_m->mission) &&
                (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->return_leg &&
                p_m->seq_active && odo_valid(p_m) &&
                ((uint8_t)MOTION_OP_FORWARD == p_m->steps[p_m->step].op) &&
                ((((int32_t)p_m->byp_dir * (p_m->byp_x_um / 1000)) <=
                  (p_m->trap_return ? -TRAP_RETURN_PAST_MM : -RETURN_PAST_MM))))
            {
                int32_t hh_val = odo_heading_deg(p_m) % 360;
                /* Cast: constant fits uint8_t. */
                mission_step_t step = { (uint8_t)MOTION_OP_TURN_LEFT,
                                        (uint16_t)p_m->cfg.turn_speed, 0U };

                hh_val = (hh_val > 180)
                             ? (hh_val - 360)
                             : ((hh_val < -180) ? (hh_val + 360) : hh_val);
                /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t. */
                step.op = (uint8_t)((hh_val > 0) ? MOTION_OP_TURN_RIGHT
                                                 : MOTION_OP_TURN_LEFT);
                /* Cast: |hh_val| <= 180 (normalised above), fits uint16_t. */
                step.arg         = (uint16_t)((hh_val < 0) ? -hh_val : hh_val);
                step.arg         = (step.arg < 5U) ? 5U : step.arg;
                p_m->return_leg  = false;
                p_m->trap_return = false;
                p_m->escape_leg  = false;
                p_m->search_final_leg = false;
                p_m->byp_phase        = 0U;
                start_seq(p_m, p_out, &step, 1U, AFTER_SEQ_RECOVER);
                p_out->log = "back at the original position - no tape seen "
                             "yet: lining up and searching for the line";
                break;
            }
            /* Cast: constant fits uint8_t. */
            if (p_m->escape_leg && p_m->seq_active && (!p_ctx->line_tape) &&
                ((uint8_t)MOTION_OP_FORWARD == p_m->steps[p_m->step].op))
            {
                p_m->escape_white = true; /* off the curve tile */
            }
            /* Cast: constant fits uint8_t. */
            if (MISSION_INITIALISING == p_m->mission)
            {
                /* Cast: constant fits car_fault_t. */
                if (p_m->cfg.require_all_sensors &&
                    ((p_ctx->faults & FAULT_CRITICAL_MASK) != 0U))
                {
                    enter_fault(p_m, p_out, 0U, false, "init fault");
                }
                else
                {
                    p_m->mission = MISSION_READY;
                    p_out->log   = "READY - send START_RUN or press GP20";
                }
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) &&
                     (BYP_FAST == p_m->byp_phase) && !p_m->seq_active)
            {
                fast_tick(p_m, p_out, p_ctx);
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->seq_active &&
                     (BYP_PASS == p_m->byp_phase))
            {
                /* Real-time pass: watch the box beside the car. */
                uint32_t d_val = p_ctx->obstacle_now_cm;
                /* Cast: the distance run during one pass is a few metres at
                 * most, fits int32_t. */
                int32_t run =
                    (int32_t)(p_ctx->distance_mm - p_m->pass_start_mm);

                int32_t along = odo_valid(p_m) ? (p_m->byp_y_um / 1000)
                                               : (p_m->byp_along_mm + run);
                int32_t need  = p_m->byp_need_mm;

                /* v20.22: the false-echo filter only applies before the car
                 * is moving.  2026-10-30 21:20 run: readings fell 14 -> 12 ->
                 * 9 -> 7 -> 5 -> 4 cm as the car drove INTO the bottle, and
                 * the filter (< 14 cm) threw every one away.  A reading that
                 * keeps shrinking while moving is real.                   */
                /* Cast: constant fits uint32_t. */
                if ((d_val < (uint32_t)BYP_SELF_CM) &&
                    (run < BYP_CLOSE_AFTER_MM))
                {
                    d_val = 511U; /* stale/false echo at rest */
                }
                /* Cast: constant fits uint32_t. */
                p_m->close_run = ((d_val < (uint32_t)BYP_TOO_CLOSE_CM) &&
                                  (run >= BYP_CLOSE_AFTER_MM))
                                     ? (uint8_t)(p_m->close_run + 1U)
                                     : 0U;
                /* Side-gap trend: first reading of the pass vs now.  A gap
                 * that shrinks as the car moves = heading towards the box. */
                if ((d_val < pass_seen_cm(p_m)) && (run >= BYP_CLOSE_AFTER_MM))
                {
                    /* Cast: d_val is an echo distance (<= 511 cm), fits
                     * int32_t. */
                    int32_t lat_mm = ((int32_t)d_val * 707) / 100;
                    if (!p_m->trend_set)
                    {
                        p_m->trend_set   = true;
                        p_m->trend_along = along;
                        p_m->trend_lat   = lat_mm;
                    }
                    p_m->trend_now_along = along;
                    p_m->trend_now_lat   = lat_mm;
                }
                if (d_val < pass_seen_cm(p_m))
                {
                    /* Box beside: its back is at most d*0.71 ahead of the
                     * sensor; the sensor must get BYP_TURN_CLEAR_MM past it. */
                    /* Cast: d_val is an echo distance (<= 511 cm), fits
                     * int32_t. */
                    int32_t lat = (int32_t)d_val * 7;
                    /* Cast: constant fits int32_t. */
                    int32_t n2_val =
                        along +
                        ((lat > BYP_LAT_MAX_MM) ? BYP_LAT_MAX_MM : lat) +
                        (int32_t)BYP_TURN_CLEAR_MM;

                    int32_t back =
                        along + ((int32_t)d_val * 5); /* a + d/2, mm */

                    p_m->byp_back_mm =
                        (back > p_m->byp_back_mm) ? back : p_m->byp_back_mm;
                    p_m->pass_seen = true;
                    /* Casts: pass_seen_mm is a few metres at most, fits
                     * int32_t; both values are positive distances along the
                     * track, so the maximum fits uint32_t. */
                    p_m->pass_seen_mm =
                        (uint32_t)((n2_val > (int32_t)p_m->pass_seen_mm)
                                       ? n2_val
                                       : (int32_t)p_m->pass_seen_mm);
                    /* Cast: the minimum with pass_min_cm (a uint16_t) fits
                     * uint16_t. */
                    p_m->pass_min_cm = (uint16_t)((d_val < p_m->pass_min_cm)
                                                      ? d_val
                                                      : p_m->pass_min_cm);
                }
                /* Cast: pass_seen_mm is a few metres at most, fits int32_t. */
                if (p_m->pass_seen && ((int32_t)p_m->pass_seen_mm > need))
                {
                    /* Cast: pass_seen_mm is a few metres at most, fits
                     * int32_t. */
                    need = (int32_t)p_m->pass_seen_mm;
                }
                p_m->plan_pass_mm = need;

                if ((p_m->close_run >=
                     ((d_val < BYP_VERY_CLOSE_CM) ? 1U : BYP_CLOSE_CONFIRM)) &&
                    (p_m->byp_close_tries < BYP_MAX_CLOSE_TRIES))
                {
                    /* Drifting too close to the box (v20.22): back off,
                     * turn away by 90 deg PLUS the measured drift angle so
                     * the car really ends parallel, step out, turn back.  */
                    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t.
                     */
                    uint8_t away =
                        (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_LEFT
                                                     : MOTION_OP_TURN_RIGHT);
                    /* Cast: the MOTION_OP_* constants are 0..7, fit uint8_t.
                     */
                    uint8_t back =
                        (uint8_t)((p_m->byp_dir > 0) ? MOTION_OP_TURN_RIGHT
                                                     : MOTION_OP_TURN_LEFT);
                    int32_t        err = pass_drift_deg(p_m);
                    mission_step_t st_val[4];

                    /* Cast: pass_drift_deg() returns 0..45, fits int8_t. */
                    p_m->drift_deg = (int8_t)err;
                    if (err >= 3)
                    {
                        /* The encoders missed this drift (turn slip): tell
                         * the dead reckoning the true heading.             */
                        /* Cast: widening, int8_t always fits int32_t. */
                        p_m->byp_hd_mdeg = -(int32_t)p_m->byp_dir * err * 1000;
                    }
                    /* Casts: constant fits uint8_t; constant fits uint16_t. */
                    st_val[0] =
                        (mission_step_t){ (uint8_t)MOTION_OP_REVERSE,
                                          (uint16_t)p_m->cfg.search_speed,
                                          (uint16_t)BYP_BACKOFF_MM };
                    /* Casts: speed fits uint16_t; angle 90 + err is taken
                     * modulo 2^16 exactly as before (signed sum). */
                    st_val[1] =
                        (mission_step_t){ away, (uint16_t)p_m->cfg.turn_speed,
                                          (uint16_t)((int32_t)DEG_90 + err) };
                    /* Casts: constant fits uint8_t; constant fits uint16_t. */
                    st_val[2] =
                        (mission_step_t){ (uint8_t)MOTION_OP_FORWARD,
                                          (uint16_t)p_m->cfg.search_speed,
                                          (uint16_t)BYP_CLOSE_STEP_MM };
                    /* Cast: constant fits uint16_t. */
                    st_val[3] =
                        (mission_step_t){ back, (uint16_t)p_m->cfg.turn_speed,
                                          (uint16_t)DEG_90 };
                    p_m->byp_close_tries++;
                    /* Cast: constant fits int32_t. */
                    p_m->byp_along_mm = along - (int32_t)BYP_BACKOFF_MM;
                    p_m->byp_phase    = BYP_AHEAD;
                    p_m->byp_tries    = 0U;
                    p_m->close_run    = 0U;
                    /* Cast: constant fits int32_t. */
                    p_m->byp_shift_mm += (int32_t)BYP_CLOSE_STEP_MM;
                    start_seq(p_m, p_out, st_val, 4U, AFTER_SEQ_LOOK);
                    p_out->log = "too close to the obstacle - backing off, "
                                 "correcting the angle, stepping out";
                }
                else if (along >= need)
                {
                    p_m->byp_along_mm = along;
                    pass_done(
                        p_m, p_out, 0,
                        p_m->pass_seen
                            ? "obstacle passed - turning towards the line"
                            : "planned pass done - turning towards the line");
                }
                else
                {
                    /* keep driving */
                }
            }
            /* Casts: the MOTION_OP_* constants fit uint8_t. */
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->seq_active &&
                     p_m->rejoin_active && (!p_m->rejoin_fixed) &&
                     (((uint8_t)MOTION_OP_TURN_LEFT ==
                       p_m->steps[p_m->step].op) ||
                      ((uint8_t)MOTION_OP_TURN_RIGHT ==
                       p_m->steps[p_m->step].op)) &&
                     ((!p_ctx->line_tape) || p_m->rejoin_white ||
                      ((p_m->cfg.byp_fast != 0U) &&
                       ((p_m->byp_hd_mdeg - p_m->rejoin_hd0) < 10000) &&
                       ((p_m->byp_hd_mdeg - p_m->rejoin_hd0) >
                        -10000)))) /* v20.38 */
            {
                /* v20.27: stop at the FIRST tape the line sensors meet after
                 * they have swept off it - no minimum angle.  2026-10-30
                 * 22:00 log: the 45-deg gate (in corrected degrees) let the
                 * sensors cross the line before arming, and the car ended
                 * ~80 deg off the line.                                  */
                int32_t turned = p_m->byp_hd_mdeg - p_m->rejoin_hd0;
                turned         = (turned < 0) ? -turned : turned;
                if (!p_ctx->line_tape)
                {
                    p_m->rejoin_white = true; /* sensors off the tape */
                }
                else if ((!p_m->rejoin_white) && (turned < 10000) &&
                         (p_m->cfg.byp_fast != 0U))
                {
                    /* v20.38: still on the tape as the spin starts = met the
                     * line at a shallow angle; the line follower takes that
                     * (a spin would sweep off and on again only at 180). */
                    enter_follow(p_m, p_out);
                    verify_start(p_m);
                    p_out->log = "on the line at a shallow angle - following";
                }
                else
                {
                    enter_follow(p_m,
                                 p_out); /* line under the sensors: follow it */
                    verify_start(p_m);
                    p_out->log = "line found while turning onto it - following";
                }
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->seq_active &&
                     p_m->trap_return && (!p_m->escape_leg) &&
                     (p_ctx->line_tape != p_m->trap_tape_on) &&
                     ((!p_ctx->line_tape) || (!odo_return_gate(p_m))))
            {
                /* 2026-11-11: say where tape was met but not accepted */
                p_m->trap_tape_on = p_ctx->line_tape;
                if (p_ctx->line_tape)
                {
                    /* Cast: widening, int8_t always fits int32_t. */
                    p_out->log =
                        ((int32_t)p_m->byp_dir * (p_m->byp_x_um / 1000) > 0)
                            ? "return: tape crossed before the window (other "
                              "tape on the bypass side) - ignored"
                            : "return: tape crossed beyond the window - "
                              "ignored";
                }
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->seq_active &&
                     p_ctx->line_tape && p_m->search_final_leg &&
                     (p_m->escape_leg
                          ? p_m->escape_white
                          : (p_m->trap_return ? odo_return_gate(p_m)
                                              : odo_near_line(p_m))))
            {
                if (p_m->escape_leg || p_m->trap_return)
                {
                    p_m->byp_time_ms =
                        p_ctx->now_ms -
                        p_m->byp_t0_ms; /* v20.40: time to OUR line */
                    p_m->byp_time_new = true;
                }
                p_m->trap_return = false;
                p_m->return_leg  = false;
                rejoin_line(p_m, p_out, true);
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_OBSTACLE_BYPASS == p_m->nav) && p_m->seq_active &&
                     p_ctx->line_tape && (BYP_LINE == p_m->byp_phase) &&
                     (!p_m->tape_in_turn) && odo_near_line(p_m))
            {
                p_m->tape_in_turn =
                    true; /* line reached while passing / turning */
                p_out->log = "line seen while passing - will turn back onto it";
            }
            /* Cast: recovery_ms is CAR_LINE_RECOVERY_MS, a positive constant,
             * fits uint32_t. */
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_LINE_RECOVERY == p_m->nav) &&
                     ((p_ctx->now_ms - p_m->recovery_start_ms) >
                      (uint32_t)p_m->cfg.recovery_ms))
            {
                /* Cast: constant fits car_fault_t. */
                enter_fault(p_m, p_out, FAULT_LINE_RECOVERY_TMO, false,
                            "line recovery timeout");
            }
            /* Cast: wrap-safe time compare; the unsigned ms difference read as
             * signed. */
            else if ((MISSION_OPERATIONAL == p_m->mission) && p_m->dwelling &&
                     p_m->seq_active &&
                     ((int32_t)(p_ctx->now_ms - p_m->dwell_until_ms) >= 0))
            {
                p_m->dwelling = false;
                advance_seq(p_m, p_out, p_ctx);
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     p_m->junction_recovery && (NAV_LINE_RECOVERY == p_m->nav))
            {
                junction_recovery_tick(p_m, p_out, p_ctx);
            }
            else if (p_m->barcode_reversing)
            {
                if (!p_m->waiting_stop &&
                    ((p_ctx->now_ms - p_m->barcode_start_ms) >=
                     p_m->cfg.barcode_reverse_ms))
                {
                    stop_and_wait(p_m, p_out);
                }
            }
            else if ((MISSION_OPERATIONAL == p_m->mission) &&
                     (NAV_BARCODE_PROCESSING == p_m->nav) &&
                     ((p_ctx->now_ms - p_m->barcode_start_ms) >
                      CAR_BARCODE_CAPTURE_MAX_MS))
            {
                p_m->nav = NAV_LINE_FOLLOWING;
                if (scan_slowdown(p_m))
                {
                    follow_at(p_m, p_out, p_m->cfg.cruise);
                }
                p_out->log = "barcode scan expired - resume cruise";
            }
            else
            {
                /* nothing due */
            }
            break;
    }
}

/*** end of file ***/
