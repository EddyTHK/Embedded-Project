/** @file motion_ctrl.c
 *
 * @brief Closed-loop motion control state machine (see motion_ctrl.h).
 *
 * Per wheel: feed-forward + PI speed control on encoder speed, a trapezoid
 * speed profile (accel limit + sqrt(2*a*s) slow-down), and a straight-line
 * correction that trades speed between the wheels in proportion to their
 * distance mismatch.  Turns are on the spot with the same machinery.
 */
#include "motion_ctrl.h"

#define MS_PER_S                    (1000)
#define Q8                          (256)
#define Q16                         (65536)
#define STOPPED_MM_S                (10)
#define STOPPED_HOLD_MS             (60)
#define TIMEOUT_FACTOR              (3)
#define TIMEOUT_BASE_MS             (3000)
#define PI_NUM                      (355) /* 355/113 = pi to 7 digits */
#define PI_DEN                      (113)
#define FULL_TURN_DEG               (360)
#define MOTION_STUCK_MS             (200) /* not moving this long -> boost */
#define MOTION_STUCK_BOOST          (8)
#define BEND_INNER_DECEL_MULTIPLIER (2)
#define FAULT_STALL_L               (0x1U)
#define FAULT_STALL_R               (0x2U)
#define FAULT_ENC_MASK              (0xCU)
#define MOTION_ARG_RESET (0xFFFU) /* STOP with this arg clears faults */
#define STOP_LAG_MS      (60)     /* PROVISIONAL drivetrain response  */
#define WRONG_DIR_MS     (250)    /* moving against the drive this long */

static int32_t
iabs (int32_t v_val)
{
    return ((v_val < 0) ? -v_val : v_val);
}

static int32_t
clamp (int32_t v_val, int32_t lo_val, int32_t hi_val)
{
    return ((v_val < lo_val) ? lo_val : ((v_val > hi_val) ? hi_val : v_val));
}

static int32_t
isqrt (int32_t v_val)
{
    /* Cast: the value is clamped to >= 0 first, so it fits uint32_t. */
    uint32_t x_val = (uint32_t)((v_val < 0) ? 0 : v_val);
    uint32_t res   = 0U;
    uint32_t bit   = 1UL << 30U;

    while (bit > x_val)
    {
        bit >>= 2U;
    }
    while (bit != 0U)
    {
        if (x_val >= res + bit)
        {
            x_val -= res + bit;
            res = (res >> 1U) + bit;
        }
        else
        {
            res >>= 1U;
        }
        bit >>= 2U;
    }
    /* Cast: the square root of a value <= INT32_MAX is below 46341, fits
     * int32_t. */
    return ((int32_t)res);
}

void
motion_ctrl_init (motion_ctrl_t * p_m, motion_cfg_t const * p_cfg)
{
    int64_t num;

    *p_m     = (motion_ctrl_t){ 0 };
    p_m->cfg = *p_cfg;
    /* Cast: constant fits int64_t. */
    num = (int64_t)PI_NUM * p_cfg->wheel_diameter_mm * Q16;
    /* Cast: constant fits int64_t. */
    p_m->mm_per_count_q16 =
        (int32_t)(num / ((int64_t)PI_DEN * p_cfg->counts_per_rev));
    p_m->state = MOTION_IDLE;
    p_m->op    = MOTION_OP_STOP;
}

void
motion_ctrl_clear_fault (motion_ctrl_t * p_m)
{
    p_m->faults        = 0U;
    p_m->latched_estop = false;
    p_m->w[0].stall_ms = 0;
    p_m->w[1].stall_ms = 0;
    p_m->w[0].stuck_ms = 0;
    p_m->w[1].stuck_ms = 0;
    p_m->state         = MOTION_IDLE;
}

void
motion_ctrl_command (motion_ctrl_t * p_m, motion_cmd_msg_t cmd)
{
    /* Cast: 3-bit field, all 8 values are motion operations. */
    motion_op_t op_val = (motion_op_t)cmd.op;

    if ((MOTION_OP_STOP == op_val) && (MOTION_ARG_RESET == cmd.arg))
    {
        motion_ctrl_clear_fault(p_m);
        /* Cast: 4-bit field, fits uint8_t. */
        p_m->seq          = (uint8_t)cmd.seq;
        p_m->complete_evt = true;
        return;
    }

    /* While latched (E-stop) or faulted, only STOP / E-STOP are accepted. */
    if ((p_m->latched_estop || (MOTION_FAULT == p_m->state)) &&
        (op_val != MOTION_OP_STOP) && (op_val != MOTION_OP_EMERGENCY_STOP))
    {
        return;
    }

    p_m->op = op_val;
    /* Cast: 4-bit field, fits uint8_t. */
    p_m->seq = (uint8_t)cmd.seq;
    /* Cast: 10-bit speed field (0..1023), fits int32_t. */
    p_m->cruise            = (int32_t)cmd.speed;
    p_m->elapsed_ms        = 0;
    p_m->stop_ms           = 0;
    p_m->bend_remaining_ms = 0;
    p_m->goal_q8           = 0;
    p_m->timeout_ms        = 0;
    p_m->w[0].dist_q8      = 0;
    p_m->w[1].dist_q8      = 0;

    switch (op_val)
    {
        case MOTION_OP_FORWARD:
        case MOTION_OP_REVERSE:
            p_m->goal_q8 = (int32_t)cmd.arg * Q8; /* 0 = continuous */
            p_m->state   = MOTION_STRAIGHT;
            break;

        case MOTION_OP_FOLLOW_LINE:
            p_m->state = MOTION_STRAIGHT;
            break;

        case MOTION_OP_TURN_LEFT:
        case MOTION_OP_TURN_RIGHT:
            /* arc per wheel = angle/360 * pi * track */
            /* Casts: widening, uint32_t always fits int64_t; constant fits
             * int64_t. */
            p_m->goal_q8 =
                (int32_t)(((int64_t)cmd.arg * PI_NUM * p_m->cfg.track_mm * Q8) /
                          ((int64_t)PI_DEN * FULL_TURN_DEG));
            {
                int32_t pct = (MOTION_OP_TURN_LEFT == op_val)
                                  ? p_m->cfg.turn_scale_l_pct
                                  : p_m->cfg.turn_scale_r_pct;
                pct         = (pct <= 0) ? 100 : pct;
                /* Cast: widening, int32_t always fits int64_t. */
                p_m->goal_q8 = (int32_t)(((int64_t)p_m->goal_q8 * pct) / 100);
            }
            p_m->state = MOTION_TURNING;
            break;

        case MOTION_OP_EMERGENCY_STOP:
            p_m->latched_estop = true;
            p_m->state         = MOTION_STOPPING;
            p_m->w[0].target   = 0;
            p_m->w[1].target   = 0;
            break;

        case MOTION_OP_STEER:
            /* v20.30: continuous curve - left/right wheel = speed -/+ steer
             * (mission re-sends it every tick to follow a path).        */
            /* Cast: constant fits int32_t. */
            p_m->cmd_steer = (int32_t)cmd.arg - (int32_t)MOTION_STEER_BIAS;
            p_m->state     = MOTION_STRAIGHT;
            break;

        case MOTION_OP_STOP:
        default:
            p_m->state = MOTION_STOPPING;
            break;
    }

    if ((p_m->goal_q8 > 0) && (p_m->cruise > 0))
    {
        /* Cast: widening, int32_t always fits int64_t. */
        p_m->timeout_ms =
            (int32_t)(((int64_t)p_m->goal_q8 * MS_PER_S * TIMEOUT_FACTOR) /
                      ((int64_t)p_m->cruise * Q8)) +
            TIMEOUT_BASE_MS;
    }
}

/* Speed allowed with @p remaining_q8 mm left so the car can still stop. */
static int32_t
profile_cap (motion_ctrl_t const * p_m, int32_t remaining_q8)
{
    int32_t remaining_mm = remaining_q8 / Q8;
    int32_t cap          = isqrt(2 * p_m->cfg.accel_mm_s2 *
                                 ((remaining_mm < 0) ? 0 : remaining_mm));

    return ((cap < p_m->cfg.min_speed_mm_s) ? p_m->cfg.min_speed_mm_s : cap);
}

static void
compute_desired (motion_ctrl_t * p_m, int32_t steer, int32_t desired[2])
{
    int32_t progress_q8 =
        (iabs(p_m->w[0].dist_q8) + iabs(p_m->w[1].dist_q8)) / 2;
    int32_t mismatch = (iabs(p_m->w[0].dist_q8) - iabs(p_m->w[1].dist_q8)) / Q8;
    int32_t base     = p_m->cruise;
    int32_t sign_l   = 1;
    int32_t sign_r   = 1;
    int32_t corr     = 0;

    desired[0] = 0;
    desired[1] = 0;

    if ((p_m->state != MOTION_STRAIGHT) && (p_m->state != MOTION_TURNING))
    {
        return;
    }

    if (p_m->goal_q8 > 0)
    {
        int32_t remaining = p_m->goal_q8 - progress_q8;
        int32_t v_val     = (iabs(p_m->w[0].speed) + iabs(p_m->w[1].speed)) / 2;
        /* Distance still covered after braking starts: drivetrain lag plus
         * the decel ramp, v*lag + v^2/(2a).  Stopping this early lands the
         * manoeuvre on target instead of overshooting.                    */
        int32_t coast_q8 = ((v_val * STOP_LAG_MS * Q8) / MS_PER_S) +
                           ((v_val * v_val * Q8) / (2 * p_m->cfg.accel_mm_s2));

        if (remaining <= coast_q8)
        {
            p_m->state = MOTION_STOPPING;
            return;
        }
        base = (base < profile_cap(p_m, remaining))
                   ? base
                   : profile_cap(p_m, remaining);
    }

    if (MOTION_OP_REVERSE == p_m->op)
    {
        sign_l = -1;
        sign_r = -1;
    }
    else if (MOTION_OP_TURN_LEFT == p_m->op)
    {
        sign_l = -1;
    }
    else if (MOTION_OP_TURN_RIGHT == p_m->op)
    {
        sign_r = -1;
    }
    else
    {
        /* forward / follow */
    }

    if (MOTION_OP_STEER == p_m->op)
    {
        int32_t st_val =
            clamp(p_m->cmd_steer, -base, base); /* inner wheel >= 0 */

        desired[0] = base - st_val;
        desired[1] = base + st_val;
        return;
    }

    if (MOTION_OP_FOLLOW_LINE == p_m->op)
    {
        /* Slow the inner wheel without accelerating the outer wheel above
         * cruise. Full steering may stop the inner wheel for a tight bend;
         * forcing creep here imposes a larger minimum turn radius. */
        if (base <= 0)
        {
            return;
        }
        desired[0] = clamp(base - steer, 0, base);
        desired[1] = clamp(base + steer, 0, base);
        if ((p_m->cfg.bend_speed_mm_s > 0) &&
            ((steer != 0) || (p_m->bend_remaining_ms > 0)))
        {
            int32_t cap = clamp(p_m->cfg.bend_speed_mm_s, 0, base);
            /* Scale BOTH wheels after mixing, preserving the requested
             * ratio and keeping a zero inner-wheel target at full steering. */
            /* Cast: widening, int32_t always fits int64_t. */
            desired[0] = (int32_t)(((int64_t)desired[0] * cap) / base);
            /* Cast: widening, int32_t always fits int64_t. */
            desired[1] = (int32_t)(((int64_t)desired[1] * cap) / base);
        }
        return;
    }

    /* Wheel that is ahead slows down, the other speeds up. */
    corr       = clamp(mismatch * p_m->cfg.k_straight, -base / 2, base / 2);
    desired[0] = sign_l * (base - corr);
    desired[1] = sign_r * (base + corr);
}

static int32_t
wheel_pi (motion_ctrl_t * p_m, wheel_t * p_w, int32_t desired, int32_t dt_ms,
          bool b_fast_decel)
{
    motion_cfg_t const * p_c  = &p_m->cfg;
    int32_t              step = (p_c->accel_mm_s2 * dt_ms) / MS_PER_S;
    int32_t              err;
    int32_t              duty;
    int64_t              integ_limit;
    int64_t              accumulated;

    /* Acceleration-limited target. */
    if (p_w->target < desired)
    {
        p_w->target =
            (p_w->target + step > desired) ? desired : (p_w->target + step);
    }
    else
    {
        if (b_fast_decel)
        {
            step *= BEND_INNER_DECEL_MULTIPLIER;
        }
        p_w->target =
            (p_w->target - step < desired) ? desired : (p_w->target - step);
    }

    if ((0 == p_w->target) && (0 == desired))
    {
        p_w->integ = 0;
        return (0); /* brake */
    }

    err = p_w->target - p_w->speed;
    /* Accumulate error * milliseconds before dividing. Dividing each
     * 10 ms increment by 1000 discarded every sub-100 mm/s error. */
    /* Cast: widening, int32_t always fits int64_t. */
    integ_limit = (p_c->ki_q8 > 0)
                      ? (((int64_t)p_c->pwm_top * Q8 * MS_PER_S) / p_c->ki_q8)
                      : 0;
    if (integ_limit > INT32_MAX)
    {
        integ_limit = INT32_MAX;
    }
    /* Climb boost (2026-10-29 car log: the car sat still for ~14 s on the
     * right-side hump - the integral added only ~500 PWM counts/s, so it
     * never reached either the torque to climb or the stall threshold).
     * While a wheel is asked to move but has not moved for
     * MOTION_STUCK_MS, its integral winds up MOTION_STUCK_BOOST times
     * faster.  Normal driving is unchanged; a real blockage now reaches
     * the stall fault quickly instead of sitting silently.            */
    if ((iabs(p_w->target) > p_c->stall_speed_mm_s) &&
        (iabs(p_w->speed) < p_c->stall_speed_mm_s))
    {
        p_w->stuck_ms += dt_ms;
    }
    else
    {
        p_w->stuck_ms = 0;
    }
    /* Cast: widening, int32_t always fits int64_t. */
    accumulated =
        (int64_t)p_w->integ +
        ((int64_t)err * dt_ms *
         ((p_w->stuck_ms > MOTION_STUCK_MS) ? MOTION_STUCK_BOOST : 1));
    if (accumulated > integ_limit)
    {
        accumulated = integ_limit;
    }
    else if (accumulated < -integ_limit)
    {
        accumulated = -integ_limit;
    }
    else
    {
        /* Nothing else to do. */
    }
    /* Cast: accumulated was clamped to +-integ_limit, and integ_limit <=
     * INT32_MAX. */
    p_w->integ = (int32_t)accumulated;

    /* Cast: widening, int32_t always fits int64_t. */
    duty = ((p_c->ff_q8 * p_w->target) / Q8) + ((p_c->kp_q8 * err) / Q8) +
           (int32_t)(((int64_t)p_c->ki_q8 * p_w->integ) / (Q8 * MS_PER_S));
    duty += (p_w->target > 0) ? p_c->ff_offset
                              : ((p_w->target < 0) ? -p_c->ff_offset : 0);

    return (clamp(duty, -p_c->pwm_top, p_c->pwm_top));
}

void
motion_ctrl_step (motion_ctrl_t * p_m, motion_in_t const * p_in,
                  int32_t duty_out[2])
{
    int32_t desired[2];
    int32_t idx;
    int32_t dt_val           = (p_in->dt_ms > 0) ? p_in->dt_ms : 1;
    int32_t fast_brake_wheel = -1;

    p_m->complete_evt = false;

    /* 1. Measurement: distance and filtered speed per wheel. */
    for (idx = 0; idx < 2; idx++)
    {
        /* Cast: widening, int32_t always fits int64_t. */
        int32_t d_q8 =
            (int32_t)(((int64_t)p_in->d_counts[idx] * p_m->mm_per_count_q16) /
                      Q8);
        int32_t inst = (d_q8 * MS_PER_S) / (dt_val * Q8);

        p_m->w[idx].dist_q8 += d_q8;
        /* Low-pass, rounded toward the new value so it settles at exactly
         * 0 when stopped (plain /2 truncation left a stuck -1/+1).        */
        p_m->w[idx].speed +=
            (inst - p_m->w[idx].speed + ((inst > p_m->w[idx].speed) ? 1 : -1)) /
            2;
        /* Cast: iabs() is never negative, so it fits uint32_t. */
        p_m->odometer_mm_q9 += (uint32_t)iabs(d_q8);
    }

    /* 2. Encoder faults reported by the task (invalid-transition rate). */
    if ((p_in->enc_faults & FAULT_ENC_MASK) != 0U)
    {
        /* Cast: masked to the 4 motion fault bits, fits uint8_t. */
        p_m->faults |= (uint8_t)(p_in->enc_faults & FAULT_ENC_MASK);
        p_m->state = MOTION_FAULT;
    }

    /* Keep bend speed through brief all-white/zero-steer gaps. This is
     * steering-request history, not a claim to recognise the full track. */
    if ((MOTION_OP_FOLLOW_LINE == p_m->op) && (MOTION_STRAIGHT == p_m->state) &&
        (p_m->cfg.bend_speed_mm_s > 0))
    {
        if (p_in->steer_mm_s != 0)
        {
            p_m->bend_remaining_ms =
                (p_m->cfg.bend_release_ms > 0) ? p_m->cfg.bend_release_ms : 0;
            /* While the outer wheel is slowing to the bend cap, let the
             * inner wheel slow sooner so the car starts turning right away. */
            int32_t inner =
                (p_in->steer_mm_s > 0) ? MOTION_WHEEL_L : MOTION_WHEEL_R;
            if (p_in->fast_bend_entry &&
                (p_m->w[1 - inner].target > p_m->cfg.bend_speed_mm_s))
            {
                fast_brake_wheel = inner;
            }
        }
        else
        {
            p_m->bend_remaining_ms = (p_m->bend_remaining_ms > dt_val)
                                         ? p_m->bend_remaining_ms - dt_val
                                         : 0;
        }
    }
    else
    {
        p_m->bend_remaining_ms = 0;
    }

    /* 3. Desired speeds from the active manoeuvre. */
    compute_desired(p_m, p_in->steer_mm_s, desired);

    if ((MOTION_FAULT == p_m->state) || (MOTION_IDLE == p_m->state) ||
        (MOTION_COMPLETE == p_m->state) || p_m->latched_estop)
    {
        desired[0]       = 0;
        desired[1]       = 0;
        p_m->w[0].target = 0; /* immediate brake */
        p_m->w[1].target = 0;
    }

    /* 4. Speed control. */
    for (idx = 0; idx < 2; idx++)
    {
        p_m->w[idx].duty = wheel_pi(p_m, &p_m->w[idx], desired[idx], dt_val,
                                    idx == fast_brake_wheel);
        duty_out[idx]    = p_m->w[idx].duty;
    }

    /* 5. Stall: high duty but no movement for stall_ms.
     *    Wrong direction: the wheel moves against its drive (motor or
     *    encoder wired backwards) - without this check the PI loop would
     *    push ever harder and the car would run away at full speed.       */
    for (idx = 0; idx < 2; idx++)
    {
        bool b_high  = iabs(p_m->w[idx].duty) >
                       ((p_m->cfg.pwm_top * p_m->cfg.stall_duty_pct) / 100);
        bool b_slow  = iabs(p_m->w[idx].speed) < p_m->cfg.stall_speed_mm_s;
        bool b_wrong = ((p_m->w[idx].duty > 0) &&
                        (p_m->w[idx].speed < -p_m->cfg.stall_speed_mm_s)) ||
                       ((p_m->w[idx].duty < 0) &&
                        (p_m->w[idx].speed > p_m->cfg.stall_speed_mm_s));

        p_m->w[idx].stall_ms =
            (b_high && b_slow) ? (p_m->w[idx].stall_ms + dt_val) : 0;
        if (p_m->w[idx].stall_ms > p_m->cfg.stall_ms)
        {
            p_m->faults |= (0 == idx) ? FAULT_STALL_L : FAULT_STALL_R;
            p_m->state = MOTION_FAULT;
        }
        p_m->w[idx].wrong_ms = b_wrong ? (p_m->w[idx].wrong_ms + dt_val) : 0;
        if (p_m->w[idx].wrong_ms > WRONG_DIR_MS)
        {
            p_m->faults |= (0 == idx) ? 0x4U : 0x8U; /* encoder fault L / R */
            p_m->state = MOTION_FAULT;
        }
    }

    /* 6. Timeout for finite moves (reported as a stall on both wheels). */
    p_m->elapsed_ms += dt_val;
    if ((p_m->timeout_ms > 0) && (p_m->elapsed_ms > p_m->timeout_ms) &&
        ((MOTION_STRAIGHT == p_m->state) || (MOTION_TURNING == p_m->state)))
    {
        p_m->faults |= FAULT_STALL_L | FAULT_STALL_R;
        p_m->state = MOTION_FAULT;
    }

    if (MOTION_FAULT == p_m->state)
    {
        duty_out[0]    = 0;
        duty_out[1]    = 0;
        p_m->w[0].duty = 0;
        p_m->w[1].duty = 0;
    }

    /* 7. STOPPING -> COMPLETE -> IDLE. */
    if (MOTION_STOPPING == p_m->state)
    {
        bool b_stopped = (iabs(p_m->w[0].speed) < STOPPED_MM_S) &&
                         (iabs(p_m->w[1].speed) < STOPPED_MM_S) &&
                         (0 == p_m->w[0].target) && (0 == p_m->w[1].target);

        p_m->stop_ms = b_stopped ? (p_m->stop_ms + dt_val) : 0;
        if (p_m->stop_ms >= STOPPED_HOLD_MS)
        {
            p_m->state        = MOTION_COMPLETE;
            p_m->complete_evt = true;
        }
    }
    else if (MOTION_COMPLETE == p_m->state)
    {
        p_m->state = MOTION_IDLE;
    }
    else
    {
        /* other states persist */
    }
}

/*** end of file ***/
