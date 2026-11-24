/** @file motion_task.c
 *
 * @brief Buddy 2 hardware glue: encoder ISRs, motor PWM, 10 ms control loop.
 *
 * Robo Pico motor driver truth table (datasheet Table 3, VERIFIED):
 *   A=PWM, B=0 -> forward;  A=0, B=PWM -> reverse;  A=0, B=0 -> brake.
 * Encoders: quadrature on both edges of A and B, decoded in the shared
 * GPIO ISR (drv_gpio.c).  The ISR is the only writer of g_enc_l / g_enc_r.
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_pins.h"
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "drv_gpio.h"
#include "quad.h"
#include "motion_ctrl.h"
#include "motion_task.h"

#define ENC_ERR_WINDOW_MS (1000)

static motion_ctrl_t g_ctrl;

bool
motion_init (void)
{
    /* Cast: constant fits int32_t. */
    motion_cfg_t cfg = { .wheel_diameter_mm = CAR_WHEEL_DIAMETER_MM,
                         .track_mm          = CAR_TRACK_MM,
                         .turn_scale_l_pct  = CAR_TURN_SCALE_L_PCT,
                         .turn_scale_r_pct  = CAR_TURN_SCALE_R_PCT,
                         .counts_per_rev    = CAR_ENC_COUNTS_PER_REV,
                         .pwm_top           = (int32_t)CAR_PWM_TOP,
                         .accel_mm_s2       = CAR_ACCEL_MM_S2,
                         .min_speed_mm_s    = CAR_MIN_MOVE_MM_S,
                         .ff_q8             = CAR_FF_Q8,
                         .ff_offset         = CAR_FF_OFFSET,
                         .kp_q8             = CAR_KP_Q8,
                         .ki_q8             = CAR_KI_Q8,
                         .k_straight        = CAR_KSTRAIGHT,
                         .stall_duty_pct    = CAR_STALL_DUTY_PCT,
                         .stall_speed_mm_s  = CAR_STALL_SPEED_MM_S,
                         .stall_ms          = CAR_STALL_MS,
                         .bend_speed_mm_s   = CAR_LINE_BEND_MM_S,
                         .bend_release_ms   = CAR_LINE_BEND_RELEASE_MS };
    motion_ctrl_init(&g_ctrl, &cfg);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[motion] motor map: swap=%d invert L/R=%d/%d\n",
              CAR_SWAP_MOTORS, CAR_MOTOR_L_INVERT, CAR_MOTOR_R_INVERT);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[motion] profile=BEND3 cruise=%d bend=%d release=%dms "
                    "feedback=PI\n",
              CAR_CRUISE_MM_S, CAR_LINE_BEND_MM_S, CAR_LINE_BEND_RELEASE_MS);

    return (drv_motion_init());
}

/* ---------------- Status publication ------------------------------------ */
static void
publish_word (void)
{
    /* Cast: every motion_state_t value fits uint32_t. */
    uint32_t w_val =
        (((uint32_t)g_ctrl.w[0].speed & MW_SPEED_MASK) << MW_SPEED_L_SHIFT) |
        (((uint32_t)g_ctrl.w[1].speed & MW_SPEED_MASK) << MW_SPEED_R_SHIFT) |
        ((uint32_t)g_ctrl.state << MW_STATE_SHIFT);

    car_atomic_write(&g_motion_word, w_val);
    car_atomic_write(&g_distance_mm, g_ctrl.odometer_mm_q9 / 512U);
    /* Cast: every motion_state_t value fits uint32_t. */
    car_atomic_write_field(&g_sys_status, SYS_MOTION_MASK, SYS_MOTION_SHIFT,
                           (uint32_t)g_ctrl.state);
}

static void
report (bool b_complete)
{
    motion_status_msg_t msg = { 0 };
    int32_t             avg = (g_ctrl.w[0].speed + g_ctrl.w[1].speed) / 2;

    /* Cast: every motion_state_t value fits uint32_t. */
    msg.state = (uint32_t)g_ctrl.state & 0x7U;
    /* Cast: widening to the field type, masked to the field width. */
    msg.done_seq = (uint32_t)g_ctrl.seq & 0xFU;
    msg.complete = b_complete ? 1U : 0U;
    /* Cast: widening to the field type, masked to the field width. */
    msg.faults = (uint32_t)g_ctrl.faults & 0xFU;
    /* Cast: |avg| is non-negative; masked to the 10-bit field. */
    msg.speed = (uint32_t)((avg < 0) ? -avg : avg) & 0x3FFU;
    car_post(EVT_SRC_MOTION, &msg);
}

/* ---------------- Task --------------------------------------------------- */
void
motion_task (INT stacd, void * p_exinf)
{
    int32_t        prev_l      = g_enc_l;
    int32_t        prev_r      = g_enc_r;
    uint32_t       prev_us     = hal_time_us();
    uint32_t       win_ms      = 0U;
    uint32_t       err_l0      = 0U;
    uint32_t       err_r0      = 0U;
    uint8_t        enc_flt     = 0U;
    uint8_t        last_faults = 0U;
    motion_state_t last_state  = MOTION_IDLE;

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;

    for (;;)
    {
        motion_cmd_msg_t cmd;
        motion_in_t      motion_in = { 0 };
        int32_t          duty[2];
        int32_t          now_l;
        int32_t          now_r;
        uint32_t         now_us;
        uint32_t         el_val;
        uint32_t         er_val;

        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(CAR_PERIOD_MOTION_MS);

        /* Commands (drain all; the newest wins). */
        while (CAR_MSG_BYTES == tk_rcv_mbf(g_motion_q, &cmd, TMO_POL))
        {
            motion_ctrl_command(&g_ctrl, cmd);
            if ((MOTION_OP_STOP == cmd.op) && (0xFFFU == cmd.arg))
            {
                enc_flt = 0U; /* fault reset clears encoder flags */
            }
        }
        uint32_t status = car_atomic_read(&g_sys_status);
        /* Casts: constant fits uint32_t; constant fits car_fault_t. */
        if (((status & ((uint32_t)FAULT_LIFT << SYS_FAULT_SHIFT)) != 0U) &&
            (!g_ctrl.latched_estop))
        {
            /* Buddy 2 remains the motor owner.  This latched safety bit
             * still brakes the wheels if a stop command queue is full.
             * Latch once: re-sending every 10 ms would keep restarting the
             * stop (seq, stop timer) so motion never reports COMPLETE. */
            motion_cmd_msg_t stop = { 0 };

            stop.op = MOTION_OP_EMERGENCY_STOP;
            motion_ctrl_command(&g_ctrl, stop);
        }

        /* Encoder error rate over 1 s windows. */
        motion_encoder_errors(&el_val, &er_val);
        win_ms += CAR_PERIOD_MOTION_MS;
        if (win_ms >= ENC_ERR_WINDOW_MS)
        {
            if ((el_val - err_l0) > CAR_ENC_ERR_LIMIT)
            {
                enc_flt |= 0x4U;
            }
            if ((er_val - err_r0) > CAR_ENC_ERR_LIMIT)
            {
                enc_flt |= 0x8U;
            }
            err_l0 = el_val;
            err_r0 = er_val;
            win_ms = 0U;
        }

        now_us = hal_time_us();
        now_l  = g_enc_l;
        now_r  = g_enc_r;
        /* Cast: microseconds / 1000 between two loop passes is a few ms, fits
         * int32_t. */
        motion_in.dt_ms       = (int32_t)((now_us - prev_us) / 1000U);
        motion_in.d_counts[0] = now_l - prev_l;
        motion_in.d_counts[1] = now_r - prev_r;
        /* Cast: constant fits int32_t. */
        motion_in.steer_mm_s =
            (int32_t)(car_atomic_read(&g_steer_word) & SW_STEER_MASK) -
            (int32_t)MOTION_STEER_BIAS;
        motion_in.enc_faults = enc_flt;
        /* Cast: constant fits uint32_t. */
        motion_in.fast_bend_entry =
            (((uint32_t)MISSION_OPERATIONAL << SYS_MISSION_SHIFT) |
             ((uint32_t)NAV_LINE_FOLLOWING << SYS_NAV_SHIFT)) ==
            (status & (SYS_MISSION_MASK | SYS_NAV_MASK));
        prev_us = now_us;
        prev_l  = now_l;
        prev_r  = now_r;

        motion_ctrl_step(&g_ctrl, &motion_in, duty);
        motion_raw_drive(duty[0], duty[1]);
        publish_word();

        if (g_ctrl.complete_evt || (g_ctrl.faults != last_faults) ||
            ((MOTION_FAULT == g_ctrl.state) && (last_state != MOTION_FAULT)))
        {
            report(g_ctrl.complete_evt);
            last_faults = g_ctrl.faults;
        }
        last_state = g_ctrl.state;
    }
}

/*** end of file ***/
