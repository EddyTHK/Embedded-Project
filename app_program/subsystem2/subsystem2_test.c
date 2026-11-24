/** @file subsystem2_test.c
 * @brief Non-actuating on-target checks; execution requires explicit hardware
 * approval.
 *
 * Built only into the test image (make TEST=1 -> APP_TEST=1). The normal
 * firmware compiles this file to nothing. The motion controller is run as
 * pure arithmetic on a local copy: no PWM, encoder or motor output is used.
 * IDs S2-U02 to S2-U09 are already used for earlier records in
 * testing/subsystem2/TEST_LOG.md, so the new checks continue after them.
 */
#include "subsystem2_test.h"
#include "subsystem2.h"
#include "../test_report.h"
#include "car_config.h"
#include "motion_ctrl.h"
#include "quad.h"

#if APP_TEST
/* Run @p steps 10 ms control steps with no wheel movement. */
static void
idle_steps (motion_ctrl_t * p_ctrl, int32_t steps, int32_t * p_duty)
{
    int32_t step;

    for (step = 0; step < steps; step++)
    {
        motion_in_t input = { 0 };

        input.dt_ms = 10;
        motion_ctrl_step(p_ctrl, &input, p_duty);
    }
}

void
subsystem2_test (void)
{
    TEST_INIT();
    quad_t               decoder;
    static motion_ctrl_t ctrl;
    motion_cfg_t         cfg       = { 0 };
    motion_cmd_msg_t     cmd       = { 0 };
    int32_t              duty[2]   = { 0, 0 };
    int32_t              count     = 0;
    static const uint8_t forward[] = { 0U, 1U, 3U, 2U, 0U };
    uint32_t             idx;

    quad_init(&decoder, 0U);
    /* Cast: result deliberately unused. */
    (void)quad_step(&decoder, 3U);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S2-U01", decoder.errors == 1U,
               "invalid quadrature transition counted");

    /* One full quadrature cycle forward is +4 counts, backward -4. */
    quad_init(&decoder, 0U);
    for (idx = 1U; idx < sizeof(forward); idx++)
    {
        count += quad_step(&decoder, forward[idx]);
    }
    {
        int32_t forward_count = count;

        for (idx = sizeof(forward) - 1U; idx > 0U; idx--)
        {
            count += quad_step(&decoder, forward[idx - 1U]);
        }
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S2-U10",
                   (4 == forward_count) && (0 == count) &&
                       (0U == decoder.errors),
                   "quadrature counts +4 forward, -4 back");
    }

    /* The same configuration as motion_task.c. */
    cfg.wheel_diameter_mm = CAR_WHEEL_DIAMETER_MM;
    cfg.track_mm          = CAR_TRACK_MM;
    cfg.turn_scale_l_pct  = CAR_TURN_SCALE_L_PCT;
    cfg.turn_scale_r_pct  = CAR_TURN_SCALE_R_PCT;
    cfg.counts_per_rev    = CAR_ENC_COUNTS_PER_REV;
    /* Cast: constant fits int32_t. */
    cfg.pwm_top          = (int32_t)CAR_PWM_TOP; /* PWM top fits int32_t */
    cfg.accel_mm_s2      = CAR_ACCEL_MM_S2;
    cfg.min_speed_mm_s   = CAR_MIN_MOVE_MM_S;
    cfg.ff_q8            = CAR_FF_Q8;
    cfg.ff_offset        = CAR_FF_OFFSET;
    cfg.kp_q8            = CAR_KP_Q8;
    cfg.ki_q8            = CAR_KI_Q8;
    cfg.k_straight       = CAR_KSTRAIGHT;
    cfg.stall_duty_pct   = CAR_STALL_DUTY_PCT;
    cfg.stall_speed_mm_s = CAR_STALL_SPEED_MM_S;
    cfg.stall_ms         = CAR_STALL_MS;
    cfg.bend_speed_mm_s  = CAR_LINE_BEND_MM_S;
    cfg.bend_release_ms  = CAR_LINE_BEND_RELEASE_MS;

    motion_ctrl_init(&ctrl, &cfg);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S2-U11", (MOTION_IDLE == ctrl.state) && !ctrl.latched_estop,
               "motion controller starts idle");

    /* A forward request ramps both wheel targets up and asks for drive. */
    cmd.op    = MOTION_OP_FORWARD;
    cmd.speed = 100U;
    cmd.arg   = 500U;
    cmd.seq   = 1U;
    motion_ctrl_command(&ctrl, cmd);
    idle_steps(&ctrl, 10, duty);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S2-U12",
               (MOTION_STRAIGHT == ctrl.state) && (ctrl.w[0].target > 0) &&
                   (ctrl.w[1].target > 0) && (duty[0] > 0) && (duty[1] > 0),
               "forward request ramps both wheels");

    /* Wheels that never turn under drive raise a stall fault. */
    idle_steps(&ctrl, 400, duty);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S2-U13",
               (MOTION_FAULT == ctrl.state) && (0U != (ctrl.faults & 3U)),
               "blocked wheels give a stall fault");

    /* Emergency stop latches zero drive until the deliberate clear. */
    motion_ctrl_init(&ctrl, &cfg);
    cmd.op  = MOTION_OP_EMERGENCY_STOP;
    cmd.seq = 2U;
    motion_ctrl_command(&ctrl, cmd);
    cmd.op    = MOTION_OP_FORWARD;
    cmd.speed = 150U;
    cmd.seq   = 3U;
    motion_ctrl_command(&ctrl, cmd);
    idle_steps(&ctrl, 20, duty);
    {
        bool b_held = ctrl.latched_estop && (0 == duty[0]) && (0 == duty[1]);

        cmd.op  = MOTION_OP_STOP;
        cmd.arg = 0xFFFU; /* the deliberate fault clear */
        motion_ctrl_command(&ctrl, cmd);
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S2-U14", b_held && !ctrl.latched_estop,
                   "emergency stop latches until the deliberate clear");
    }

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_SUMMARY("subsystem2");
}
#endif

/*** end of file ***/
