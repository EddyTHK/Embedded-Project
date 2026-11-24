/** @file motion_ctrl.h
 *
 * @brief Closed-loop motion control (Buddy 2) - pure logic, host-testable.
 *
 * Implements the approved Buddy 2 statechart: IDLE, STRAIGHT, TURNING,
 * STOPPING, COMPLETE, FAULT, plus continuous line following.  Each 10 ms the
 * task feeds encoder counts and gets two signed PWM duties back.
 *
 * Integer only (Cortex-M0+ has no FPU).  Units: mm, mm/s, PWM counts.
 */
#ifndef MOTION_CTRL_H
#define MOTION_CTRL_H

#include <stdint.h>
#include <stdbool.h>
#include "car_types.h"

typedef struct
{
    int32_t wheel_diameter_mm;
    int32_t track_mm;
    int32_t counts_per_rev;
    int32_t pwm_top;
    int32_t accel_mm_s2;
    int32_t min_speed_mm_s;
    int32_t ff_q8;
    int32_t ff_offset;
    int32_t kp_q8;
    int32_t ki_q8;
    int32_t k_straight;
    int32_t stall_duty_pct;
    int32_t stall_speed_mm_s;
    int32_t stall_ms;
    int32_t bend_speed_mm_s;  /* line following only; 0 disables bend cap */
    int32_t bend_release_ms;  /* straight interval before cruise resumes */
    int32_t turn_scale_l_pct; /* v20.22: wheel travel per turn, % (0 = 100) */
    int32_t turn_scale_r_pct;
} motion_cfg_t;

typedef struct
{
    int32_t integ;   /* speed error * milliseconds, mm * 1000   */
    int32_t speed;   /* filtered measured speed, mm/s           */
    int32_t target;  /* ramped target speed, mm/s               */
    int32_t dist_q8; /* signed distance since command, mm Q8    */
    int32_t stall_ms;
    int32_t stuck_ms; /* wanted to move but not moving (climb boost) */
    int32_t wrong_ms; /* time moving against the drive           */
    int32_t duty;     /* last output                             */
} wheel_t;

typedef struct
{
    motion_cfg_t   cfg;
    int32_t        mm_per_count_q16;
    motion_state_t state;
    motion_op_t    op;
    uint8_t        seq;
    int32_t        cruise;    /* commanded speed, mm/s           */
    int32_t        cmd_steer; /* v20.30 MOTION_OP_STEER: +left, mm/s */
    int32_t        goal_q8;   /* |distance| per wheel to finish  */
    int32_t        elapsed_ms;
    int32_t        timeout_ms;
    int32_t        stop_ms;           /* time spent nearly stopped       */
    int32_t        bend_remaining_ms; /* line-follow speed-cap hold time */
    wheel_t        w[2];              /* 0 = left, 1 = right             */
    /* Sum of absolute wheel increments in Q8 equals their mean in Q9.
     * This preserves half-Q8 increments without adding a remainder field. */
    uint32_t odometer_mm_q9; /* mean absolute wheel travel, Q9 */
    uint8_t  faults; /* bit0 stall L, bit1 stall R, bit2 enc L, bit3 enc R */
    bool     complete_evt; /* set for one step on completion  */
    bool     latched_estop;
} motion_ctrl_t;

typedef struct
{
    int32_t dt_ms;
    int32_t d_counts[2];     /* encoder counts since last step          */
    int32_t steer_mm_s;      /* line-follow correction, + = turn left   */
    uint8_t enc_faults;      /* bit2/bit3 from the task's error counters */
    bool    fast_bend_entry; /* allow faster inside-wheel deceleration */
} motion_in_t;

#define MOTION_WHEEL_L (0)
#define MOTION_WHEEL_R (1)

void motion_ctrl_init(motion_ctrl_t * p_m, motion_cfg_t const * p_cfg);
void motion_ctrl_command(motion_ctrl_t * p_m, motion_cmd_msg_t cmd);
void motion_ctrl_step(motion_ctrl_t * p_m, motion_in_t const * p_in,
                      int32_t duty_out[2]);
void motion_ctrl_clear_fault(motion_ctrl_t * p_m);

#endif /* MOTION_CTRL_H */

/*** end of file ***/
