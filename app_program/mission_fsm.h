/** @file mission_fsm.h
 *
 * @brief Mission Controller statechart (pure logic, host-testable).
 *
 * Implements the approved system statechart: INITIALISING -> READY ->
 * OPERATIONAL {LINE_FOLLOWING, BARCODE_PROCESSING, EXECUTE_NAVIGATION,
 * LINE_RECOVERY, OBSTACLE_DETECTED, OBSTACLE_SCANNING, BYPASS_PLANNING,
 * OBSTACLE_BYPASS} with PAUSED, SAFE_STOP, FAULT, MISSION_COMPLETE, STOPPED.
 *
 * The controller only ever REQUESTS motion (motion_cmd_msg_t to Buddy 2)
 * and scans (to Buddy 5); it never touches hardware.  Multi-step manoeuvres
 * (turn at a junction, obstacle bypass, line search) are executed as a
 * sequence of motion commands, each started when Buddy 2 reports the
 * previous one complete (matching sequence number).
 */
#ifndef MISSION_FSM_H
#define MISSION_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "car_status.h"

#define MISSION_MAX_STEPS        (8U)
#define MISSION_MAX_OUT_CMDS     (2U)
#define MISSION_BARCODE_CAPACITY (5U)

#define DEPTH_NONE     (0U) /* no bypass yet                          */
#define DEPTH_MEASURED (1U) /* front from scan, back from side readings */
#define DEPTH_UPPER    (2U) /* never seen beside: shorter than this     */
#define DEPTH_UNKNOWN  (3U) /* never seen, no useful bound              */

typedef struct
{
    int32_t cruise;
    int32_t turn_speed;
    int32_t search_speed;
    int32_t junction_to_axle_mm; /* creep after stopping at a junction */
    int32_t recovery_ms;
    int32_t sweep_deg;
    int32_t max_retries;
    bool    require_all_sensors;
    char    finish_symbol;       /* 0 = none */
    int32_t junction_dwell_ms;   /* pause at the junction before turning */
    int32_t junction_search_mm;  /* legacy setting; never turn by distance */
    int32_t junction_late_mm;    /* junction passed just before decode   */
    int32_t barcode_speed;       /* follow speed while reading; 0 = cruise */
    uint8_t byp_scans;           /* v20.26: 0 = single look after a side-step;
                                  * N = full scan after each side-step and
                                  * N stop-and-scan legs early in the pass */
    uint8_t  byp_fast;           /* v20.30: 1 = continuous S-curve bypass */
    int32_t  byp_fast_speed;     /* v20.30: mm/s along the curve          */
    uint32_t barcode_reverse_ms; /* reverse before scanning; 0 starts scanning
                                    directly */
} mission_cfg_t;

typedef struct
{
    uint8_t  op; /* motion_op_t */
    uint16_t speed;
    uint16_t arg;
} mission_step_t;

typedef enum
{
    AFTER_SEQ_RECOVER = 0, /* look for the line                 */
    AFTER_SEQ_SCAN,        /* rescan an obstacle                */
    AFTER_SEQ_STOPPED,     /* mission complete                  */
    AFTER_SEQ_FOLLOW,      /* resume line following             */
    AFTER_SEQ_LOOK,        /* bypass: stop, look ahead, decide  */
    AFTER_SEQ_PASS_END,    /* bypass: pass leg ran out          */
    AFTER_SEQ_PASS_SCAN,   /* v20.26: short pass leg, then scan */
    AFTER_SEQ_FAST_GO,     /* v20.34: start spin done -> follow the curve */
    AFTER_SEQ_TRAP_BACK    /* v20.55: trapezium - facing the line, drive back */
} after_seq_t;

/** Extra context the task supplies with every event. */
typedef struct
{
    uint32_t    now_ms;
    bool        line_visible;
    bool        line_tape;       /* a line sensor sees tape right now */
    uint16_t    obstacle_now_cm; /* live ultrasonic reading (511 = none) */
    uint8_t     obstacle_seq;    /* v21.08: changes with every new ping  */
    uint8_t     line_ir;         /* actual left/right black bits, 0..3 */
    uint32_t    distance_mm;
    car_fault_t faults;          /* current shared fault mask         */
    int16_t     bypass_shift_mm; /* from the obstacle profile         */
    uint16_t    obstacle_closest_cm;
    uint8_t     obstacle_width_cm;
    int16_t obstacle_yaw_deg;  /* v20.85: turn this (+ left) to face the box */
    int32_t enc_l;             /* raw wheel encoder counts (v20.21)  */
    int16_t obstacle_est_l_mm; /* v20.34 scan's estimated box edges   */
    int16_t obstacle_est_r_mm; /*        (+ = left of the car centre) */
    int32_t enc_r;
} mission_ctx_t;

typedef struct
{
    motion_cmd_msg_t cmd[MISSION_MAX_OUT_CMDS];
    uint32_t         n_cmd;
    bool             scan_req;
    bool             look_req; /* bypass: ping straight ahead once  */
    bool             aim_req;  /* bypass: point the sensor sideways */
    uint8_t          aim_deg;
    bool             scan_retry_allowed;
    car_fault_t      set_faults;   /* bits to raise in g_sys_status     */
    car_fault_t      clear_faults; /* bits cleared by a deliberate reset */
    const char *     log;          /* short description of a transition */
} mission_out_t;

/* One queued barcode instruction (CR1: 3 + 7 bits in 16). */
typedef struct
{
    uint16_t cmd    : 3; /* nav_cmd_t, 5 values                    */
    uint16_t symbol : 7; /* ASCII barcode letter ('A'..'Z'), 7 bits */
} mission_barcode_t;

_Static_assert(sizeof(mission_barcode_t) == 2U, "barcode entry is 16 bits");
_Static_assert(NAV_CMD_COUNT <= 8U, "nav_cmd_t fits the 3-bit cmd field");

typedef struct
{
    mission_cfg_t   cfg;
    mission_state_t mission;
    nav_state_t     nav;
    nav_state_t     paused_nav;
    uint8_t         seq; /* last motion command sequence      */
    /* step sequence in progress */
    mission_step_t steps[MISSION_MAX_STEPS];
    uint32_t       n_steps;
    uint32_t       step;
    bool           seq_active;
    after_seq_t    after;
    /* recovery */
    uint32_t recovery_start_ms;
    uint32_t search_stage;
    bool     junction_recovery; /* fresh tape required after barcode turn */
    bool     junction_tape_seen;
    bool     junction_contact;
    uint32_t junction_contact_ms;
    uint32_t junction_follow_mm;
    uint32_t right_turn_start_mm;
    bool     right_turn_clear; /* incoming tape left during right pivot */
    int8_t   realign_turn;     /* +1 left, -1 right, 0 none         */
    bool     search_final_leg; /* last bypass leg: stop on LINE_FOUND */
    bool     tape_in_turn;     /* tape seen while turning back to the line */
    int32_t  plan_shift_mm;    /* last bypass plan (diagnostic print)  */
    int32_t  plan_pass_mm;
    /* step-by-step bypass (v20.5): stop after each move, look, decide */
    uint8_t  byp_phase; /* BYP_* in mission_fsm.c               */
    int8_t   byp_dir;   /* +1 bypass left, -1 bypass right      */
    uint8_t  byp_tries;
    uint8_t  byp_close_tries;
    bool     waiting_look;
    bool     waiting_scan;    /* v20.26 full scan requested mid-bypass */
    uint8_t  pass_scans_left; /* v20.26 scans still due early in the pass */
    int32_t  byp_shift_mm;    /* total side-step so far               */
    uint32_t pass_start_mm;   /* odometer at the start of the pass    */
    bool     pass_seen;       /* box seen beside the car              */
    uint32_t pass_seen_mm;    /* along-track the sensor must reach (box seen) */
    int32_t  byp_need_mm;     /* planned along-track pass from the scan */
    int32_t  byp_along_mm;    /* along-track covered in earlier passes  */
    /* v20.17 obstacle depth (size along the line), along-track from the
     * sensor's position when the bypass started                          */
    int32_t byp_front_mm; /* box front (scan closest distance)     */
    int32_t byp_back_mm;  /* furthest box back seen while passing  */
    int32_t byp_edge_mm;  /* box edge, car centre line, bypass side */
    int32_t byp_depth_mm;
    uint8_t byp_depth_kind; /* DEPTH_*                               */
    bool    byp_depth_new;  /* result ready to print                 */
    /* v20.21 dead reckoning from the wheel encoders since the bypass began:
     * axle position relative to where it stopped for the obstacle.       */
    int32_t  byp_x_um;    /* sideways off the line, + = left       */
    int32_t  byp_y_um;    /* along the line, + = forward           */
    int32_t  byp_hd_mdeg; /* heading, millidegrees, + = left       */
    int32_t  byp_prev_l;
    int32_t  byp_prev_r;
    uint32_t byp_odo_um; /* total wheel travel (encoder check)    */
    bool     byp_odo_on;
    bool     rejoin_active; /* v20.24 turning onto the line          */
    int32_t  rejoin_hd0;    /* heading when that turn began          */
    bool     rejoin_white;  /* v20.27 sensors left the tape in that turn */
    bool     rejoin_fixed;  /* v20.47 (unused since v20.50)          */
    uint8_t
        rejoin_cross; /* v20.50 step index of 'cross the tape', 0xFF = none */
    /* v20.30 fast (continuous) bypass */
    bool     odo_arc;   /* dead reckoning uses the rolling-curve track */
    int32_t  fast_s_mm; /* side offset of the path               */
    int32_t  fast_depth_mm;
    int32_t  fp_x[5]; /* path points, line frame, mm           */
    int32_t  fp_y[5];
    uint8_t  fp_k;      /* current segment                       */
    bool     fast_live; /* end of the box seen by the side sensor */
    uint8_t  fast_sightings;
    uint8_t  fast_bumps;
    int32_t  fast_edge_mm; /* v20.34 box edge on the bypass side, line frame */
    uint32_t fast_fix_log_mm; /* last along-position a fix was logged  */
    /* v20.39: after rejoining, check it is OUR (straight) line, not one of
     * the mat's curve tiles beside it.                                  */
    bool     verify_active;
    bool     verify_h_set;
    int8_t   verify_dir; /* side the bypass went (+1 = left)      */
    uint8_t  verify_tries;
    int32_t  verify_h0; /* heading once settled on the tape      */
    uint32_t verify_odo0;
    bool     escape_leg;   /* driving off a wrong tape to the line  */
    int32_t  trap_y3_mm;   /* v20.55 trapezium: turn back here (along) */
    uint8_t  trap_stage;   /* v20.55 trapezium leg                  */
    bool     escape_white; /* ... and the sensors have left it      */
    bool     return_leg;   /* v20.55 the drive back after passing   */
    bool     trap_return;  /* v20.63: return_leg of the trapezium */
    bool trap_tape_on; /* 2026-11-11: tape under the sensors on the return (log
                          edge) */
    uint32_t trap_ret_odo_um; /* 2026-11-11: odometer when the return diagonal
                                 began */
    bool side_watch; /* 2026-11-11: sensor turned to the box while passing it */
    bool side_seen;  /* box side echoed at least once                      */
    uint8_t  side_lost_n; /* consecutive far readings after it was seen */
    uint8_t  side_ext; /* extra runs because the box was still beside the car */
    uint16_t side_min_cm; /* closest side echo while passing */
    bool
        unseen_done; /* v20.98: extra run done because the box was never seen */
    uint8_t  spin_chk; /* v20.98: spin-backs undone because the box was close */
    uint32_t side_seen_um; /* odometer when the box side was first seen */
    int32_t
        side_last_y; /* v21.08: along position (axle) at the last side echo */
    uint16_t side_last_cm; /* v21.08: that echo's distance */
    uint8_t
        side_none_n;   /* v21.08: new pings with no echo, box never seen yet  */
    uint8_t side_seq;  /* v21.08: last ping counted                           */
    bool    side_keep; /* v21.08: re-entering alongside: keep what was seen   */
    bool    probe_on;  /* 2026-11-20: side probe running on the diagonal out */
    bool probe_armed;  /* first fresh ping seen                              */
    bool probe_switched; /* already switched sides once (no second probe) */
    uint8_t probe_seq;  /* last ping counted                                  */
    uint8_t probe_hits; /* face echoes before the switch point                */
    uint8_t probe_judge_n; /* pings taken at/after the switch point */
    uint8_t probe_judge_hits;
    uint8_t lbw_stage; /* 21:39 look both ways: 1 turn L, 2 creep L, 3 back, 4
                          turn R, 5 creep R, 6 back */
    uint8_t  lbw_hits;
    uint8_t  lbw_miss;
    uint8_t  lbw_seq;
    bool     lbw_armed;
    bool     lbw_still; /* reached the limit while the face still echoed */
    int32_t  lbw_last;  /* sensor sideways (units) at the last face echo     */
    int8_t   lbw_first; /* side looked first (+1 left, -1 right)              */
    int32_t  lbw_end_l; /* FIRST side's end found (units), -1 = no face there */
    bool     lbw_still_l;
    int32_t  lbw_limit;
    uint32_t lbw_odo0;
    uint8_t  near_seq; /* 21:20: last ping counted by the level check        */
    uint8_t  near_n;   /* close pings in a row while following               */
    uint8_t
        peek_stage; /* 20:30 peek: 1 turn L, 2 listen L, 3 turn R, 4 listen R */
    uint8_t  peek_n;
    uint8_t  peek_hits;
    uint8_t  peek_seq;
    bool     peek_armed;
    bool     peek_hit_l; /* face heard on the left turn */
    uint32_t peek_t0_ms;
    uint32_t probe_odo0; /* odometer when the probe diagonal began */
    int32_t
         probe_end_lat; /* sensor sideways position (units) at the last echo  */
    bool acq_active;    /* v20.69: after the rejoin, line not confirmed yet */
    bool acq_sweep;     /* v20.69: sweeping for the tape after the rejoin */
    uint32_t acq_d0_mm; /* v20.69: distance when following began */
    int8_t   acq_side;  /* v20.69: side the bypass was on (+1 left) */
    uint8_t rejoin_seek; /* v20.70: step index of the spin that stops on tape */
    uint32_t byp_t0_ms;  /* obstacle detected                     */
    uint32_t byp_time_ms; /* detection -> line found again         */
    bool     byp_time_new;
    uint16_t pass_min_cm; /* nearest side reading                 */
    uint8_t  close_run;   /* too-close readings in a row          */
    bool     trend_set;   /* v20.22 side-gap trend while passing   */
    int32_t  trend_along;
    int32_t  trend_lat;
    int32_t  trend_now_along;
    int32_t  trend_now_lat;
    int8_t   drift_deg; /* last measured drift towards the box   */
    /* barcode -> junction */
    uint32_t          barcode_start_ms;
    bool              barcode_reversing;
    mission_barcode_t barcode_queue[MISSION_BARCODE_CAPACITY];
    uint8_t           barcode_head;
    uint8_t           barcode_count;
    mission_barcode_t
             active_barcode; /* command removed for the current junction */
    bool     dwelling;       /* paused between sequence steps          */
    uint32_t dwell_until_ms;
    /* obstacle */
    uint32_t retries;
    uint32_t last_scan_mm;
    uint32_t stop_seq; /* seq of the STOP we wait for       */
    bool     waiting_stop;
} mission_fsm_t;

/* Callers advance by at most one queue length, so wrapping needs one subtract.
 */
static inline uint8_t
mission_barcode_index (mission_fsm_t const * p_m, uint32_t offset)
{
    uint32_t index = p_m->barcode_head + offset;
    /* Cast: head < capacity and offset <= capacity, so the index is 0..4 and
     * fits uint8_t. */
    return (uint8_t)((index < MISSION_BARCODE_CAPACITY)
                         ? index
                         : index - MISSION_BARCODE_CAPACITY);
}

void mission_init(mission_fsm_t * p_m, mission_cfg_t const * p_cfg);
void mission_step(mission_fsm_t * p_m, car_evt_t evt,
                  mission_ctx_t const * p_ctx, mission_out_t * p_out);

#endif /* MISSION_FSM_H */

/*** end of file ***/
