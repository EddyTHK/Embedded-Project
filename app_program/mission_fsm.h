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

#define MISSION_MAX_STEPS    (8U)
#define MISSION_MAX_OUT_CMDS (2U)

typedef struct
{
    int32_t cruise, turn_speed, search_speed;
    int32_t junction_to_axle_mm;     /* creep after stopping at a junction */
    int32_t recovery_ms;
    int32_t sweep_deg;
    int32_t max_retries;
    bool    require_all_sensors;
    char    finish_symbol;           /* 0 = none */
    int32_t junction_dwell_ms;       /* pause at the junction before turning */
    int32_t junction_search_mm;      /* give up waiting for a junction       */
    int32_t junction_late_mm;        /* junction passed just before decode   */
    int32_t barcode_speed;           /* follow speed while reading; 0 = cruise */
} mission_cfg_t;

typedef struct
{
    uint8_t  op;                     /* motion_op_t */
    uint16_t speed;
    uint16_t arg;
} mission_step_t;

typedef enum
{
    AFTER_SEQ_RECOVER = 0,           /* look for the line                 */
    AFTER_SEQ_SCAN,                  /* rescan an obstacle                */
    AFTER_SEQ_STOPPED,               /* mission complete                  */
    AFTER_SEQ_FOLLOW                 /* resume line following             */
} after_seq_t;

/** Extra context the task supplies with every event. */
typedef struct
{
    uint32_t now_ms;
    bool     line_visible;
    uint32_t distance_mm;
    car_fault_t faults;              /* current shared fault mask         */
    int16_t  bypass_shift_mm;        /* from the obstacle profile         */
    uint16_t obstacle_closest_cm;
    uint8_t  obstacle_width_cm;
} mission_ctx_t;

typedef struct
{
    motion_cmd_msg_t cmd[MISSION_MAX_OUT_CMDS];
    uint32_t         n_cmd;
    bool             scan_req;
    bool             scan_retry_allowed;
    car_fault_t      set_faults;     /* bits to raise in g_sys_status     */
    const char *     log;            /* short description of a transition */
} mission_out_t;

typedef struct
{
    mission_cfg_t   cfg;
    mission_state_t mission;
    nav_state_t     nav;
    nav_state_t     paused_nav;
    uint8_t         seq;             /* last motion command sequence      */
    /* step sequence in progress */
    mission_step_t  steps[MISSION_MAX_STEPS];
    uint32_t        n_steps;
    uint32_t        step;
    bool            seq_active;
    after_seq_t     after;
    /* recovery */
    uint32_t        recovery_start_ms;
    uint32_t        search_stage;
    int8_t          realign_turn;    /* +1 left, -1 right, 0 none         */
    bool            search_final_leg;/* last bypass leg: stop on LINE_FOUND */
    /* barcode -> junction */
    uint32_t        barcode_start_ms;
    bool            pending;         /* decoded command waiting for a junction */
    uint8_t         pending_cmd;     /* nav_cmd_t                              */
    uint32_t        pending_start_mm;
    bool            junction_seen;
    uint32_t        last_junction_mm;
    bool            dwelling;        /* paused between sequence steps          */
    uint32_t        dwell_until_ms;
    /* obstacle */
    uint32_t        retries;
    uint32_t        last_scan_mm;
    uint32_t        stop_seq;        /* seq of the STOP we wait for       */
    bool            waiting_stop;
} mission_fsm_t;

void mission_init(mission_fsm_t * p_m, mission_cfg_t const * p_cfg);
void mission_step(mission_fsm_t * p_m, car_evt_t evt, mission_ctx_t const * p_ctx,
                  mission_out_t * p_out);

#endif /* MISSION_FSM_H */

/*** end of file ***/