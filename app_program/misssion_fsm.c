/** @file mission_fsm.c
 *
 * @brief Mission Controller statechart (see mission_fsm.h).
 */
#include "mission_fsm.h"

#define SEQ_MASK              (0xFU)
#define RESET_ARG             (0xFFFU)      /* STOP + this arg clears motion faults */
#define DEG_90                (90U)
#define DEG_180               (180U)
#define SEARCH_CREEP_MM       (80U)
#define SEARCH_MAX_DEG        (180U)
#define REVERSE_RETRY_MM      (100U)
#define RESCAN_WINDOW_MM      (300U)
#define BARCODE_TIMEOUT_MS    (3000U)
#define BYPASS_MIN_SHIFT_MM   (100)
#define BYPASS_MAX_SHIFT_MM   (600)
#define BYPASS_MIN_DEPTH_MM   (150)
#define BYPASS_CAR_LEN_MM     (150)
#define BYPASS_MAX_PASS_MM    (1500)
#define BYPASS_SEARCH_EXTRA_MM (300)
#define BYPASS_FINAL_LEG      (5U)
#define JUNCTION_CLEAR_MM     (40U)         /* straight on: past the crossing line */

/* ---------------------------------------------------------------- helpers */
static uint8_t
emit (mission_fsm_t * p_m, mission_out_t * p_out, motion_op_t op, uint32_t speed, uint32_t arg)
{
    motion_cmd_msg_t c = { 0 };

    p_m->seq = (uint8_t)((p_m->seq + 1U) & SEQ_MASK);
    c.op    = (uint32_t)op;
    c.speed = speed & 0x3FFU;
    c.arg   = arg & 0xFFFU;
    c.seq   = p_m->seq;
    if (p_out->n_cmd < MISSION_MAX_OUT_CMDS)
    {
        p_out->cmd[p_out->n_cmd] = c;
        p_out->n_cmd++;
    }
    return (p_m->seq);
}

static void
start_seq (mission_fsm_t * p_m, mission_out_t * p_out, mission_step_t const * p_steps,
           uint32_t n, after_seq_t after)
{
    uint32_t i;

    n = (n > MISSION_MAX_STEPS) ? MISSION_MAX_STEPS : n;
    for (i = 0U; i < n; i++)
    {
        p_m->steps[i] = p_steps[i];
    }
    p_m->n_steps    = n;
    p_m->step       = 0U;
    p_m->after      = after;
    p_m->seq_active = (n > 0U);
    p_m->waiting_stop = false;
    if (n > 0U)
    {
        (void)emit(p_m, p_out, (motion_op_t)p_steps[0].op, p_steps[0].speed, p_steps[0].arg);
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
    p_m->nav              = NAV_LINE_FOLLOWING;
    p_m->seq_active       = false;
    p_m->waiting_stop     = false;
    p_m->realign_turn     = 0;
    p_m->search_final_leg = false;
    (void)emit(p_m, p_out, MOTION_OP_FOLLOW_LINE, (uint32_t)p_m->cfg.cruise, 0U);
    p_out->log = "follow line";
}

/* Change the follow speed without changing state (barcode reading). */
static void
follow_at (mission_fsm_t * p_m, mission_out_t * p_out, int32_t speed)
{
    (void)emit(p_m, p_out, MOTION_OP_FOLLOW_LINE, (uint32_t)speed, 0U);
}

static bool
scan_slowdown (mission_fsm_t const * p_m)
{
    return ((p_m->cfg.barcode_speed > 0) && (p_m->cfg.barcode_speed < p_m->cfg.cruise));
}

static void
enter_fault (mission_fsm_t * p_m, mission_out_t * p_out, car_fault_t bits, bool estop,
             const char * why)
{
    p_m->mission      = MISSION_FAULT;
    p_m->seq_active   = false;
    p_m->waiting_stop = false;
    p_m->dwelling     = false;
    p_m->pending      = false;
    (void)emit(p_m, p_out, estop ? MOTION_OP_EMERGENCY_STOP : MOTION_OP_STOP, 0U, 0U);
    p_out->set_faults |= bits;
    p_out->log = why;
}

/* One leg of the growing left/right line search. */
static void
next_search_step (mission_fsm_t * p_m, mission_out_t * p_out)
{
    mission_step_t s = { (uint8_t)MOTION_OP_FORWARD, (uint16_t)p_m->cfg.search_speed,
                         (uint16_t)SEARCH_CREEP_MM };
    uint32_t k   = p_m->search_stage;
    uint32_t deg = k * (uint32_t)p_m->cfg.sweep_deg;

    if ((k > 0U) && (deg <= SEARCH_MAX_DEG))
    {
        s.op    = (uint8_t)(((k % 2U) == 1U) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT);
        s.speed = (uint16_t)p_m->cfg.search_speed;
        s.arg   = (uint16_t)deg;
        p_m->search_stage++;
    }
    else
    {
        p_m->search_stage = 1U;            /* creep, then restart sweeps */
    }
    start_seq(p_m, p_out, &s, 1U, AFTER_SEQ_RECOVER);
}

static void
realign_then_follow (mission_fsm_t * p_m, mission_out_t * p_out)
{
    if (p_m->realign_turn != 0)
    {
        mission_step_t s = { (uint8_t)((p_m->realign_turn > 0) ? MOTION_OP_TURN_LEFT
                                                               : MOTION_OP_TURN_RIGHT),
                             (uint16_t)p_m->cfg.turn_speed, (uint16_t)DEG_90 };

        p_m->realign_turn     = 0;
        p_m->search_final_leg = false;
        start_seq(p_m, p_out, &s, 1U, AFTER_SEQ_FOLLOW);
        p_out->log = "line found - realigning";
    }
    else
    {
        enter_follow(p_m, p_out);
    }
}

static void
enter_recovery (mission_fsm_t * p_m, mission_out_t * p_out, mission_ctx_t const * p_ctx)
{
    p_m->nav = NAV_LINE_RECOVERY;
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
enter_obstacle (mission_fsm_t * p_m, mission_out_t * p_out, mission_ctx_t const * p_ctx)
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
    p_m->nav      = NAV_OBSTACLE_DETECTED;
    p_m->pending  = false;              /* the bypass leaves the barcode's road */
    p_m->dwelling = false;
    stop_and_wait(p_m, p_out);
    p_out->log = "obstacle - stopping";
}

static void
request_scan (mission_fsm_t * p_m, mission_out_t * p_out, mission_ctx_t const * p_ctx)
{
    p_m->nav                  = NAV_OBSTACLE_SCANNING;
    p_m->last_scan_mm         = p_ctx->distance_mm;
    p_out->scan_req           = true;
    p_out->scan_retry_allowed = (p_m->retries < (uint32_t)p_m->cfg.max_retries);
    p_out->log = "scanning obstacle";
}

static void
plan_bypass (mission_fsm_t * p_m, mission_out_t * p_out, avoidance_req_msg_t const * p_a,
             mission_ctx_t const * p_ctx)
{
    avoid_action_t act = (avoid_action_t)p_a->action;

    p_m->nav = NAV_BYPASS_PLANNING;

    if (act == AVOID_CONTINUE)
    {
        enter_follow(p_m, p_out);
        p_out->log = "obstacle not in path - continue";
    }
    else if ((act == AVOID_BYPASS_LEFT) || (act == AVOID_BYPASS_RIGHT))
    {
        int32_t s     = (act == AVOID_BYPASS_LEFT) ? 1 : -1;
        int32_t shift = (p_ctx->bypass_shift_mm < 0) ? -p_ctx->bypass_shift_mm
                                                     : p_ctx->bypass_shift_mm;
        int32_t depth = (int32_t)p_ctx->obstacle_width_cm * 10;
        int32_t pass;
        uint8_t away  = (uint8_t)((s > 0) ? MOTION_OP_TURN_LEFT : MOTION_OP_TURN_RIGHT);
        uint8_t back  = (uint8_t)((s > 0) ? MOTION_OP_TURN_RIGHT : MOTION_OP_TURN_LEFT);
        mission_step_t steps[6];
        uint16_t ts = (uint16_t)p_m->cfg.turn_speed;
        uint16_t cs = (uint16_t)p_m->cfg.search_speed;

        shift = (shift < BYPASS_MIN_SHIFT_MM) ? BYPASS_MIN_SHIFT_MM :
                ((shift > BYPASS_MAX_SHIFT_MM) ? BYPASS_MAX_SHIFT_MM : shift);
        depth = (depth < BYPASS_MIN_DEPTH_MM) ? BYPASS_MIN_DEPTH_MM : depth;
        pass  = ((int32_t)p_ctx->obstacle_closest_cm * 10) + depth + BYPASS_CAR_LEN_MM;
        pass  = (pass > BYPASS_MAX_PASS_MM) ? BYPASS_MAX_PASS_MM : pass;

        steps[0] = (mission_step_t){ away, ts, (uint16_t)DEG_90 };
        steps[1] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, cs, (uint16_t)shift };
        steps[2] = (mission_step_t){ back, ts, (uint16_t)DEG_90 };
        steps[3] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, cs, (uint16_t)pass };
        steps[4] = (mission_step_t){ back, ts, (uint16_t)DEG_90 };
        steps[5] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, cs,
                                     (uint16_t)(shift + BYPASS_SEARCH_EXTRA_MM) };
        p_m->realign_turn     = (int8_t)s;
        p_m->search_final_leg = false;
        p_m->nav              = NAV_OBSTACLE_BYPASS;
        start_seq(p_m, p_out, steps, 6U, AFTER_SEQ_RECOVER);
        p_out->log = (s > 0) ? "bypass left" : "bypass right";
    }
    else if (act == AVOID_REVERSE_RETRY)
    {
        mission_step_t s = { (uint8_t)MOTION_OP_REVERSE, (uint16_t)p_m->cfg.search_speed,
                             (uint16_t)REVERSE_RETRY_MM };

        p_m->retries++;
        p_m->nav = NAV_OBSTACLE_DETECTED;
        start_seq(p_m, p_out, &s, 1U, AFTER_SEQ_SCAN);
        p_out->log = "no gap - reverse and rescan";
    }
    else
    {
        enter_fault(p_m, p_out, FAULT_NO_BYPASS_ROUTE, false, "no bypass route");
    }
}

/* Stop at the junction, wait, line the axle up with it, then turn.
 * @p since_mm is how far the car has already gone past the junction. */
static void
execute_at_junction (mission_fsm_t * p_m, mission_out_t * p_out, uint32_t since_mm,
                     const char * why)
{
    mission_step_t steps[4];
    uint32_t       n     = 0U;
    uint16_t       ts    = (uint16_t)p_m->cfg.turn_speed;
    int32_t        delta = p_m->cfg.junction_to_axle_mm - (int32_t)since_mm;
    uint32_t       dwell = (uint32_t)((p_m->cfg.junction_dwell_ms > 0) ?
                                      p_m->cfg.junction_dwell_ms : 0);

    dwell = (dwell >= RESET_ARG) ? (RESET_ARG - 1U) : dwell;
    steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_STOP, 0U, (uint16_t)dwell };
    if (delta > 0)
    {
        steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, ts, (uint16_t)delta };
    }
    else if (delta < 0)
    {
        steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_REVERSE, ts, (uint16_t)(-delta) };
    }
    else
    {
        /* axle already over the junction */
    }
    switch ((nav_cmd_t)p_m->pending_cmd)
    {
        case NAV_CMD_TURN_LEFT:
            steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_TURN_LEFT, ts, (uint16_t)DEG_90 };
            break;
        case NAV_CMD_TURN_RIGHT:
            steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_TURN_RIGHT, ts, (uint16_t)DEG_90 };
            break;
        case NAV_CMD_U_TURN:
            steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_TURN_LEFT, ts, (uint16_t)DEG_180 };
            break;
        case NAV_CMD_STRAIGHT:
        default:
            /* clear the crossing line, then pick the line up again */
            steps[n++] = (mission_step_t){ (uint8_t)MOTION_OP_FORWARD, ts,
                                           (uint16_t)JUNCTION_CLEAR_MM };
            break;
    }
    p_m->pending      = false;
    p_m->nav          = NAV_EXECUTE_NAVIGATION;
    p_m->realign_turn = 0;
    start_seq(p_m, p_out, steps, n, AFTER_SEQ_RECOVER);
    p_out->log = why;
}

static void
handle_barcode (mission_fsm_t * p_m, mission_out_t * p_out, nav_event_msg_t const * p_n,
                mission_ctx_t const * p_ctx)
{
    char sym = (p_n->symbol < 43U) ?
               "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%"[p_n->symbol] : '\0';

    if ((p_m->cfg.finish_symbol != '\0') && (sym == p_m->cfg.finish_symbol))
    {
        mission_step_t s = { (uint8_t)MOTION_OP_STOP, 0U, 0U };

        p_m->pending = false;
        p_m->mission = MISSION_COMPLETE;
        start_seq(p_m, p_out, &s, 1U, AFTER_SEQ_STOPPED);
        p_out->log = "finish barcode - mission complete";
        return;
    }

    if ((nav_cmd_t)p_n->cmd == NAV_CMD_NONE)
    {
        p_m->nav = NAV_LINE_FOLLOWING;           /* valid but unmapped */
        if (scan_slowdown(p_m))
        {
            follow_at(p_m, p_out, p_m->cfg.cruise);
        }
        p_out->log = "barcode has no command - continue";
        return;
    }

    /* Keep following the line; act at the junction. */
    p_m->pending          = true;
    p_m->pending_cmd      = (uint8_t)p_n->cmd;
    p_m->pending_start_mm = p_ctx->distance_mm;
    p_m->nav              = NAV_BARCODE_PROCESSING;
    p_m->barcode_start_ms = p_ctx->now_ms;

    if (p_m->junction_seen &&
        ((p_ctx->distance_mm - p_m->last_junction_mm) < (uint32_t)p_m->cfg.junction_late_mm))
    {
        execute_at_junction(p_m, p_out, p_ctx->distance_mm - p_m->last_junction_mm,
                            "junction already reached - stopping to turn");
        return;
    }
    p_out->log = "barcode decoded - will stop and turn at the junction";
}

static void
sequence_done (mission_fsm_t * p_m, mission_out_t * p_out, mission_ctx_t const * p_ctx)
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
            enter_follow(p_m, p_out);
            break;
        case AFTER_SEQ_RECOVER:
        default:
            if ((p_m->nav == NAV_LINE_RECOVERY) && (!p_ctx->line_visible))
            {
                next_search_step(p_m, p_out);     /* keep searching */
            }
            else
            {
                enter_recovery(p_m, p_out, p_ctx);
            }
            break;
    }
}

static void
advance_seq (mission_fsm_t * p_m, mission_out_t * p_out, mission_ctx_t const * p_ctx)
{
    p_m->step++;
    if (p_m->step < p_m->n_steps)
    {
        mission_step_t const * s = &p_m->steps[p_m->step];

        if ((p_m->nav == NAV_OBSTACLE_BYPASS) && (p_m->step == BYPASS_FINAL_LEG))
        {
            p_m->search_final_leg = true;
        }
        (void)emit(p_m, p_out, (motion_op_t)s->op, s->speed, s->arg);
    }
    else
    {
        sequence_done(p_m, p_out, p_ctx);
    }
}

/* ------------------------------------------------------ event handlers */
static void
on_motion (mission_fsm_t * p_m, mission_out_t * p_out, motion_status_msg_t const * p_s,
           mission_ctx_t const * p_ctx)
{
    if ((p_s->faults != 0U) || ((motion_state_t)p_s->state == MOTION_FAULT))
    {
        car_fault_t bits = (car_fault_t)(((p_s->faults & 1U) ? FAULT_MOTOR_STALL_L : 0U) |
                                         ((p_s->faults & 2U) ? FAULT_MOTOR_STALL_R : 0U) |
                                         ((p_s->faults & 4U) ? FAULT_ENCODER_L : 0U) |
                                         ((p_s->faults & 8U) ? FAULT_ENCODER_R : 0U));
        if ((p_m->mission == MISSION_OPERATIONAL) || (p_m->mission == MISSION_PAUSED))
        {
            enter_fault(p_m, p_out, bits, false, "motion fault");
        }
        else
        {
            p_out->set_faults |= bits;
        }
        return;
    }
    if ((p_s->complete == 0U) || ((uint8_t)p_s->done_seq != p_m->seq))
    {
        return;                                    /* stale / not ours */
    }

    if (p_m->waiting_stop)
    {
        p_m->waiting_stop = false;
        if ((p_m->mission == MISSION_OPERATIONAL) && (p_m->nav == NAV_OBSTACLE_DETECTED))
        {
            request_scan(p_m, p_out, p_ctx);
        }
        return;
    }

    if (p_m->seq_active && (p_m->mission == MISSION_OPERATIONAL || p_m->mission == MISSION_COMPLETE))
    {
        mission_step_t const * done = &p_m->steps[p_m->step];

        /* A STOP step with an argument is a timed pause (junction dwell). */
        if ((done->op == (uint8_t)MOTION_OP_STOP) && (done->arg != 0U) &&
            (done->arg != RESET_ARG) && ((p_m->step + 1U) < p_m->n_steps))
        {
            p_m->dwelling       = true;
            p_m->dwell_until_ms = p_ctx->now_ms + done->arg;
            return;
        }
        advance_seq(p_m, p_out, p_ctx);
    }
}

static void
on_nav (mission_fsm_t * p_m, mission_out_t * p_out, nav_event_msg_t const * p_n,
        mission_ctx_t const * p_ctx)
{
    nav_evt_t e = (nav_evt_t)p_n->evt;

    if (p_m->mission != MISSION_OPERATIONAL)
    {
        return;
    }
    switch (p_m->nav)
    {
        case NAV_LINE_FOLLOWING:
        case NAV_BARCODE_PROCESSING:
            if (e == NAV_EVT_BARCODE_START)
            {
                if ((p_m->nav == NAV_LINE_FOLLOWING) && scan_slowdown(p_m))
                {
                    follow_at(p_m, p_out, p_m->cfg.barcode_speed);   /* read slowly */
                }
                p_m->nav = NAV_BARCODE_PROCESSING;
                p_m->barcode_start_ms = p_ctx->now_ms;
            }
            else if (e == NAV_EVT_BARCODE_VALID)
            {
                handle_barcode(p_m, p_out, p_n, p_ctx);
            }
            else if (e == NAV_EVT_BARCODE_INVALID)
            {
                p_m->nav = p_m->pending ? NAV_BARCODE_PROCESSING : NAV_LINE_FOLLOWING;
                if ((!p_m->pending) && scan_slowdown(p_m))
                {
                    follow_at(p_m, p_out, p_m->cfg.cruise);
                }
                p_out->log = "barcode invalid - ignored";
            }
            else if (e == NAV_EVT_LINE_JUNCTION)
            {
                p_m->junction_seen    = true;
                p_m->last_junction_mm = p_ctx->distance_mm;
                if (p_m->pending)
                {
                    execute_at_junction(p_m, p_out, 0U, "junction - stopping to turn");
                }
            }
            else if (e == NAV_EVT_LINE_LOST)
            {
                if (p_m->pending)
                {
                    p_out->log = "line lost before the junction - barcode command dropped";
                }
                p_m->pending      = false;
                p_m->realign_turn = 0;
                enter_recovery(p_m, p_out, p_ctx);
            }
            else if (e == NAV_EVT_SENSOR_FAULT)
            {
                enter_fault(p_m, p_out, FAULT_IR_SENSOR, false, "IR sensor fault");
            }
            else
            {
                /* junction without a barcode: go straight over it */
            }
            break;

        case NAV_LINE_RECOVERY:
            if (e == NAV_EVT_LINE_FOUND)
            {
                realign_then_follow(p_m, p_out);
            }
            break;

        case NAV_OBSTACLE_BYPASS:
            if ((e == NAV_EVT_LINE_FOUND) && p_m->search_final_leg)
            {
                realign_then_follow(p_m, p_out);
            }
            break;

        default:
            break;                                 /* turning / scanning */
    }
}

static void
on_remote (mission_fsm_t * p_m, mission_out_t * p_out, remote_cmd_t c,
           mission_ctx_t const * p_ctx)
{
    switch (c)
    {
        case REMOTE_CMD_EMERGENCY_STOP:
            p_m->mission      = MISSION_SAFE_STOP;
            p_m->seq_active   = false;
            p_m->waiting_stop = false;
            p_m->dwelling     = false;
            p_m->pending      = false;
            (void)emit(p_m, p_out, MOTION_OP_EMERGENCY_STOP, 0U, 0U);
            p_out->log = "EMERGENCY STOP";
            break;

        case REMOTE_CMD_CLEAR_FAULT:
            if ((p_m->mission == MISSION_FAULT) || (p_m->mission == MISSION_SAFE_STOP) ||
                (p_m->mission == MISSION_STOPPED))
            {
                (void)emit(p_m, p_out, MOTION_OP_STOP, 0U, RESET_ARG);
                p_m->mission = MISSION_READY;     /* via INITIALISING */
                p_m->nav     = NAV_LINE_FOLLOWING;
                p_m->retries = 0U;
                p_out->log   = "fault cleared - READY";
            }
            break;

        case REMOTE_CMD_START_RUN:
        case REMOTE_CMD_RESUME:
            if ((p_m->mission == MISSION_READY) && (c == REMOTE_CMD_START_RUN))
            {
                if (p_m->cfg.require_all_sensors && ((p_ctx->faults & FAULT_CRITICAL_MASK) != 0U))
                {
                    p_out->log = "start refused - critical fault present";
                    break;
                }
                p_m->mission = MISSION_OPERATIONAL;
                p_m->retries = 0U;
                p_m->realign_turn = 0;
                enter_recovery(p_m, p_out, p_ctx);   /* follows at once if line seen */
            }
            else if (p_m->mission == MISSION_PAUSED)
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
            if (p_m->mission == MISSION_OPERATIONAL)
            {
                p_m->paused_nav   = p_m->nav;
                p_m->mission      = MISSION_PAUSED;
                p_m->seq_active   = false;
                p_m->waiting_stop = false;
                p_m->dwelling     = false;
                p_m->pending      = false;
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
    *p_m = (mission_fsm_t){ 0 };
    p_m->cfg     = *p_cfg;
    p_m->mission = MISSION_INITIALISING;
    p_m->nav     = NAV_LINE_FOLLOWING;
}

void
mission_step (mission_fsm_t * p_m, car_evt_t evt, mission_ctx_t const * p_ctx,
              mission_out_t * p_out)
{
    *p_out = (mission_out_t){ 0 };

    switch (car_evt_src(evt))
    {
        case EVT_SRC_MOTION:
        {
            motion_status_msg_t s;
            car_evt_payload(evt, &s);
            on_motion(p_m, p_out, &s, p_ctx);
            break;
        }
        case EVT_SRC_NAV:
        {
            nav_event_msg_t n;
            car_evt_payload(evt, &n);
            on_nav(p_m, p_out, &n, p_ctx);
            break;
        }
        case EVT_SRC_TERRAIN:
        {
            terrain_event_msg_t t;
            car_evt_payload(evt, &t);
            if (((terrain_evt_t)t.evt == TERRAIN_EVT_IMPACT) &&
                (p_m->mission == MISSION_OPERATIONAL))
            {
                enter_fault(p_m, p_out, FAULT_COLLISION, true, "collision / impact");
            }
            else if (((terrain_evt_t)t.evt == TERRAIN_EVT_IMU_FAULT) &&
                     p_m->cfg.require_all_sensors && (p_m->mission == MISSION_OPERATIONAL))
            {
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
            obstacle_event_msg_t o;
            bool moving_state;

            car_evt_payload(evt, &o);
            moving_state = (p_m->nav == NAV_LINE_FOLLOWING) ||
                           (p_m->nav == NAV_BARCODE_PROCESSING) ||
                           (p_m->nav == NAV_LINE_RECOVERY) ||
                           ((p_m->nav == NAV_OBSTACLE_BYPASS) &&
                            (p_m->steps[p_m->step].op == (uint8_t)MOTION_OP_FORWARD));
            if ((o.detected != 0U) && (p_m->mission == MISSION_OPERATIONAL) && moving_state)
            {
                enter_obstacle(p_m, p_out, p_ctx);
            }
            break;
        }
        case EVT_SRC_AVOID:
        {
            avoidance_req_msg_t a;
            car_evt_payload(evt, &a);
            if ((p_m->mission == MISSION_OPERATIONAL) && (p_m->nav == NAV_OBSTACLE_SCANNING))
            {
                plan_bypass(p_m, p_out, &a, p_ctx);
            }
            break;
        }
        case EVT_SRC_REMOTE:
        {
            command_event_msg_t c;
            car_evt_payload(evt, &c);
            on_remote(p_m, p_out, (remote_cmd_t)c.cmd, p_ctx);
            break;
        }
        case EVT_SRC_TICK:
        default:
            if (p_m->mission == MISSION_INITIALISING)
            {
                if (p_m->cfg.require_all_sensors && ((p_ctx->faults & FAULT_CRITICAL_MASK) != 0U))
                {
                    enter_fault(p_m, p_out, 0U, false, "init fault");
                }
                else
                {
                    p_m->mission = MISSION_READY;
                    p_out->log   = "READY - send START_RUN or press GP20";
                }
            }
            else if ((p_m->mission == MISSION_OPERATIONAL) && (p_m->nav == NAV_LINE_RECOVERY) &&
                     ((p_ctx->now_ms - p_m->recovery_start_ms) > (uint32_t)p_m->cfg.recovery_ms))
            {
                enter_fault(p_m, p_out, FAULT_LINE_RECOVERY_TMO, false, "line recovery timeout");
            }
            else if ((p_m->mission == MISSION_OPERATIONAL) && p_m->dwelling &&
                     p_m->seq_active &&
                     ((int32_t)(p_ctx->now_ms - p_m->dwell_until_ms) >= 0))
            {
                p_m->dwelling = false;
                advance_seq(p_m, p_out, p_ctx);
            }
            else if ((p_m->mission == MISSION_OPERATIONAL) && p_m->pending &&
                     (p_m->nav == NAV_BARCODE_PROCESSING) &&
                     ((p_ctx->distance_mm - p_m->pending_start_mm) >
                      (uint32_t)p_m->cfg.junction_search_mm))
            {
                execute_at_junction(p_m, p_out, (uint32_t)p_m->cfg.junction_to_axle_mm,
                                    "no junction found - turning here");
            }
            else if ((p_m->mission == MISSION_OPERATIONAL) && (!p_m->pending) &&
                     (p_m->nav == NAV_BARCODE_PROCESSING) &&
                     ((p_ctx->now_ms - p_m->barcode_start_ms) > BARCODE_TIMEOUT_MS))
            {
                p_m->nav = NAV_LINE_FOLLOWING;
                if (scan_slowdown(p_m))
                {
                    follow_at(p_m, p_out, p_m->cfg.cruise);
                }
            }
            else
            {
                /* nothing due */
            }
            break;
    }
}

/*** end of file ***/