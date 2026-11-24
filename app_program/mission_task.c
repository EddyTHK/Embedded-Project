/** @file mission_task.c
 *
 * @brief Mission Controller task: event loop around mission_fsm, plus the
 *        two Robo Pico buttons and the liveness LED.
 *
 * Buttons (active low, internal pull-ups):
 *   GP20  READY -> START_RUN; OPERATIONAL -> PAUSE; PAUSED -> RESUME;
 *         FAULT / SAFE_STOP / STOPPED -> CLEAR_FAULT
 *   GP21  EMERGENCY_STOP (any time)
 * Buttons are local operator inputs before / to stop a run; the autonomous
 * run itself needs no operator input (NFR1).
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_pins.h"
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "drv_gpio.h"
#include "mission_fsm.h"
#include "obstacle_task.h"
#include "mission_task.h"

#define TICK_MS        (50U)
#define LED_TOGGLE_MS  (500U)
#define DEBOUNCE_TICKS (2U)

static mission_fsm_t g_fsm;

static const char * const g_mission_txt[8] = { "INITIALISING",     "READY",
                                               "OPERATIONAL",      "PAUSED",
                                               "SAFE_STOP",        "FAULT",
                                               "MISSION_COMPLETE", "STOPPED" };
static const char * const g_nav_txt[8]     = {
    "LINE_FOLLOWING",  "BARCODE_PROCESSING", "EXECUTE_NAVIGATION",
    "LINE_RECOVERY",   "OBSTACLE_DETECTED",  "OBSTACLE_SCANNING",
    "BYPASS_PLANNING", "OBSTACLE_BYPASS"
};

void
mission_buttons_init (void)
{
    hal_gpio_input(CAR_PIN_BUTTON_1, HAL_PULL_UP);
    hal_gpio_input(CAR_PIN_BUTTON_2, HAL_PULL_UP);
    /* 2026-11-18: heartbeat removed - leave GP3 as a plain input (not
     * driven) so nothing on Grove 2's spare wire is pushed either way. */
    hal_gpio_input(CAR_PIN_LIVENESS_LED, HAL_PULL_NONE);
}

static void
build_ctx (mission_ctx_t * p_c)
{
    SYSTIM       t_val;
    obs_result_t scan;

    /* Cast: result deliberately unused. */
    (void)tk_get_otm(&t_val);
    p_c->now_ms = t_val.lo;
    p_c->line_visible =
        ((car_atomic_read(&g_steer_word) >> SW_VISIBLE_SHIFT) & 1U) != 0U;
    p_c->line_tape = ((car_atomic_read(&g_line_word) >> LW_IR_SHIFT) & 0x3U) !=
                     0U; /* L or R */
    /* Cast: masked to 9 bits (0..511), fits uint16_t. */
    p_c->obstacle_now_cm =
        (uint16_t)((car_atomic_read(&g_obstacle_word) >> OW_DIST_SHIFT) &
                   0x1FFU);
    /* Cast: masked to 8 bits, fits uint8_t. */
    p_c->obstacle_seq =
        (uint8_t)((car_atomic_read(&g_obstacle_word) >> OW_SEQ_SHIFT) & 0xFFU);
    /* Cast: masked to 2 bits, fits uint8_t. */
    p_c->line_ir =
        (uint8_t)((car_atomic_read(&g_line_word) >> LW_IR_SHIFT) & 3U);
    p_c->distance_mm = car_atomic_read(&g_distance_mm);
    /* Cast: the 13-bit fault field fits car_fault_t (uint16_t). */
    p_c->faults =
        (car_fault_t)((car_atomic_read(&g_sys_status) & SYS_FAULT_MASK) >>
                      SYS_FAULT_SHIFT);
    obstacle_scan_result(&scan);
    p_c->bypass_shift_mm     = scan.shift_mm;
    p_c->obstacle_closest_cm = scan.closest_cm;
    p_c->obstacle_width_cm   = scan.width_cm;
    p_c->obstacle_yaw_deg    = scan.face_yaw_deg;
    p_c->enc_l               = g_enc_l;
    p_c->obstacle_est_l_mm   = scan.nav_left_mm; /* v20.47: navigation edges */
    p_c->obstacle_est_r_mm   = scan.nav_right_mm;
    p_c->enc_r               = g_enc_r;
}

static void
apply (mission_out_t const * p_o)
{
    uint32_t idx;

    if (p_o->clear_faults != 0U)
    {
        /* Cast: widening, car_fault_t always fits uint32_t. */
        car_atomic_clear_bits(&g_sys_status,
                              (uint32_t)p_o->clear_faults << SYS_FAULT_SHIFT);
    }
    for (idx = 0U; idx < p_o->n_cmd; idx++)
    {
        car_send(g_motion_q, &p_o->cmd[idx]);
    }
    if (p_o->scan_req)
    {
        scan_req_msg_t msg = { 0 };

        msg.retry_allowed = p_o->scan_retry_allowed ? 1U : 0U;
        car_send(g_scan_q, &msg);
    }
    if (p_o->look_req)
    {
        scan_req_msg_t msg = { 0 };

        msg.look = 1U;
        car_send(g_scan_q, &msg);
    }
    if (p_o->aim_req)
    {
        scan_req_msg_t msg = { 0 };

        msg.look    = 1U;
        msg.aim     = 1U;
        msg.aim_deg = p_o->aim_deg;
        car_send(g_scan_q, &msg);
    }
    if (p_o->set_faults != 0U)
    {
        /* Cast: widening, car_fault_t always fits uint32_t. */
        car_atomic_set_bits(&g_sys_status,
                            (uint32_t)p_o->set_faults << SYS_FAULT_SHIFT);
    }
}

static void
button_event (remote_cmd_t c_val, mission_ctx_t const * p_ctx)
{
    command_event_msg_t msg = { 0 };
    mission_out_t       out;

    /* Cast: every remote_cmd_t value fits uint32_t. */
    msg.cmd = (uint32_t)c_val & 0x7U;
    mission_step(&g_fsm, car_evt_pack(EVT_SRC_REMOTE, &msg), p_ctx, &out);
    apply(&out);
    if (out.log != NULL)
    {
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"[mission] button: %s\n", out.log);
    }
}

static void
report (mission_out_t const * p_o, mission_state_t * p_last_m,
        nav_state_t * p_last_n)
{
    obs_result_t scan;

    obstacle_scan_result(&scan);
    static uint8_t            s_barcode_count = 0U;
    static const char * const commands[]      = { "none", "left", "right",
                                                  "straight", "U-turn" };

    /* Casts: every mission_state_t value fits uint32_t; every nav_state_t value
     * fits uint32_t. */
    uint32_t state = ((uint32_t)g_fsm.mission << SYS_MISSION_SHIFT) |
                     ((uint32_t)g_fsm.nav << SYS_NAV_SHIFT) |
                     ((g_fsm.barcode_count >= MISSION_BARCODE_CAPACITY)
                          ? SYS_BARCODE_QUEUE_FULL
                          : 0U) |
                     (g_fsm.barcode_reversing ? SYS_BARCODE_REVERSING : 0U);

    car_atomic_write_field(&g_sys_status,
                           SYS_MISSION_MASK | SYS_NAV_MASK |
                               SYS_BARCODE_QUEUE_FULL | SYS_BARCODE_REVERSING,
                           0U, state);

    if ((p_o->log != NULL) || (g_fsm.mission != *p_last_m) ||
        (g_fsm.nav != *p_last_n))
    {
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        tm_printf((UB *)"[mission] %s / %s%s%s\n",
                  g_mission_txt[g_fsm.mission & 7U], g_nav_txt[g_fsm.nav & 7U],
                  (p_o->log != NULL) ? " : " : "",
                  (p_o->log != NULL) ? p_o->log : "");
        *p_last_m = g_fsm.mission;
        *p_last_n = g_fsm.nav;
        if ((NAV_OBSTACLE_BYPASS == g_fsm.nav) && g_fsm.byp_odo_on &&
            (p_o->log != NULL))
        {
            int32_t x_val = g_fsm.byp_x_um / 1000;
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int32_t always fits int; widening, int always fits int.
             */
            tm_printf((UB *)"[mission]   position: %d mm %s of the line, %d mm "
                            "along, heading %d deg (encoders)\n",
                      (int)((x_val < 0) ? -x_val : x_val),
                      (x_val < 0) ? "RIGHT" : "LEFT",
                      (int)(g_fsm.byp_y_um / 1000),
                      (int)(g_fsm.byp_hd_mdeg / 1000));
        }
        if (g_fsm.byp_time_new)
        {
            g_fsm.byp_time_new = false;
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, unsigned int always fits unsigned int. */
            tm_printf((UB *)"[mission]   BYPASS TIME: %u.%u s (obstacle "
                            "detected -> back on the line)\n",
                      (unsigned)(g_fsm.byp_time_ms / 1000U),
                      (unsigned)((g_fsm.byp_time_ms % 1000U) / 100U));
        }
        if (g_fsm.byp_depth_new)
        {
            g_fsm.byp_depth_new = false;
            if (DEPTH_MEASURED == g_fsm.byp_depth_kind)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, unsigned int always fits unsigned int;
                 * widening, int always fits int. */
                tm_printf((UB *)"[mission]   obstacle size: width %u cm (front "
                                "scan), depth %d cm "
                                "(measured while passing: front %d cm, back %d "
                                "cm ahead of the start)\n",
                          (unsigned)((scan.est_width_mm + 5U) / 10U),
                          (int)(g_fsm.byp_depth_mm / 10),
                          (int)(g_fsm.byp_front_mm / 10),
                          (int)(g_fsm.byp_back_mm / 10));
            }
            else if (DEPTH_UPPER == g_fsm.byp_depth_kind)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, unsigned int always fits unsigned int;
                 * widening, int always fits int. */
                tm_printf((UB *)"[mission]   obstacle size: width %u cm (front "
                                "scan), depth under %d cm "
                                "(never seen beside the car)\n",
                          (unsigned)((scan.est_width_mm + 5U) / 10U),
                          (int)(g_fsm.byp_depth_mm / 10));
            }
            else
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, unsigned int always fits unsigned int. */
                tm_printf((UB *)"[mission]   obstacle size: width %u cm (front "
                                "scan), depth not measurable "
                                "(never seen beside the car)\n",
                          (unsigned)((scan.est_width_mm + 5U) / 10U));
            }
        }
        if ((p_o->log != NULL) && ('b' == p_o->log[0]) && ('y' == p_o->log[1]))
        {
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, int32_t always fits int; widening, uint8_t always fits
             * unsigned int; widening, uint16_t always fits unsigned int. */
            tm_printf(
                (UB *)"[mission]   bypass plan: side-step %d mm, pass %d mm, "
                      "back %d mm + search (from safety width %u cm, closest "
                      "%u cm)\n",
                (int)g_fsm.plan_shift_mm, (int)g_fsm.plan_pass_mm,
                (int)g_fsm.plan_shift_mm, (unsigned)scan.width_cm,
                (unsigned)scan.closest_cm);
        }
    }
    if (g_fsm.barcode_count > s_barcode_count)
    {
        uint8_t last = mission_barcode_index(&g_fsm, g_fsm.barcode_count - 1U);
        mission_barcode_t queued = g_fsm.barcode_queue[last];
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, uint8_t always fits unsigned int; constant fits unsigned
         * int. */
        tm_printf(
            (UB *)"[barcode] queued=%c action=%s depth=%u/%u\n", queued.symbol,
            commands[(queued.cmd <= NAV_CMD_U_TURN) ? queued.cmd : 0U],
            (unsigned)g_fsm.barcode_count, (unsigned)MISSION_BARCODE_CAPACITY);
    }
    else if (g_fsm.barcode_count < s_barcode_count)
    {
        if ((MISSION_OPERATIONAL == g_fsm.mission) &&
            (NAV_EXECUTE_NAVIGATION == g_fsm.nav))
        {
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint8_t always fits unsigned int. */
            tm_printf((UB *)"[barcode] %c consumed at junction; %u queued\n",
                      g_fsm.active_barcode.symbol,
                      (unsigned)g_fsm.barcode_count);
        }
        else
        {
            /* Cast: string literal passed as the T-Monitor UB pointer type. */
            tm_printf((UB *)"[barcode] queue cleared\n");
        }
    }
    else
    {
        /* Nothing else to do. */
    }
    s_barcode_count = g_fsm.barcode_count;
}

void
mission_task (INT stacd, void * p_exinf)
{
    /* Cast: constant fits char. */
    mission_cfg_t cfg = { .cruise              = CAR_CRUISE_MM_S,
                          .turn_speed          = CAR_TURN_MM_S,
                          .search_speed        = CAR_SEARCH_MM_S,
                          .junction_to_axle_mm = CAR_JUNCTION_TO_AXLE_MM,
                          .recovery_ms         = CAR_LINE_RECOVERY_MS,
                          .sweep_deg           = CAR_SEARCH_SWEEP_DEG,
                          .max_retries         = CAR_MAX_BYPASS_RETRIES,
                          .require_all_sensors = (CAR_REQUIRE_ALL_SENSORS != 0),
                          .finish_symbol       = (char)CAR_BARCODE_MAP_FINISH,
                          .junction_dwell_ms   = CAR_JUNCTION_DWELL_MS,
                          .junction_search_mm  = CAR_JUNCTION_SEARCH_MM,
                          .junction_late_mm    = CAR_JUNCTION_LATE_MM,
                          .barcode_speed       = CAR_BARCODE_SCAN_MM_S,
                          .barcode_reverse_ms  = CAR_BARCODE_REVERSE_MS,
                          .byp_scans           = CAR_BYPASS_SCANS,
                          .byp_fast            = CAR_BYPASS_FAST,
                          .byp_fast_speed      = CAR_BYPASS_FAST_MM_S };
    mission_state_t last_m    = MISSION_STATE_COUNT;
    nav_state_t     last_n    = NAV_STATE_COUNT;
    uint32_t        b1_cnt    = 0U;
    uint32_t        b2_cnt    = 0U;
    uint32_t        led_ms    = 0U;
    bool            b_led     = false;
    uint32_t        last_tick = 0U;

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;
    mission_init(&g_fsm, &cfg);
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits unsigned int. */
    tm_printf((UB *)"[barcode] FIFO capacity=%u; one command per junction, no "
                    "time expiry\n",
              (unsigned)MISSION_BARCODE_CAPACITY);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[nav] profile=RIGHT1 right turn: guarded tape capture, "
                    "look-back recovery\n");
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits unsigned int. */
    tm_printf((UB *)"[barcode] pace=SCAN2 back up %ums then scan forward at "
                    "scan speed\n",
              (unsigned)CAR_BARCODE_REVERSE_MS);

    for (;;)
    {
        car_evt_t     evt;
        mission_ctx_t ctx;
        mission_out_t out;
        SYSTIM        t_val;

        /* Cast: constant fits TMO. */
        if (CAR_MSG_BYTES == tk_rcv_mbf(g_mission_q, &evt, (TMO)TICK_MS))
        {
            build_ctx(&ctx);
            mission_step(&g_fsm, evt, &ctx, &out);
            apply(&out);
            report(&out, &last_m, &last_n);
        }

        /* Time-based tick: runs every TICK_MS even under an event burst. */
        /* Cast: result deliberately unused. */
        (void)tk_get_otm(&t_val);
        if ((t_val.lo - last_tick) < TICK_MS)
        {
            continue;
        }
        last_tick = t_val.lo;
        build_ctx(&ctx);

        b1_cnt = hal_gpio_get(CAR_PIN_BUTTON_1) ? 0U : (b1_cnt + 1U);
        b2_cnt = hal_gpio_get(CAR_PIN_BUTTON_2) ? 0U : (b2_cnt + 1U);
        if (DEBOUNCE_TICKS == b2_cnt)
        {
            button_event(REMOTE_CMD_EMERGENCY_STOP, &ctx);
        }
        if (DEBOUNCE_TICKS == b1_cnt)
        {
            remote_cmd_t c_val = REMOTE_CMD_START_RUN;

            if (MISSION_OPERATIONAL == g_fsm.mission)
            {
                c_val = REMOTE_CMD_PAUSE;
            }
            else if (MISSION_PAUSED == g_fsm.mission)
            {
                c_val = REMOTE_CMD_RESUME;
            }
            else if ((MISSION_FAULT == g_fsm.mission) ||
                     (MISSION_SAFE_STOP == g_fsm.mission) ||
                     (MISSION_STOPPED == g_fsm.mission))
            {
                c_val = REMOTE_CMD_CLEAR_FAULT;
            }
            else
            {
                c_val = REMOTE_CMD_START_RUN;
            }
            button_event(c_val, &ctx);
        }

        /* 2026-11-18 team: heartbeat blink on GP3 removed (it shares Grove 2
         * with the right line sensor and looked like the IR sensors
         * blinking).  GP3 is left undriven; faults still show in the
         * log/dashboard. */
        /* Cast: result deliberately unused. */
        (void)led_ms;
        /* Cast: result deliberately unused. */
        (void)b_led;

        /* Cast: constant fits car_evt_t. */
        evt = (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT;
        mission_step(&g_fsm, evt, &ctx, &out);
        apply(&out);
        report(&out, &last_m, &last_n);
    }
}

/*** end of file ***/
