/* Exercise the firmware capture-to-event path with widths extracted from
 * the professor's samples. Include the task to test its private scan buffer
 * without adding a firmware API solely for tests. No target hardware runs. */
#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem3/line_task.c"
#include "sample_barcodes.h"
#include "mission_fsm.h"
#include "motion_ctrl.h"

ID g_mission_q = 1, g_motion_q = 2, g_scan_q = 3;
volatile uint32_t g_ipc_drops;
static nav_event_msg_t s_event;
static unsigned s_events;
static bool s_raw = true;
static bool s_left, s_right;
static uint32_t s_latched_edges;

ER tk_snd_mbf(ID id, void const * message, INT size, TMO timeout)
{
    car_evt_t event = *(car_evt_t const *)message;
    (void)id; (void)size; (void)timeout;
    assert(car_evt_src(event) == EVT_SRC_NAV);
    car_evt_payload(event, &s_event);
    s_events++;
    return E_OK;
}
ER tk_dly_tsk(TMO delay) { (void)delay; return E_OK; }
INT tm_printf(UB const * format, ...) { (void)format; return 0; }
bool hal_gpio_get(uint32_t pin)
{
    if (pin == CAR_PIN_IR_LINE_1) { return s_left; }
    if (pin == CAR_PIN_IR_LINE_2) { return s_right; }
    assert(pin == CAR_PIN_IR_BARCODE);
    return s_raw;
}
uint32_t hal_gpio_take_edges(uint32_t pin)
{
    assert(pin == CAR_PIN_IR_BARCODE);
    uint32_t edges = s_latched_edges;
    s_latched_edges = 0;
    return edges;
}
void hal_gpio_input(uint32_t pin, hal_pull_t pull) { (void)pin; (void)pull; }
uint32_t hal_time_us(void) { return 0; }
bool hal_sample_clock_init(uint32_t period, hal_sample_cb_t cb)
{ return period == CAR_BARCODE_SAMPLE_US && cb != NULL; }
void hal_sample_clock_start(void) {}

static void deliver_nav(mission_fsm_t *m, mission_ctx_t *x, mission_out_t *out,
                         nav_evt_t event)
{
    nav_event_msg_t message = {0};
    message.evt = (uint32_t)event;
    mission_step(m, car_evt_pack(EVT_SRC_NAV, &message), x, out);
}

static void complete_motion(mission_fsm_t *m, mission_ctx_t *x, mission_out_t *out)
{
    motion_status_msg_t message = {0};
    message.complete = 1U; message.done_seq = m->seq; message.state = MOTION_COMPLETE;
    mission_step(m, car_evt_pack(EVT_SRC_MOTION, &message), x, out);
}

/* Real professor-sample widths -> production capture -> packed navigation
 * event -> mission state -> motion requests -> line reacquisition. Explicit
 * expectations protect against swapped symbols or directions in the mapping. */
/* Feed the same IR corrections to scanning and ordinary line following. */
static void assert_motion_tracks(motion_cmd_msg_t command, bool scanning)
{
    assert(command.op == (uint32_t)(scanning ? MOTION_OP_FORWARD : MOTION_OP_FOLLOW_LINE));
    assert(command.arg == 0U);
    junction_t saved_junction = g_junction;
    motion_cfg_t cfg = {
        .wheel_diameter_mm = CAR_WHEEL_DIAMETER_MM, .track_mm = CAR_TRACK_MM,
        .counts_per_rev = CAR_ENC_COUNTS_PER_REV, .pwm_top = CAR_PWM_TOP,
        .accel_mm_s2 = CAR_ACCEL_MM_S2, .min_speed_mm_s = CAR_MIN_MOVE_MM_S,
        .ff_q8 = CAR_FF_Q8, .ff_offset = CAR_FF_OFFSET,
        .kp_q8 = CAR_KP_Q8, .ki_q8 = CAR_KI_Q8, .k_straight = CAR_KSTRAIGHT,
        .stall_duty_pct = CAR_STALL_DUTY_PCT, .stall_speed_mm_s = CAR_STALL_SPEED_MM_S,
        .stall_ms = CAR_STALL_MS, .bend_speed_mm_s = CAR_LINE_BEND_MM_S,
        .bend_release_ms = CAR_LINE_BEND_RELEASE_MS
    };
    for (unsigned side = 0; side < 3; side++)
    {
        motion_ctrl_t motor;
        assert(line_init());
        motion_ctrl_init(&motor, &cfg);
        motion_ctrl_command(&motor, command);
        s_left = (side == 1) ? (CAR_LINE_BLACK_LEVEL != 0) : (CAR_LINE_BLACK_LEVEL == 0);
        s_right = (side == 2) ? (CAR_LINE_BLACK_LEVEL != 0) : (CAR_LINE_BLACK_LEVEL == 0);
        /* Let both wheel targets finish ramping at the higher cruise speed. */
        for (unsigned tick = 0; tick < 30; tick++)
        {
            int32_t duty[2];
            s_raw = (tick & 1U) != 0U;
            assert(ir_black(CAR_PIN_IR_BARCODE) == (s_raw == (CAR_BARCODE_BLACK_LEVEL != 0)));
            bool left = ir_black(CAR_PIN_IR_LINE_1), right = ir_black(CAR_PIN_IR_LINE_2);
            assert(left == (side == 1) && right == (side == 2));
            (void)protect_scan(scanning, true, tick * 10000U, 0, left, right);
            line_logic_step(&g_line, left, right, 10);
            motion_in_t input = {10, {0, 0}, g_line.steer, 0, false};
            motion_ctrl_step(&motor, &input, duty);
            assert(!g_line.lost && motor.state == MOTION_STRAIGHT && motor.faults == 0);
        }
        if (scanning)
        {
            assert(motor.w[0].target == (int32_t)command.speed);
            assert(motor.w[1].target == (int32_t)command.speed);
            /* Simulate the left wheel advancing ahead of the right. */
            int32_t duty[2];
            motion_in_t slip = {10, {CAR_ENC_COUNTS_PER_REV / 20, 0}, -CAR_LINE_STEER_MAX_MM_S, 0, false};
            motion_ctrl_step(&motor, &slip, duty);
            assert(motor.w[0].target < (int32_t)command.speed);
            assert(motor.w[1].target > (int32_t)command.speed);
            continue;
        }
        int32_t expected = (side == 0 || command.speed < CAR_LINE_BEND_MM_S) ?
                           (int32_t)command.speed : CAR_LINE_BEND_MM_S;
        if (side == 0) { assert(motor.w[0].target == expected && motor.w[1].target == expected); }
        if (side == 1) { assert(g_line.steer > 0 && motor.w[0].target < motor.w[1].target); }
        if (side == 2) { assert(g_line.steer < 0 && motor.w[0].target > motor.w[1].target); }
        if (side != 0) { assert(motor.w[side == 1 ? 1 : 0].target == expected); }
    }
    g_junction = saved_junction;
}

static void test_scan_handoff(void)
{
    int32_t previous = 0;
    bool handoff = false;
    int32_t target = CAR_LINE_STEER_MM_S;
    int32_t step = CAR_BARCODE_STEER_RELEASE_MM_S;

    for (unsigned ir = 0; ir < 4U; ir++)
    {
        bool left = (ir & 1U) != 0U;
        bool right = (ir & 2U) != 0U;
        previous = left ? -target : target;
        assert(scan_follow_steering(-previous, true, true, false, left, right, &previous, &handoff) == 0);
        assert(handoff && previous == 0);
    }
    while (handoff)
    {
        int32_t before = previous;
        int32_t output = scan_follow_steering(target, false, true, false, true, false,
                                              &previous, &handoff);
        assert(output > before && output <= before + step && output <= target);
    }
    assert(previous == target);
    assert(scan_follow_steering(-target, false, true, false, false, true, &previous, &handoff) == -target);

    handoff = true;
    assert(scan_follow_steering(target, false, true, false, true, false, &previous, &handoff) == 0);
    assert(handoff);
    previous = step;
    assert(scan_follow_steering(target, false, true, false, false, false, &previous, &handoff) == 0);
    assert(handoff); /* white/white must not restore the tracker's old correction */
    assert(scan_follow_steering(0, false, true, false, false, false, &previous, &handoff) == 0);
    assert(!handoff);
    handoff = true;
    assert(scan_follow_steering(target, false, false, false, true, false, &previous, &handoff) == target);
    assert(!handoff); /* turn/recovery release normal steering immediately */
    puts("Barcode steering handoff: bounded steps, opposite tape, white/white and recovery passed");
}

static void test_full_queue_capture(void)
{
    uint32_t last_drops = 0U;
    junction_init(&g_junction, CAR_JUNCTION_CONFIRM_SAMPLES, CAR_JUNCTION_REARM_SAMPLES,
                  CAR_JUNCTION_APPROACH_MS);
    junction_after_barcode(&g_junction);
    for (unsigned k = 0; k < CAR_JUNCTION_REARM_SAMPLES; k++)
    { assert(!junction_step(&g_junction, false, false, CAR_PERIOD_LINE_MS)); }
    for (unsigned k = 1; k < CAR_JUNCTION_CONFIRM_SAMPLES; k++)
    { assert(!junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS)); }

    g_tail = 2U; g_head = 17U;
    g_btail = 7U; g_bhead = 36U;
    g_bc_drops = 3U;
    g_frame_first = g_tail;
    g_frame_stage = CODE39_WAIT_STOP;
    assert(!discard_scan_edges(0U, false, &last_drops));
    assert(g_tail == 2U && g_btail == 7U && last_drops == 0U);
    assert(discard_scan_edges(SYS_BARCODE_REVERSING, false, &last_drops));
    assert(g_tail == g_head && g_btail == g_bhead && last_drops == g_bc_drops);
    assert(g_frame_first == UINT32_MAX && g_frame_stage == CODE39_WAIT_START);
    g_head++; g_bhead++;
    assert(discard_scan_edges(SYS_BARCODE_QUEUE_FULL, false, &last_drops));
    assert(g_tail == g_head && g_btail == g_bhead);
    assert(junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS));
    assert(!junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS));
    g_bc_drops = 0U;
    puts("Full barcode queue and reverse: edges discarded while a junction still confirms once");
}

static void test_junction_barcode_holdoff(void)
{
    uint32_t now = UINT32_MAX - 100000U;
    uint32_t last_junction_us = 0U;
    uint32_t last_drops = 0U;
    uint32_t holdoff_us = CAR_BARCODE_JUNCTION_HOLDOFF_MS * 1000U;
    bool recent_junction = false;

    assert(!junction_holds_scan(now, false, &last_junction_us, &recent_junction));
    assert(junction_holds_scan(now, true, &last_junction_us, &recent_junction));
    now += 200000U; /* still over the junction, across the microsecond clock wrap */
    assert(junction_holds_scan(now, true, &last_junction_us, &recent_junction));
    assert(junction_holds_scan(now + holdoff_us - 1U, false, &last_junction_us, &recent_junction));

    /* A later GP27 edge from the crossing is discarded before it can start a scan. */
    g_bhead = g_btail + 1U;
    assert(discard_scan_edges(0U, recent_junction, &last_drops));
    assert(g_btail == g_bhead);
    assert(!junction_holds_scan(now + holdoff_us, false, &last_junction_us, &recent_junction));
    g_bhead++;
    assert(!discard_scan_edges(0U, recent_junction, &last_drops));
    assert(g_btail != g_bhead);
    g_btail = g_bhead;
    puts("Junction barcode holdoff: crossing edges suppressed, full release and clock wrap passed");
}

static void test_barcode_fifo(void)
{
    mission_cfg_t cfg = { .cruise = CAR_CRUISE_MM_S, .barcode_speed = CAR_BARCODE_SCAN_MM_S,
                          .turn_speed = CAR_TURN_MM_S, .search_speed = CAR_SEARCH_MM_S,
                          .recovery_ms = CAR_LINE_RECOVERY_MS,
                          .barcode_reverse_ms = CAR_BARCODE_REVERSE_MS };
    mission_fsm_t mission;
    mission_ctx_t context = { .now_ms = UINT32_MAX - 500U, .line_visible = true };
    mission_out_t out;
    command_event_msg_t start = { .cmd = REMOTE_CMD_START_RUN };
    nav_event_msg_t valid = { .evt = NAV_EVT_BARCODE_VALID, .cmd = NAV_CMD_TURN_LEFT,
                              .symbol = code39_index('F') };
    car_evt_t tick = (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT;

    mission_init(&mission, &cfg);
    mission_step(&mission, tick, &context, &out);
    mission_step(&mission, car_evt_pack(EVT_SRC_REMOTE, &start), &context, &out);
    for (unsigned i = 0; i < 2U; i++)
    {
        deliver_nav(&mission, &context, &out, NAV_EVT_BARCODE_START);
        assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_REVERSE);
        context.now_ms += CAR_BARCODE_REVERSE_MS;
        mission_step(&mission, tick, &context, &out);
        assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_STOP);
        complete_motion(&mission, &context, &out);
        assert(mission.nav == NAV_BARCODE_PROCESSING && out.cmd[0].speed == CAR_BARCODE_SCAN_MM_S);
        deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
        assert(mission.barcode_count == i && out.n_cmd == 0); /* crossing-like edges during capture */
        mission_step(&mission, car_evt_pack(EVT_SRC_NAV, &valid), &context, &out);
        assert(mission.barcode_count == i + 1U && out.cmd[0].speed == CAR_CRUISE_MM_S);
        valid.cmd = NAV_CMD_TURN_RIGHT;
        valid.symbol = code39_index('Z');
    }
    assert(mission.barcode_count == 2U && mission.nav == NAV_LINE_FOLLOWING);
    context.now_ms += 120000U; /* past the former expiry, across clock wrap */
    mission_step(&mission, tick, &context, &out);
    assert(mission.barcode_count == 2U && out.n_cmd == 0);
    start.cmd = REMOTE_CMD_PAUSE;
    mission_step(&mission, car_evt_pack(EVT_SRC_REMOTE, &start), &context, &out);
    assert(mission.barcode_count == 2U && mission.mission == MISSION_PAUSED);
    start.cmd = REMOTE_CMD_RESUME;
    mission_step(&mission, car_evt_pack(EVT_SRC_REMOTE, &start), &context, &out);

    deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
    assert(mission.barcode_count == 1U && mission.active_barcode.symbol == 'F' &&
           out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_STOP);
    deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
    assert(mission.barcode_count == 1U && out.n_cmd == 0);
    complete_motion(&mission, &context, &out);
    assert(out.cmd[0].op == MOTION_OP_TURN_LEFT);
    complete_motion(&mission, &context, &out);
    assert(mission.nav == NAV_LINE_RECOVERY);
    context.line_ir = 1U;
    mission_step(&mission, tick, &context, &out);
    context.now_ms += 100U;
    mission_step(&mission, tick, &context, &out);
    context.now_ms += 350U;
    context.distance_mm += CAR_MM(11);
    mission_step(&mission, tick, &context, &out);
    assert(mission.nav == NAV_LINE_FOLLOWING && mission.barcode_count == 1U);

    mission_fsm_t filled = mission;
    for (unsigned i = 1; i < MISSION_BARCODE_CAPACITY; i++)
    {
        valid.symbol = code39_index('F');
        valid.cmd = NAV_CMD_TURN_LEFT;
        mission_step(&filled, car_evt_pack(EVT_SRC_NAV, &valid), &context, &out);
    }
    assert(filled.barcode_count == MISSION_BARCODE_CAPACITY);
    assert(filled.barcode_queue[0].symbol == 'F'); /* wrapped; consecutive identical labels kept */
    valid.symbol = code39_index('Y');
    valid.cmd = NAV_CMD_U_TURN;
    mission_step(&filled, car_evt_pack(EVT_SRC_NAV, &valid), &context, &out);
    assert(filled.barcode_count == MISSION_BARCODE_CAPACITY &&
           filled.barcode_queue[filled.barcode_head].symbol == 'Z');
    deliver_nav(&filled, &context, &out, NAV_EVT_BARCODE_START);
    assert(filled.nav == NAV_LINE_FOLLOWING && out.n_cmd == 0);
    start.cmd = REMOTE_CMD_EMERGENCY_STOP;
    mission_step(&filled, car_evt_pack(EVT_SRC_REMOTE, &start), &context, &out);
    assert(filled.barcode_count == 0U);

    deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
    assert(mission.barcode_count == 0U && mission.active_barcode.symbol == 'Z');
    complete_motion(&mission, &context, &out);
    assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_TURN_RIGHT);
    puts("Barcode FIFO: F then Z at separate junctions, clock wrap, pause, capacity and emergency stop passed");
}

static void test_compressed_bars_and_gaps(void)
{
    /* Group 14 S3-U76, recorded reverse F with 1.35x bar separation. */
    static const uint32_t reverse_f[] = {
        160000,111000,485000,186000,582000,48000,312000,557000,127002,201998,
        225000,89000,279000,623000,378000,57000,601000,90000,277000,104000,
        364000,97000,585000,42000,523000,76000,299000,487000,92010
    };
    code39_result_t result;
    code39_frame_info_t frame;
    uint32_t widths[29];

    for (unsigned reverse = 0; reverse < 2U; reverse++)
    {
        unsigned marker_bar = reverse ? 24U : 4U;
        unsigned narrow_space = reverse ? 11U : 17U;
        for (unsigned k = 0; k < 29U; k++) { widths[k] = reverse_f[reverse ? k : 28U - k]; }
        assert(!code39_probe_letter(widths, 28U, &result, &frame));
        assert(code39_probe_letter(widths, 29U, &result, &frame));
        assert(result.data[0] == 'F' && result.reversed == (reverse != 0U));
        assert(code39_decode(widths, 29U, &result) && result.data[0] == 'F');

        widths[14] = 330000U; /* second-wide bar below 1.30x */
        assert(!code39_probe_letter(widths, 29U, &result, &frame));
        widths[14] = reverse_f[14];
        widths[marker_bar] = 491400U; /* the same tolerance is forbidden on the delimiter */
        assert(!code39_probe_letter(widths, 29U, &result, &frame));
        widths[marker_bar] = reverse_f[24];
        widths[narrow_space] = 400000U; /* overall ranking disagrees with bar/space ranking */
        assert(!code39_probe_letter(widths, 29U, &result, &frame));
        widths[narrow_space] = reverse_f[11];

        widths[reverse ? 19U : 9U] = 600000U;
        assert(!code39_probe_letter(widths, 29U, &result, &frame));
        assert(!code39_decode_scan(widths, 29U, 0U, &result, NULL));
    }
    puts("Barcode classifier: compressed F, weak bars and markers, conflicting rankings and oversized gaps checked both ways");
}

static const uint32_t recorded_f[31] = {
    60,28,194,31,167,54,70,129,95,31,
    64,40,58,174,160,40,169,42,64,46,
    95,29,169,40,170,35,71,131,69,176,148
};

static const uint32_t stationary_z[29] = {
    29850,73850,20750,34000,86400,11150,84450,24250,41350,51550,
    35650,81450,53050,14900,75500,29300,34550,15950,28100,55200,
    37300,115550,54150,22750,79550,21250,80700,14300,21050
};
static const uint32_t stationary_f[31] = {
    34900,9500,66200,15550,72400,30200,44950,90900,35400,33600,
    26150,17500,46750,71750,66450,17650,81800,11250,43750,31800,
    24450,32450,101500,11300,64050,11750,26650,60400,30800,13050,10400
};

static void test_navigation_flow(void)
{
    static const struct {
        unsigned sample;
        char letter;
        nav_cmd_t command;
        motion_op_t operation;
        uint32_t argument;
    } cases[] = {
        {0, 'A', NAV_CMD_TURN_LEFT, MOTION_OP_TURN_LEFT, 90},
        {3, 'F', NAV_CMD_TURN_RIGHT, MOTION_OP_TURN_RIGHT, 90},
        {5, 'W', NAV_CMD_STRAIGHT, MOTION_OP_FORWARD, 40},
        {1, 'Z', NAV_CMD_U_TURN, MOTION_OP_TURN_LEFT, 180},
        {99, 'F', NAV_CMD_TURN_RIGHT, MOTION_OP_TURN_RIGHT, 90},
        {98, 'Z', NAV_CMD_U_TURN, MOTION_OP_TURN_LEFT, 180},
        {97, 'F', NAV_CMD_TURN_RIGHT, MOTION_OP_TURN_RIGHT, 90}
    };
    mission_cfg_t cfg = {
        .cruise = CAR_CRUISE_MM_S, .turn_speed = CAR_TURN_MM_S,
        .search_speed = CAR_SEARCH_MM_S, .junction_to_axle_mm = CAR_JUNCTION_TO_AXLE_MM,
        .recovery_ms = CAR_LINE_RECOVERY_MS, .sweep_deg = CAR_SEARCH_SWEEP_DEG,
        .max_retries = CAR_MAX_BYPASS_RETRIES, .finish_symbol = CAR_BARCODE_MAP_FINISH,
        .junction_dwell_ms = CAR_JUNCTION_DWELL_MS,
        .barcode_speed = CAR_BARCODE_SCAN_MM_S, .barcode_reverse_ms = CAR_BARCODE_REVERSE_MS
    };
    unsigned reverse, time_only, index, scenarios = 0;
    for (reverse = 0; reverse < 2; reverse++)
    for (time_only = 0; time_only < 2; time_only++)
    {
        mission_fsm_t mission;
        mission_out_t out;
        mission_ctx_t context = {0};
        command_event_msg_t start = {0};
        context.line_visible = true;
        mission_init(&mission, &cfg);
        mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
        start.cmd = REMOTE_CMD_START_RUN;
        mission_step(&mission, car_evt_pack(EVT_SRC_REMOTE, &start), &context, &out);
        assert(mission.mission == MISSION_OPERATIONAL);
        for (index = 0; index < sizeof cases / sizeof cases[0]; index++)
        {
            int32_t position = 0;
            uint32_t t = 1000U;
            g_tail = 0; s_events = 0;
            deliver_nav(&mission, &context, &out, NAV_EVT_BARCODE_START);
            assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_REVERSE &&
                   out.cmd[0].speed == CAR_BARCODE_SCAN_MM_S);
            context.now_ms += CAR_BARCODE_REVERSE_MS;
            mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
            assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_STOP);
            complete_motion(&mission, &context, &out);
            assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_FORWARD &&
                   out.cmd[0].speed == CAR_BARCODE_SCAN_MM_S && !mission.barcode_reversing);
            assert_motion_tracks(out.cmd[0], true);
            deliver_nav(&mission, &context, &out, NAV_EVT_BARCODE_INVALID);
            assert(mission.nav == NAV_BARCODE_PROCESSING && out.n_cmd == 0 && !mission.barcode_count);
            deliver_nav(&mission, &context, &out, NAV_EVT_BARCODE_START);
            assert(out.n_cmd == 0); /* no fast/slow command oscillation before a full frame */
            for (unsigned fake = 0; fake < 12; fake++)
            {
                deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
                assert(out.n_cmd == 0 && !mission.barcode_count);
            }
            for (unsigned k = 0; k < 30; k++)
            {
                g_ring[k] = (bc_edge_t){position, t, k & 1U};
                if (k < 29)
                {
                    uint32_t width = (cases[index].sample == 99) ? recorded_f[reverse ? 28-k : k] :
                                     (cases[index].sample == 98) ? stationary_z[reverse ? 28-k : k] :
                                     (cases[index].sample == 97) ? stationary_f[reverse ? 28-k : k] :
                                     SAMPLE_CODES[cases[index].sample].w[reverse ? 28-k : k];
                    if (!time_only) { position += reverse ? -(int32_t)width : (int32_t)width; }
                    t += width * 1000U;
                }
            }
            barcode_progress_t progress = {0};
            assert(!process_code(29, 0, false, &progress) && s_events == 0 && !mission.barcode_count);
            assert(!progress.have_end);
            assert(process_code(30, 0, false, &progress) && s_events == 1);
            assert(progress.have_end && progress.end_pos == g_ring[29].pos);
            int32_t allowance = (CAR_BARCODE_STOP_GAP_MM * POS_PER_MM_X100) / 100;
            assert(before_previous_barcode(&progress, progress.end_pos - allowance - 1));
            assert(!before_previous_barcode(&progress, progress.end_pos - allowance));
            assert(!before_previous_barcode(&progress, progress.end_pos + 1));
            assert(s_event.evt == NAV_EVT_BARCODE_VALID && s_event.cmd == (uint32_t)cases[index].command);
            mission_step(&mission, car_evt_pack(EVT_SRC_NAV, &s_event), &context, &out);
            assert(mission.barcode_count && mission.barcode_queue[mission.barcode_head].symbol == cases[index].letter &&
                   mission.barcode_queue[mission.barcode_head].cmd == (uint8_t)cases[index].command);
            assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_FOLLOW_LINE);
            assert_motion_tracks(out.cmd[0], false);
            context.now_ms += 20000U; context.distance_mm += 50U;
            mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
            assert(mission.barcode_count && out.n_cmd == 0); /* no intersection, no action */
            assert(g_junction.barcode_clear && !g_junction.armed);
            for (unsigned j = 0; j < CAR_JUNCTION_CONFIRM_SAMPLES * 2U; j++)
            { assert(!junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS)); }
            for (unsigned j = 0; j < CAR_JUNCTION_REARM_SAMPLES; j++)
            { assert(!junction_step(&g_junction, false, false, CAR_PERIOD_LINE_MS)); }
            assert(!g_junction.barcode_clear && g_junction.armed);
            for (unsigned j = 1; j < CAR_JUNCTION_CONFIRM_SAMPLES; j++)
            { assert(!junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS)); }
            assert(junction_step(&g_junction, true, true, CAR_PERIOD_LINE_MS));
            deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
            assert(!mission.barcode_count && out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_STOP &&
                   out.cmd[0].arg == CAR_JUNCTION_DWELL_MS);
            complete_motion(&mission, &context, &out);
            assert(mission.dwelling && out.n_cmd == 0);
            context.now_ms += CAR_JUNCTION_DWELL_MS - 1U;
            mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
            assert(mission.dwelling && out.n_cmd == 0);
            context.now_ms += 2U;
            mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
            assert(out.n_cmd == 1 && out.cmd[0].op == MOTION_OP_FORWARD &&
                   out.cmd[0].arg == CAR_JUNCTION_TO_AXLE_MM);
            complete_motion(&mission, &context, &out);
            assert(out.n_cmd == 1 && out.cmd[0].op == (uint32_t)cases[index].operation &&
                   out.cmd[0].arg == cases[index].argument);
            complete_motion(&mission, &context, &out);
            if (cases[index].command != NAV_CMD_STRAIGHT)
            {
                assert(mission.junction_recovery && mission.nav == NAV_LINE_RECOVERY);
                context.line_ir = 0; context.now_ms += 50U;
                mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
                assert(mission.junction_recovery && !mission.junction_tape_seen && out.n_cmd == 0);
                context.line_ir = 1; context.now_ms += 50U;
                mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
                context.now_ms += 100U;
                mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
                assert(mission.junction_tape_seen && out.n_cmd == 1 &&
                       out.cmd[0].op == MOTION_OP_FOLLOW_LINE && out.cmd[0].speed == CAR_BARCODE_SCAN_MM_S);
                context.line_ir = 0; context.distance_mm += CAR_MM(11); context.now_ms += 350U;
                mission_step(&mission, (car_evt_t)EVT_SRC_TICK << EVT_SRC_SHIFT, &context, &out);
            }
            assert(mission.nav == NAV_LINE_FOLLOWING && !mission.barcode_count && !mission.junction_recovery);
            deliver_nav(&mission, &context, &out, NAV_EVT_LINE_JUNCTION);
            assert(out.n_cmd == 0 && !mission.barcode_count); /* instruction consumed once */
            scenarios++;
        }
    }
    puts("Barcode straight scan: motor holds encoder heading through IR changes and restores tracking after decode");
    assert(line_symbol_to_cmd('B') == NAV_CMD_NONE && line_symbol_to_cmd('C') == NAV_CMD_NONE &&
           line_symbol_to_cmd('D') == NAV_CMD_NONE && line_symbol_to_cmd('X') == NAV_CMD_NONE);
    printf("navigation integration: %u A/F/W/Z forward/reverse time/distance flows passed\n", scenarios);
}

static void test_frame_resynchronisation(void)
{
    code39_result_t result;
    code39_frame_info_t frame;
    uint32_t widths[59];
    /* A failed payload cannot keep a later valid start locked out. */
    for (unsigned k = 0; k < 29; k++) { widths[k] = SAMPLE_CODES[0].w[k]; }
    for (unsigned k = 10; k < 19; k++) { widths[k] = 100U; }
    widths[29] = 100U;
    for (unsigned k = 0; k < 29; k++) { widths[30+k] = SAMPLE_CODES[3].w[k]; }
    assert(code39_probe_letter(widths, 59, &result, &frame));
    assert(frame.offset == 30 && result.data[0] == 'F' && !result.reversed);
    /* A reverse stop cannot close a forward-locked frame. */
    for (unsigned k = 0; k < 29; k++) { widths[k] = SAMPLE_CODES[0].w[k]; }
    for (unsigned k = 0; k < 9; k++) { widths[20+k] = SAMPLE_CODES[0].w[28-k]; }
    assert(!code39_probe_letter(widths, 29, &result, &frame));
    /* Feed more noise than the capture buffer can hold, then a real A.
     * Retaining the recent window must recover without overflow or a gap. */
    for (unsigned reverse = 0; reverse < 2; reverse++)
    {
        uint32_t t = 1000U;
        g_tail = 0; s_events = 0;
        for (unsigned edge = 0; edge < 130; edge++)
        {
            g_ring[edge & EDGE_MASK] = (bc_edge_t){0, t, edge & 1U};
            bool accepted = process_code(edge + 1U, 0, false, NULL);
            if (edge < 129) { assert(!accepted && s_events == 0); }
            else { assert(accepted && s_events == 1); }
            assert((edge + 1U - g_tail) < MAX_ELEMENTS);
            if (edge < 100) { t += 10000U; }
            else if (edge < 129)
            { t += SAMPLE_CODES[0].w[reverse ? 28-(edge-100) : edge-100] * 1000U; }
        }
        assert(s_event.evt == NAV_EVT_BARCODE_VALID && code39_char((uint8_t)s_event.symbol) == 'A');
    }
    /* Early prefix inspection must not throw away a start marker with a
     * tiny chatter pulse that the existing distance-based merge can repair. */
    for (unsigned reverse = 0; reverse < 2; reverse++)
    {
        uint32_t noisy[31], used = 0, t = 1000U;
        int32_t position = 0;
        for (unsigned k = 0; k < 29; k++)
        {
            uint32_t width = SAMPLE_CODES[0].w[reverse ? 28-k : k] * 4U;
            if (k == 3)
            { noisy[used++] = width / 2U; noisy[used++] = 1U; noisy[used++] = width - width / 2U - 1U; }
            else { noisy[used++] = width; }
        }
        assert(used == 31);
        g_tail = 0; s_events = 0;
        for (unsigned edge = 0; edge <= used; edge++)
        {
            g_ring[edge & EDGE_MASK] = (bc_edge_t){position, t, edge & 1U};
            bool accepted = process_code(edge + 1U, 0, false, NULL);
            if (edge < used) { assert(!accepted && s_events == 0); }
            else { assert(accepted && s_events == 1); }
            if (edge < used) { position += (int32_t)noisy[edge]; t += noisy[edge] * 1000U; }
        }
        assert(s_event.evt == NAV_EVT_BARCODE_VALID && code39_char((uint8_t)s_event.symbol) == 'A');
    }
    puts("BC7 framing: start/direction lock, bad-frame resync, opposite stop rejection, long-noise recovery and start-marker chatter passed");
}

static void test_small_capture(void)
{
    static const unsigned samples[] = {0, 3, 5, 1}; /* A, F, W, Z */
    static const uint32_t scales[] = {12U, 18U, 24U};
    unsigned scenarios = 0;
    for (unsigned sample = 0; sample < sizeof samples / sizeof samples[0]; sample++)
    for (unsigned scale = 0; scale < sizeof scales / sizeof scales[0]; scale++)
    for (unsigned reverse = 0; reverse < 2; reverse++)
    for (unsigned noisy = 0; noisy < 2; noisy++)
    {
        const sample_code_t * code = &SAMPLE_CODES[samples[sample]];
        uint32_t widths[31], n = 0, t = 1000U;
        int32_t position = 0;
        for (unsigned k = 0; k < 29; k++)
        {
            uint32_t width = (code->w[reverse ? 28-k : k] * scales[scale] + code->w[0] / 2U) / code->w[0];
            if (noisy && k == 12)
            { widths[n++] = width / 2U; widths[n++] = 1U; widths[n++] = width - width / 2U - 1U; }
            else { widths[n++] = width; }
        }
        g_tail = 0; s_events = 0;
        for (unsigned edge = 0; edge <= n; edge++)
        {
            g_ring[edge & EDGE_MASK] = (bc_edge_t){position, t, edge & 1U};
            bool accepted = process_code(edge + 1U, 0, false, NULL);
            if (edge < n) { assert(!accepted && s_events == 0); }
            else { assert(accepted && s_events == 1); }
            if (edge < n)
            {
                position += reverse ? -(int32_t)widths[edge] : (int32_t)widths[edge];
                t += (uint32_t)(((uint64_t)widths[edge] * 100000000U) / (CAR_BARCODE_SCAN_MM_S * POS_PER_MM_X100));
            }
        }
        assert(s_event.evt == NAV_EVT_BARCODE_VALID && code39_char((uint8_t)s_event.symbol) == code->expect);
        assert(s_event.cmd == (uint32_t)line_symbol_to_cmd(code->expect));
        scenarios++;
    }
    printf("BC8: %u small A/F/W/Z capture-to-command cases passed at unchanged scan speed\n", scenarios);
}

static void test_raw_diagnostics(void)
{
    raw_diag_init(1U);
    raw_diag_sample(1U, HAL_EDGE_BOTH, 0U); /* startup flags are not an interval */
    assert(g_raw_both_windows == 0 && g_raw_head == 0);
    raw_diag_sample(0U, HAL_EDGE_FALL, 1000U);
    raw_diag_sample(1U, HAL_EDGE_RISE, 2000U);
    raw_diag_sample(0U, HAL_EDGE_FALL, 6000U);
    assert(g_raw_head == 2 && (g_raw_pulses[0] & RAW_US_MASK) == 1000 && (g_raw_pulses[0] >> RAW_LEVEL_BIT) == 0);
    assert((g_raw_pulses[1] & RAW_US_MASK) == 4000 && (g_raw_pulses[1] >> RAW_LEVEL_BIT) == 1);
    assert(g_raw_fall_windows == 2 && g_raw_rise_windows == 1);
    raw_diag_sample(0U, HAL_EDGE_BOTH, 6500U);
    assert(g_raw_both_windows == 1 && g_raw_same_windows == 1 && g_raw_head == 2);
    raw_diag_report();
    assert(g_raw_tail == g_raw_head);
    raw_diag_init(1U);
    raw_diag_sample(0U, 0U, 0xFFFFFF00U);
    raw_diag_sample(1U, 0U, 0x100U);
    assert((g_raw_pulses[0] & RAW_US_MASK) == 512U); /* microsecond timer wrap */
    raw_diag_init(1U);
    for (unsigned k = 0; k < 300; k++)
    { raw_diag_sample(k & 1U, 0U, k * 500U); }
    assert(g_raw_head == RAW_MASK && g_raw_drops > 0 && g_raw_tail == 0);
    raw_diag_report();
    assert(g_raw_tail == g_raw_head); /* bounded drain despite overflow */
    /* Hidden edges stay diagnostic: they cannot manufacture a clean bar. */
    raw_diag_init(1U); s_raw = true; s_latched_edges = 0;
    g_sample_count = 0; g_sample_raw = 1; g_sample_raw_edges = 0;
    g_bhead = g_btail = g_bc_drops = 0;
    bs_init(&g_sampler, 1U, CAR_BARCODE_SCHMITT_K);
    barcode_sample_isr(1000U);
    s_latched_edges = HAL_EDGE_BOTH;
    barcode_sample_isr(1500U);
    assert(g_raw_same_windows == 1 && g_sample_raw_edges == 0 && g_bhead == 0);
    assert(g_sampler.committed == 1 && g_sampler.count == 0);
    /* Sampled 1 ms pulses remain visible diagnostically while the existing
     * filter rejects them. Stable 4 ms bars keep their original clean edge. */
    s_raw = false; barcode_sample_isr(2000U); barcode_sample_isr(2500U);
    s_raw = true; barcode_sample_isr(3000U); barcode_sample_isr(3500U);
    assert(g_raw_head == 1 && (g_raw_pulses[0] & RAW_US_MASK) == 1000U && g_bhead == 0);
    s_raw = false;
    for (unsigned k = 0; k < 8; k++) { barcode_sample_isr(4000U + k * 500U); }
    assert(g_bhead == 1 && g_bc_t_us[0] == 4000U);
    {   /* CR1: the level bit survives the bitmap ring for every slot. */
        bc_edge_t in = { 0 }, out = { 0 };
        for (uint32_t slot = 0U; slot < BC_RING; slot++)
        {
            in.pos = (int32_t)slot * 7 - 300; in.t_us = slot * 1000U + 3U; in.level = (slot * 5U) & 1U;
            bc_ring_put(slot, &in);
        }
        for (uint32_t slot = 0U; slot < BC_RING; slot++)
        {
            bc_ring_get(slot, &out);
            assert(out.pos == (int32_t)slot * 7 - 300 && out.t_us == slot * 1000U + 3U &&
                   out.level == ((slot * 5U) & 1U));
        }
    }
    puts("RAW1: sampled widths, sticky edge windows, hidden-pair isolation, timer wrap and bounded overflow passed");
}

static void test_runtime_alphabet_capture(void)
{
    /* Independent Code 39 wide/narrow fixtures, not the decoder's table. */
    char const *patterns[] = {
        "wnnnnwnnw", "nnwnnwnnw", "wnwnnwnnn", "nnnnwwnnw", "wnnnwwnnn",
        "nnwnwwnnn", "nnnnnwwnw", "wnnnnwwnn", "nnwnnwwnn", "nnnnwwwnn",
        "wnnnnnnww", "nnwnnnnww", "wnwnnnnwn", "nnnnwnnww", "wnnnwnnwn",
        "nnwnwnnwn", "nnnnnnwww", "wnnnnnwwn", "nnwnnnwwn", "nnnnwnwwn",
        "wwnnnnnnw", "nwwnnnnnw", "wwwnnnnnn", "nwnnwnnnw", "wwnnwnnnn", "nwwnwnnnn"
    };
    for (unsigned letter = 0; letter < 26; letter++)
    for (unsigned role = 0; role < 4; role++)
    for (unsigned reverse = 0; reverse < 2; reverse++)
    {
        uint8_t mapping[4];
        for (unsigned j = 0; j < 4; j++)
        { mapping[(role + j) % 4] = (uint8_t)('A' + (letter + j) % 26); }
        assert(barcode_map_apply(mapping));
        char const *parts[] = {"nwnnwnwnn", patterns[letter], "nwnnwnwnn"};
        uint32_t widths[29], n = 0, t = 1000U;
        for (unsigned part = 0; part < 3; part++)
        {
            if (part) { widths[n++] = 100U; }
            for (unsigned k = 0; k < 9; k++)
            { widths[n++] = parts[part][k] == 'w' ? 300U : 100U; }
        }
        g_tail = 0; s_events = 0;
        for (unsigned edge = 0; edge <= 29; edge++)
        {
            g_ring[edge] = (bc_edge_t){0, t, edge & 1U};
            if (edge < 29) { t += widths[reverse ? 28 - edge : edge] * 1000U; }
        }
        assert(process_code(30, 0, true, NULL));
        assert(s_events == 1 && s_event.evt == NAV_EVT_BARCODE_VALID);
        assert(code39_char((uint8_t)s_event.symbol) == (char)('A' + letter));
        assert(s_event.cmd == role + (unsigned)NAV_CMD_TURN_LEFT);
    }
    puts("Runtime mapping: 208 A-Z physical capture cases in all four roles and both scan directions passed");
}

static void test_normal_follow_growth(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        bool left = sign > 0;
        assert(line_init());
        for (int tick = 1; tick <= 20; tick++)
        {
            track_line(left, !left, CAR_PERIOD_LINE_MS, true);
            int32_t base = CAR_LINE_STEER_MM_S + tick * CAR_LINE_FOLLOW_STEER_GROWTH;
            int32_t boost = (tick >= 8) ? base * CAR_LINE_BEND_BOOST_PCT / 100 : 0;
            assert(g_line.steer == sign * (base + boost));
            assert(g_line.last_tape_steer == sign * base);
        }

        track_line(false, false, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == (g_line.last_tape_steer * (CAR_LINE_STEER_RELEASE_MS - (int32_t)CAR_PERIOD_LINE_MS)) /
                               CAR_LINE_STEER_RELEASE_MS);
        track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == sign * CAR_LINE_STEER_MAX_MM_S); /* 21 tape samples = 105 ms */

        for (int tick = 0; tick < 60; tick++)
        {
            track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        }
        assert(g_line.steer == sign * CAR_LINE_STEER_MAX_MM_S);
        track_line(false, false, CAR_PERIOD_LINE_MS, false);
        for (int tick = 0; tick < 20; tick++)
        {
            track_line(left, !left, CAR_PERIOD_LINE_MS, false);
        }
        assert(g_line.steer == sign * (CAR_LINE_STEER_MM_S + 20 * CAR_LINE_STEER_GROWTH));
    }
    puts("Bend response: both directions reach full correction in 105 ms of tape contact");
}

static void test_bend_hold(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        bool left = sign > 0;
        assert(line_init());
        track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        track_line(false, false, CAR_LINE_STEER_RELEASE_MS, true);
        assert(g_line.steer == 0); /* a single tape hit does not arm the hold */

        for (int tick = 0; tick < 15; tick++)
        {
            track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        }
        int32_t original = g_line.last_tape_steer;
        track_line(false, false, CAR_LINE_STEER_RELEASE_MS, true);
        assert(g_line.steer == original / 3);
        line_logic_t gap = g_line;

        track_line(false, false, CAR_LINE_BEND_HOLD_MS - CAR_LINE_STEER_RELEASE_MS - 10, true);
        assert(sign * g_line.steer > 0 && sign * g_line.steer < sign * gap.steer);
        track_line(false, false, 10, true);
        assert(g_line.steer == 0 && !g_line.lost);
        track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == sign * (CAR_LINE_STEER_MM_S + CAR_LINE_FOLLOW_STEER_GROWTH));

        g_line = gap;
        track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        int32_t resumed = sign * original + CAR_LINE_FOLLOW_STEER_GROWTH;
        assert(g_line.steer == sign * (resumed + resumed * CAR_LINE_BEND_BOOST_PCT / 100));

        g_line = gap;
        track_line(!left, left, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == -sign * (CAR_LINE_STEER_MM_S + CAR_LINE_FOLLOW_STEER_GROWTH));
        track_line(false, false, CAR_LINE_STEER_RELEASE_MS, true);
        assert(g_line.steer == 0); /* the old hold cannot reappear */

        g_line = gap;
        track_line(true, true, CAR_PERIOD_LINE_MS, true);
        track_line(false, false, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == 0); /* crossing clears the hold */
        track_line(left, !left, CAR_PERIOD_LINE_MS, true);
        assert(g_line.steer == sign * (CAR_LINE_STEER_MM_S + CAR_LINE_FOLLOW_STEER_GROWTH));

        g_line = gap;
        track_line(false, false, CAR_PERIOD_LINE_MS, false);
        assert(g_line.steer == 0); /* scan and recovery use their original steering */
    }
    puts("Bend hold: both directions, bounded fade, live sensor takeover, crossing and mode exit passed");
}

static void test_forward_scan_start_edge(void)
{
    /* COM7 capture. The raw log has the first duration but the old edge
     * gate discarded its encoder position, so model that width at 10 mm. */
    uint32_t const time_us[] = {
        316500,57500,647500,131500,439500,124000,172000,626500,232000,44000,
        573500,32000,283000,455500,283500,44500,299000,23500,559500,119000,
        206500,109000,498500,125000,438000,144500,160000,436500,160500
    };
    int32_t const distance_x10[] = {
        100,19,185,43,171,51,56,179,85,15,215,10,100,167,118,
        16,111,8,194,32,44,28,190,46,169,53,56,161,59
    };
    barcode_progress_t progress = {0};
    g_head = g_tail = 0U;
    s_events = 0U;
    edge_t edge = {0, 1000U, (uint32_t)!CAR_BARCODE_BLACK_LEVEL};
    assert(skip_barcode_edge(&progress, &edge, false)); /* suppress a trailing junction edge */
    assert(!skip_barcode_edge(&progress, &edge, true));
    edge.level ^= 1U;
    assert(!skip_barcode_edge(&progress, &edge, false)); /* still triggers backup */
    assert(!skip_barcode_edge(&progress, &edge, true));
    edge.level ^= 1U;

    int32_t distance = 0;
    for (unsigned k = 0; k < 29U; k++)
    {
        assert(!skip_barcode_edge(&progress, &edge, true));
        g_ring[g_head++] = edge;
        distance += distance_x10[k];
        edge.pos = (distance * POS_PER_MM_X100 + 500) / 1000;
        edge.t_us += time_us[k];
        edge.level ^= 1U;
    }
    assert(!skip_barcode_edge(&progress, &edge, true));
    g_ring[g_head++] = edge;

    g_tail = 1U;
    assert(!process_code(g_head, 0U, false, &progress) && s_events == 0U);
    g_tail = 0U;
    assert(process_code(g_head, 0U, false, &progress) && s_events == 1U);
    assert(s_event.evt == NAV_EVT_BARCODE_VALID && s_event.cmd == NAV_CMD_TURN_LEFT);
    assert(code39_char((uint8_t)s_event.symbol) == 'A');
    assert(progress.have_end && progress.end_pos == edge.pos);
    assert(skip_barcode_edge(&progress, &g_ring[0], true)); /* earlier label remains excluded */
    puts("Barcode forward start: COM7-derived frame decodes A with the first edge retained");
}

static void test_barcode_metric_fallback(void)
{
    static const struct
    {
        uint16_t distance_pattern;
        uint16_t time_pattern;
        bool     shorten_distance_bar;
        char     expected;
    } cases[] = {
        {0x109U, 0x109U, true,  'A'},  /* all edges present, distance rejects A */
        {0x109U, 0x109U, false, 'A'},  /* both measurements agree */
        {0x058U, 0x0D0U, false, '\0'} /* complete distance F and timestamp Z disagree */
    };

    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; k++)
    {
        uint16_t const distance[] = {0x094U, cases[k].distance_pattern, 0x094U};
        uint16_t const timing[] = {0x094U, cases[k].time_pattern, 0x094U};
        int32_t position = 0;
        uint32_t time = 1000U;
        g_tail = 0U;
        s_events = 0U;
        for (unsigned edge = 0; edge < 30U; edge++)
        {
            g_ring[edge] = (bc_edge_t){position, time, edge & 1U};
            if (edge == 29U) { break; }
            unsigned element = edge % 10U;
            uint32_t mask = (element < 9U) ? (1U << (8U - element)) : 0U;
            bool distance_wide = (distance[edge / 10U] & mask) != 0U;
            bool time_wide = (timing[edge / 10U] & mask) != 0U;
            time += time_wide ? 210000U : 70000U;
            position += (distance_wide && !(cases[k].shorten_distance_bar && edge == 10U)) ? 75 : 25;
        }

        assert((uint32_t)position * 100U / POS_PER_MM_X100 >= MIN_MOVE_FOR_POS_MM);
        barcode_progress_t progress = {0};
        assert(!process_code(29U, 0U, false, &progress) && s_events == 0U);
        assert(process_code(30U, 0U, false, &progress) && s_events == 1U);
        if (cases[k].expected != '\0')
        {
            assert(s_event.evt == NAV_EVT_BARCODE_VALID && s_event.cmd == NAV_CMD_TURN_LEFT);
            assert(code39_char((uint8_t)s_event.symbol) == cases[k].expected);
            assert(progress.have_end && progress.end_pos == g_ring[29].pos);
        }
        else
        {
            assert(s_event.evt == NAV_EVT_BARCODE_INVALID && s_event.cmd == NAV_CMD_NONE);
            assert(!progress.have_end);
        }
    }
    puts("Barcode timestamp fallback: complete A recovered, matching reads accepted, conflicting F/Z rejected");
}

int main(void)
{
#if !TM_WIFI_MQTT
    assert(line_init());
    assert(line_symbol_to_cmd('F') == NAV_CMD_TURN_LEFT);
    assert(line_symbol_to_cmd('Z') == NAV_CMD_TURN_RIGHT);
    assert(line_symbol_to_cmd('W') == NAV_CMD_STRAIGHT);
    assert(line_symbol_to_cmd('Y') == NAV_CMD_U_TURN);
    assert(line_symbol_to_cmd('A') == NAV_CMD_NONE);
    assert(line_symbol_to_cmd('X') == NAV_CMD_NONE);
    puts("USB startup mapping: F=left Z=right W=straight Y=U-turn passed");
#endif
    test_runtime_alphabet_capture();
    /* Use the regression suite's A/F/W/Z assignments for its fixtures. */
    assert(barcode_map_apply((uint8_t const *)"AFWZ"));
    test_forward_scan_start_edge();
    test_barcode_metric_fallback();
    test_normal_follow_growth();
    test_bend_hold();
    test_scan_handoff();
    test_full_queue_capture();
    test_junction_barcode_holdoff();
    test_barcode_fifo();
    test_compressed_bars_and_gaps();
    assert(line_init());
    test_small_capture();
    test_frame_resynchronisation();
    test_navigation_flow();
    {
        uint32_t missing_first[] = {51,140,64,164,55,49,163,52,51,56,
            53,48,172,168,46,165,57,47,56,47,53,163,42,172,54,58,171,51,258,131};
        uint32_t flat[29];
        code39_result_t result;
        assert(code39_find_letter(recorded_f, 31, &result, NULL));
        assert(result.data[0] == 'F' && result.reversed);
        assert(!code39_find_letter(missing_first, 30, &result, NULL));
        assert(!code39_decode(recorded_f, 28, &result));
        for (unsigned k = 0; k < 29; k++) { flat[k] = 100U; }
        assert(!code39_decode(flat, 29, &result));
        puts("BC5: recorded reverse F accepted; incomplete first attempt and ambiguous widths rejected");
    }
    {
        code39_result_t result;
        uint32_t ambiguous[29];
        assert(code39_decode(stationary_z, 29, &result) && result.data[0] == 'Z' && !result.reversed);
        assert(code39_find_letter(stationary_f, 31, &result, NULL) && result.data[0] == 'F' && result.reversed);
        for (unsigned k = 0; k < 29; k++) { ambiguous[k] = stationary_z[k]; }
        ambiguous[24] = 75000; /* only 1.385 vs narrow 54150: still reject */
        assert(!code39_decode(ambiguous, 29, &result));
        assert(!code39_decode(stationary_z, 28, &result));
        /* Borderline per-colour widths must not override a conflicting
         * global ranking. This synthetic *A* would pass without agreement. */
        for (unsigned k = 0; k < 29; k++)
        {
            bool wide = SAMPLE_CODES[0].w[k] > 100U;
            ambiguous[k] = (k % 2U == 0U) ? (wide ? 250U : 150U) : (wide ? 140U : 100U);
        }
        assert(!code39_decode(ambiguous, 29, &result));
        puts("BC6: recorded stationary Z/F accepted; below-margin, conflicting rankings and incomplete frames rejected");
    }
    unsigned sample, reverse, time_only, checks = 0;
    for (sample = 0; sample < sizeof SAMPLE_CODES / sizeof SAMPLE_CODES[0]; sample++)
    {
        for (reverse = 0; reverse < 2; reverse++)
        {
            for (time_only = 0; time_only < 2; time_only++)
            {
                unsigned k;
                int32_t position = 0;
                uint32_t time = 1000;
                g_tail = 0;
                s_events = 0;
                for (k = 0; k < 30; k++)
                {
                    g_ring[k] = (bc_edge_t){position, time, k & 1U};
                    if (k < 29)
                    {
                        uint32_t width = SAMPLE_CODES[sample].w[reverse ? (28-k) : k];
                        if (!time_only) { position += reverse ? -(int32_t)width : (int32_t)width; }
                        time += width * 1000U;
                    }
                }
                /* Partial frames neither publish nor discard their edges. */
                assert(!process_code(29, 0, false, NULL) && s_events == 0 && g_tail == 0);
                assert(process_code(30, 0, false, NULL));
                assert(s_events == 1 && s_event.evt == NAV_EVT_BARCODE_VALID);
                assert(code39_char((uint8_t)s_event.symbol) == SAMPLE_CODES[sample].expect);
                assert(s_event.cmd == (uint32_t)line_symbol_to_cmd(SAMPLE_CODES[sample].expect));
                assert(g_tail == 30);
                assert(!process_code(30, 0, false, NULL) && s_events == 1); /* no replay */
                checks++;
            }
        }
    }
    /* Incomplete final frame publishes an invalid scan, never a command. */
    g_tail = 0;
    s_events = 0;
    assert(process_code(28, 0, true, NULL));
    assert(s_events == 1 && s_event.evt == NAV_EVT_BARCODE_INVALID);
    /* A complete frame after five leading junk widths can resynchronise
     * without requiring a quiet gap. Test both optical traversal directions. */
    for (reverse = 0; reverse < 2; reverse++)
    {
        uint32_t t = 1000U;
        unsigned k;
        g_tail = 0;
        s_events = 0;
        for (k = 0; k < 35; k++)
        {
            g_ring[k] = (bc_edge_t){0, t, k & 1U};
            if (k < 5) { t += 10000U; }
            else if (k < 34)
            {
                unsigned j = k - 5;
                t += SAMPLE_CODES[0].w[reverse ? 28-j : j] * 1000U;
            }
        }
        assert(!process_code(34, 0, false, NULL) && s_events == 0 && g_tail == 0);
        assert(process_code(35, 0, false, NULL) && s_events == 1);
        assert(s_event.evt == NAV_EVT_BARCODE_VALID && code39_char((uint8_t)s_event.symbol) == 'A');
    }
    /* Final tolerant decode: leading junk plus a sub-millimetre chatter
     * pulse within the real sample. Merging must precede frame search. */
    {
        uint32_t widths[40], used = 0U, n = 0U;
        code39_result_t result;
        for (unsigned k = 0; k < 5; k++) { widths[n++] = 100U; }
        for (unsigned k = 0; k < 29; k++)
        {
            uint32_t width = SAMPLE_CODES[0].w[k] * 4U;
            if (k == 12)
            {
                widths[n++] = width / 2U;
                widths[n++] = 1U;
                widths[n++] = width - width / 2U - 1U;
            }
            else { widths[n++] = width; }
        }
        assert(code39_decode_scan(widths, n, 13U, &result, &used));
        assert(result.data[0] == 'A' && used == 29U);
    }
    /* Reproduce a 600 ms wide element while moving only 10 mm. BC2's
     * unconditional 400 ms cutoff would destroy this incomplete frame. */
    assert(capture_end_reason((uint32_t)POS_PER_MM_X100 / 10U, 600000U, 1000000U, 0U) == NULL);
    assert(capture_end_reason((uint32_t)POS_PER_MM_X100 / 10U, 2500000U, 3000000U, 0U) == NULL);
    assert(capture_end_reason(0, 1999999U, 3000000U, 3000000U) == NULL);
    assert(capture_end_reason(0, 2000000U, 3000000U, 3000000U) != NULL);
    assert(capture_end_reason((uint32_t)POS_PER_MM_X100, 100000U, 3000000U, 0U) != NULL);
    assert(capture_end_reason(0, 0, CAR_BARCODE_CAPTURE_MAX_MS * 1000U, 0U) != NULL);
    /* An isolated wide pulse must not masquerade as a junction. */
    g_tail = 0; s_events = 0;
    assert(process_code(2, 0, true, NULL));
    assert(s_events == 1 && s_event.evt == NAV_EVT_BARCODE_INVALID);
    /* A 4 ms bar survives BC2 filtering. A 1 ms pulse is rejected.
     * Exercise the actual bounded timer callback, including its output ring. */
    g_bhead = g_btail = 0;
    g_sample_count = 0;
    g_sample_raw = 1U;
    bs_init(&g_sampler, 1U, CAR_BARCODE_SCHMITT_K);
    s_raw = false;
    for (unsigned k = 0; k < 8; k++) { barcode_sample_isr(1000U + k * 500U); }
    s_raw = true;
    for (unsigned k = 0; k < 8; k++) { barcode_sample_isr(5000U + k * 500U); }
    assert(g_bhead == 2 && g_bc_t_us[0] == 1000U && g_bc_t_us[1] == 5000U);
    assert(g_sample_min_us == 500U && g_sample_max_us == 500U);
    s_raw = false;
    barcode_sample_isr(9000U); barcode_sample_isr(9500U);
    s_raw = true;
    for (unsigned k = 0; k < 8; k++) { barcode_sample_isr(10000U + k * 500U); }
    assert(g_bhead == 2 && g_sample_raw_edges == 4);
    printf("barcode capture: %u real-sample direction/unit cases + incomplete frame passed\n", checks);
    puts("BC2 callback: 4 ms bar captured, 1 ms glitch rejected, timing counters passed");
    puts("BC3 capture: leading junk in both directions, slow-moving/stalled gaps, hard limit and isolated pulse passed");
    /* Regression from the supplied run: white/white must not interrupt an
     * eleven-second moving barcode traversal that still has fresh edges. */
    {
        line_cfg_t cfg = {14, 1, 50, 4000, true, 120};
        line_logic_init(&g_line, &cfg);
        for (uint32_t ms = 0; ms < 11000U; ms += 5U)
        {
            assert(protect_scan(true, true, ms * 1000U, 100000U, false, false));
            line_logic_step(&g_line, false, false, 5);
            assert(!g_line.lost && g_line.steer == 0);
        }
        assert(!protect_scan(true, true, 31000000U, 0, false, false));
        assert(!protect_scan(true, true, 12000000U, 2100000U, false, false));
        for (unsigned k = 0; k < 800; k++) { line_logic_step(&g_line, false, false, 5); }
        assert(g_line.lost); /* normal ambiguity guard remains after scan */
    }
    {
        uint32_t w[] = {57,53,160,49,196,53,57,158,57,46,
                        166,54,58,162,56,53,51,61,155,55,
                        55,55,165,55,165,55,55,165,55};
        code39_result_t result;
        assert(!code39_decode(w, 20, &result)); /* observed prefix alone is insufficient */
        assert(code39_decode(w, 29, &result) && result.data[0] == 'A' && result.reversed);
    }
    puts("BC4: long scan preserves line steering, stale scan releases guard, full stop marker still required");
    test_raw_diagnostics();
    return 0;
}
