/* Host unit tests for the shared CR1 foundation.
 * Build/run:  make -C testing/host
 * Runs on a PC (gcc), no hardware needed.  Exit code 0 = all passed.      */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <inttypes.h>

#include "car_pins.h"
#include "car_types.h"
#include "car_atomic.h"
#include "bitpack.h"
#include "telem_codec.h"

static int g_fail = 0;
static int g_pass = 0;
#define CHECK(c) do { if (c) { g_pass++; } else { g_fail++;                     \
    printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ---------- "before" representation, for the CR1 comparison table -------
 * This is what the design review implied before CR1: one int per field,
 * an enum per state, separate bools/ints per fault, JSON on MQTT.          */
typedef struct { int op; int speed; int distance_mm; int angle_deg; int seq; } legacy_motion_cmd_t;
typedef struct { int state; int done_seq; int complete; int stall_l; int stall_r;
                 int enc_l; int enc_r; int speed; } legacy_motion_status_t;
typedef struct { int evt; int cmd; char symbol; int ir1; int ir2; int ir3; } legacy_nav_event_t;
typedef struct { int evt; float height_mm; int valid; int provisional; float heading; } legacy_terrain_event_t;
typedef struct { int detected; float distance_cm; int valid_count; } legacy_obstacle_event_t;
typedef struct { int action; float width_cm; float clear_l; float clear_r; } legacy_avoid_req_t;
typedef struct { char cmd[16]; } legacy_command_event_t;  /* parsed token */
typedef struct { int stall_l, stall_r, enc_l, enc_r, imu, collision, no_echo,
                 servo, no_route, line_tmo, ir, wifi, mqtt; } legacy_faults_t;
typedef struct { int mission, nav, terrain, comms, motion; legacy_faults_t f; } legacy_status_t;

static void test_bitpack(void)
{
    uint8_t   buf[8];
    bitpack_t w;
    bitpack_t r;

    bitpack_init(&w, buf, sizeof buf);
    bitpack_put(&w, 0x5U, 3U);
    bitpack_put(&w, 0xFFFFFFFFUL, 32U);
    bitpack_put_signed(&w, -1024, 11U);
    bitpack_put(&w, 0x1FFU, 4U);           /* value wider than field: masked */
    CHECK(!w.b_error);
    CHECK(bitpack_bytes_used(&w) == 7U);   /* 3+32+11+4 = 50 bits -> 7 bytes */

    bitpack_init_reader(&r, buf, sizeof buf);
    CHECK(bitpack_get(&r, 3U) == 0x5U);
    CHECK(bitpack_get(&r, 32U) == 0xFFFFFFFFUL);
    CHECK(bitpack_get_signed(&r, 11U) == -1024);
    CHECK(bitpack_get(&r, 4U) == 0xFU);

    bitpack_init(&w, buf, 1U);
    bitpack_put(&w, 0U, 9U);               /* overflow must be flagged      */
    CHECK(w.b_error);
}

static telem_sample_t make_sample(void)
{
    telem_sample_t s;
    memset(&s, 0, sizeof s);
    s.seq = 200U; s.time_ms = 123456U;
    s.mission = MISSION_OPERATIONAL; s.nav = NAV_OBSTACLE_BYPASS;
    s.terrain = TERRAIN_HUMP_PEAK;
    s.speed_l_mm_s = 345; s.speed_r_mm_s = -287;
    s.enc_l = 70000; s.enc_r = -5;
    s.ir_raw = 0x5U; s.barcode_symbol = 10U; s.last_nav_cmd = NAV_CMD_U_TURN;
    s.hump_peak_mm = 37U; s.obstacle_cm = CAR_US_NO_ECHO_CM;
    s.distance_mm = 98765U; s.faults = FAULT_WIFI_LOSS | FAULT_US_NO_ECHO;
    return s;
}

static void test_telemetry(void)
{
    uint8_t        buf[64];
    telem_sample_t s = make_sample();
    telem_sample_t d;

    CHECK(telem_encode(&s, buf, sizeof buf) == TELEM_FRAME_BYTES);
    CHECK(telem_decode(buf, TELEM_FRAME_BYTES, &d));
    CHECK(d.seq == s.seq && d.time_ms == s.time_ms);
    CHECK(d.mission == s.mission && d.nav == s.nav && d.terrain == s.terrain);
    CHECK(d.speed_l_mm_s == 345 && d.speed_r_mm_s == -287);
    CHECK(d.enc_l == (70000 & 0xFFFF));                /* sent modulo 2^16 */
    CHECK((uint16_t)d.enc_r == (uint16_t)-5);
    CHECK(d.ir_raw == 5U && d.barcode_symbol == 10U && d.last_nav_cmd == NAV_CMD_U_TURN);
    CHECK(d.hump_peak_mm == 37U && d.obstacle_cm == CAR_US_NO_ECHO_CM);
    CHECK(d.distance_mm == 98765U && d.faults == s.faults);
    {   /* golden vector for tools/telem_decode.py --selftest */
        uint16_t i;
        printf("golden telemetry frame: ");
        for (i = 0U; i < TELEM_FRAME_BYTES; i++) { printf("%02x", buf[i]); }
        printf("\n");
    }

    /* Saturation: out-of-range values clamp, never corrupt neighbours. */
    s.speed_l_mm_s = 5000; s.speed_r_mm_s = -5000; s.obstacle_cm = 9999U;
    s.distance_mm = 0xFFFFFFFFUL;
    CHECK(telem_encode(&s, buf, sizeof buf) == TELEM_FRAME_BYTES);
    CHECK(telem_decode(buf, TELEM_FRAME_BYTES, &d));
    CHECK(d.speed_l_mm_s == 1023 && d.speed_r_mm_s == -1024);
    CHECK(d.obstacle_cm == CAR_US_NO_ECHO_CM && d.distance_mm == 131071U);
    CHECK(d.faults == make_sample().faults);           /* neighbour intact */

    /* Rejections. */
    CHECK(!telem_decode(buf, TELEM_FRAME_BYTES - 1U, &d));
    buf[0] ^= 0xE0U;                                   /* wrong version    */
    CHECK(!telem_decode(buf, TELEM_FRAME_BYTES, &d));
    CHECK(telem_encode(&s, buf, 10U) == 0U);           /* small buffer     */
}

/* Receiver-side unwrap of the 16-bit modular encoder count. */
static int32_t unwrap(int32_t prev_full, uint16_t prev_raw, uint16_t raw)
{
    return prev_full + (int16_t)(uint16_t)(raw - prev_raw);
}

static void test_encoder_unwrap(void)
{
    int32_t  full = 0; uint16_t raw = 0U; int32_t truth = 0; int i;
    /* 600 frames, +900 counts per frame, crossing the 16-bit wrap many times. */
    for (i = 0; i < 600; i++)
    {
        uint16_t now;
        truth += 900; now = (uint16_t)(truth & 0xFFFF);
        full = unwrap(full, raw, now); raw = now;
    }
    CHECK(full == truth);
    /* Reverse direction across zero. */
    truth = full;
    for (i = 0; i < 300; i++)
    {
        uint16_t now;
        truth -= 1700; now = (uint16_t)(truth & 0xFFFF);
        full = unwrap(full, raw, now); raw = now;
    }
    CHECK(full == truth);
}

static void test_heartbeat_command(void)
{
    uint8_t     buf[16];
    heartbeat_t h = { 7U, 4000000000UL, COMMS_BACKOFF, MISSION_PAUSED, FAULT_MQTT_LOSS };
    heartbeat_t hd;
    command_t   c = { 42U, REMOTE_CMD_EMERGENCY_STOP };
    command_t   cd;

    CHECK(heartbeat_encode(&h, buf, sizeof buf) == HEARTBEAT_FRAME_BYTES);
    CHECK(heartbeat_decode(buf, HEARTBEAT_FRAME_BYTES, &hd));
    CHECK(hd.seq == 7U && hd.uptime_ms == 4000000000UL && hd.comms == COMMS_BACKOFF);
    CHECK(hd.mission == MISSION_PAUSED && hd.faults == FAULT_MQTT_LOSS);

    CHECK(command_encode(&c, buf, sizeof buf) == COMMAND_FRAME_BYTES);
    CHECK(command_decode(buf, COMMAND_FRAME_BYTES, &cd));
    CHECK(cd.seq == 42U && cd.cmd == REMOTE_CMD_EMERGENCY_STOP);

    /* Untrusted input: garbage, wrong type, NONE and unknown commands. */
    {
        uint8_t junk[3] = { 0xFFU, 0xFFU, 0xFFU };
        CHECK(!command_decode(junk, 3U, &cd));
        CHECK(!command_decode(buf, 2U, &cd));
        c.cmd = REMOTE_CMD_NONE;
        (void)command_encode(&c, buf, sizeof buf);
        CHECK(!command_decode(buf, 3U, &cd));
        buf[1] = 0U; buf[2] = 0xE0U;                   /* cmd = 7 (unknown) */
        CHECK(!command_decode(buf, 3U, &cd));
        (void)heartbeat_encode(&h, buf, sizeof buf);
        CHECK(!command_decode(buf, 3U, &cd));          /* wrong frame type */
    }
}

static void test_atomic_fields(void)
{
    volatile uint32_t word = 0U;

    car_atomic_write_field(&word, SYS_MISSION_MASK, SYS_MISSION_SHIFT, MISSION_FAULT);
    car_atomic_write_field(&word, SYS_COMMS_MASK, SYS_COMMS_SHIFT, COMMS_CONNECTED);
    car_atomic_set_bits(&word, (uint32_t)FAULT_IMU << SYS_FAULT_SHIFT);
    car_atomic_write_field(&word, SYS_NAV_MASK, SYS_NAV_SHIFT, 0xFFU); /* too wide */
    CHECK(car_atomic_read_field(&word, SYS_MISSION_MASK, SYS_MISSION_SHIFT) == MISSION_FAULT);
    CHECK(car_atomic_read_field(&word, SYS_COMMS_MASK, SYS_COMMS_SHIFT) == COMMS_CONNECTED);
    CHECK(car_atomic_read_field(&word, SYS_NAV_MASK, SYS_NAV_SHIFT) == 7U);
    CHECK(car_atomic_read_field(&word, SYS_TERRAIN_MASK, SYS_TERRAIN_SHIFT) == 0U);
    CHECK(car_atomic_read_field(&word, SYS_FAULT_MASK, SYS_FAULT_SHIFT) == FAULT_IMU);
    car_atomic_clear_bits(&word, (uint32_t)FAULT_IMU << SYS_FAULT_SHIFT);
    CHECK(car_atomic_read_field(&word, SYS_FAULT_MASK, SYS_FAULT_SHIFT) == 0U);
}

static void test_queue_msg_layout(void)
{
    motion_cmd_msg_t m = { 0 };
    m.op = MOTION_OP_STEER; m.speed = 1023U; m.arg = MOTION_STEER_BIAS - 300U; m.seq = 15U;
    CHECK(m.op == MOTION_OP_STEER && m.speed == 1023U && m.seq == 15U);
    CHECK((int32_t)m.arg - (int32_t)MOTION_STEER_BIAS == -300);
}

static int json_len(void)
{
    /* FR17 JSON at realistic worst-case values (what NFR10 had to bound). */
    char buf[300];
    return snprintf(buf, sizeof buf,
        "{\"timestamp\":%" PRIu32 ",\"robot_state\":\"%s\",\"left_motor_speed\":%d,"
        "\"right_motor_speed\":%d,\"left_encoder_count\":%" PRId32 ","
        "\"right_encoder_count\":%" PRId32 ",\"line_status\":\"%s\","
        "\"hump_peak\":%.1f,\"obstacle_distance\":%.1f}",
        (uint32_t)16777215UL, "OBSTACLE_BYPASS", -1024, -1024,
        (int32_t)-2000000, (int32_t)-2000000, "LEFT_OF_LINE", 254.0, 400.0);
}

static void report_cr1(void)
{
    int legacy_q = (int)(sizeof(legacy_motion_cmd_t) + sizeof(legacy_motion_status_t) +
                         sizeof(legacy_nav_event_t) + sizeof(legacy_terrain_event_t) +
                         sizeof(legacy_obstacle_event_t) + sizeof(legacy_avoid_req_t) +
                         sizeof(legacy_command_event_t));
    int new_q = 7 * 4;
    int jl = json_len();

    printf("\nCR1 size comparison (host-computed; RP2040 int = 4 B, same as host)\n");
    printf("  %-28s %8s %8s\n", "item", "before", "after");
    printf("  %-28s %8zu %8zu\n", "motion_cmd msg", sizeof(legacy_motion_cmd_t), sizeof(motion_cmd_msg_t));
    printf("  %-28s %8zu %8zu\n", "motion_status msg", sizeof(legacy_motion_status_t), sizeof(motion_status_msg_t));
    printf("  %-28s %8zu %8zu\n", "nav_event msg", sizeof(legacy_nav_event_t), sizeof(nav_event_msg_t));
    printf("  %-28s %8zu %8zu\n", "terrain_event msg", sizeof(legacy_terrain_event_t), sizeof(terrain_event_msg_t));
    printf("  %-28s %8zu %8zu\n", "obstacle_event msg", sizeof(legacy_obstacle_event_t), sizeof(obstacle_event_msg_t));
    printf("  %-28s %8zu %8zu\n", "avoidance_req msg", sizeof(legacy_avoid_req_t), sizeof(avoidance_req_msg_t));
    printf("  %-28s %8zu %8zu\n", "command_event msg", sizeof(legacy_command_event_t), sizeof(command_event_msg_t));
    printf("  %-28s %8d %8d\n", "all 7 queue msgs", legacy_q, new_q);
    printf("  %-28s %8zu %8zu\n", "shared status + faults", sizeof(legacy_status_t), sizeof(uint32_t));
    printf("  %-28s %8d %8u\n", "telemetry payload (MQTT)", jl, TELEM_FRAME_BYTES);
    printf("  %-28s %8d %8u\n", "heartbeat payload (MQTT)",
           (int)strlen("{\"status\":\"ALIVE\",\"uptime_ms\":4294967295}"), HEARTBEAT_FRAME_BYTES);
    printf("  %-28s %8d %8u\n", "command payload (MQTT)",
           (int)strlen("EMERGENCY_STOP"), COMMAND_FRAME_BYTES);
    printf("  telemetry airtime at 10 Hz: %d B/s -> %u B/s\n", jl * 10, TELEM_FRAME_BYTES * 10U);
    CHECK(jl <= 256);   /* sanity: the old NFR10 bound held */
}

int main(void)
{
    test_bitpack();
    test_telemetry();
    test_encoder_unwrap();
    test_heartbeat_command();
    test_atomic_fields();
    test_queue_msg_layout();
    report_cr1();
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
