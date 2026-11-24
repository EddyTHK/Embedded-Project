/** @file subsystem1_test.c
 * @brief Non-actuating on-target checks; execution requires explicit hardware
 * approval.
 *
 * Built only into the test image (make TEST=1 -> APP_TEST=1). The normal
 * firmware compiles this file to nothing. Every check uses the pure codec
 * functions only: no radio, no MQTT, no shared variable is touched.
 */
#include "subsystem1_test.h"
#include "subsystem1.h"
#include "../test_report.h"
#include "bitpack.h"
#include "telem_codec.h"

#if APP_TEST
void
subsystem1_test (void)
{
    TEST_INIT();
    command_t             input  = { 0 };
    command_t             output = { 0 };
    uint8_t               bytes[COMMAND_FRAME_BYTES];
    static telem_sample_t sample;
    static telem_sample_t decoded;
    static uint8_t        frame[TELEM_FRAME_BYTES];
    heartbeat_t           beat     = { 0 };
    heartbeat_t           beat_out = { 0 };
    uint8_t               beat_bytes[HEARTBEAT_FRAME_BYTES];
    bitpack_t             pack;
    uint8_t               one_byte[1];
    uint8_t               two_bytes[2];

    input.cmd = REMOTE_CMD_PAUSE;
    input.seq = 17U;
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK("S1-U01",
               command_encode(&input, bytes, sizeof(bytes)) ==
                       COMMAND_FRAME_BYTES &&
                   command_decode(bytes, sizeof(bytes), &output) &&
                   output.cmd == input.cmd && output.seq == input.seq,
               "binary command round trip");

    /* Telemetry frame: every field survives encode + decode in 21 bytes. */
    sample.seq            = 200U;
    sample.time_ms        = 123456U;
    sample.mission        = MISSION_OPERATIONAL;
    sample.nav            = NAV_OBSTACLE_BYPASS;
    sample.terrain        = TERRAIN_HUMP_PEAK;
    sample.speed_l_mm_s   = 345;
    sample.speed_r_mm_s   = -287;
    sample.enc_l          = 70000;
    sample.enc_r          = -5;
    sample.ir_raw         = 5U;
    sample.barcode_symbol = 10U;
    sample.last_nav_cmd   = NAV_CMD_U_TURN;
    sample.hump_peak_mm   = 37U;
    sample.obstacle_cm    = 123U;
    sample.distance_mm    = 98765U;
    /* Cast: constant fits car_fault_t. */
    sample.faults = (car_fault_t)(FAULT_IMU | FAULT_WIFI_LOSS);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK(
        "S1-U02",
        (TELEM_FRAME_BYTES == telem_encode(&sample, frame, sizeof(frame))) &&
            telem_decode(frame, TELEM_FRAME_BYTES, &decoded) &&
            (decoded.mission == sample.mission) &&
            (decoded.nav == sample.nav) &&
            (decoded.terrain == sample.terrain) &&
            (345 == decoded.speed_l_mm_s) && (-287 == decoded.speed_r_mm_s) &&
            ((70000 & 0xFFFF) == decoded.enc_l) && (5U == decoded.ir_raw) &&
            (10U == decoded.barcode_symbol) &&
            (NAV_CMD_U_TURN == decoded.last_nav_cmd) &&
            (37U == decoded.hump_peak_mm) && (123U == decoded.obstacle_cm) &&
            (98765U == decoded.distance_mm) &&
            (decoded.faults == sample.faults),
        "telemetry frame round trip, 21 bytes");

    /* Out-of-range values saturate and never spill into the next field. */
    sample.speed_l_mm_s = 5000;
    sample.speed_r_mm_s = -5000;
    sample.obstacle_cm  = 900U;
    sample.distance_mm  = 999999U;
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_CHECK(
        "S1-U03",
        (TELEM_FRAME_BYTES == telem_encode(&sample, frame, sizeof(frame))) &&
            telem_decode(frame, TELEM_FRAME_BYTES, &decoded) &&
            (1023 == decoded.speed_l_mm_s) && (-1024 == decoded.speed_r_mm_s) &&
            (CAR_US_NO_ECHO_CM == decoded.obstacle_cm) &&
            (131071U == decoded.distance_mm) &&
            (decoded.faults == sample.faults),
        "telemetry fields saturate at their limits");

    beat.seq       = 7U;
    beat.uptime_ms = 4000000000UL;
    beat.comms     = COMMS_BACKOFF;
    beat.mission   = MISSION_PAUSED;
    /* Cast: constant fits car_fault_t. */
    beat.faults = FAULT_MQTT_LOSS;
    /* Casts: constant fits car_fault_t; string literal passed as the T-Monitor
     * UB pointer type. */
    TEST_CHECK(
        "S1-U04",
        (HEARTBEAT_FRAME_BYTES ==
         heartbeat_encode(&beat, beat_bytes, sizeof(beat_bytes))) &&
            heartbeat_decode(beat_bytes, HEARTBEAT_FRAME_BYTES, &beat_out) &&
            (4000000000UL == beat_out.uptime_ms) &&
            (COMMS_BACKOFF == beat_out.comms) &&
            (MISSION_PAUSED == beat_out.mission) &&
            (FAULT_MQTT_LOSS == beat_out.faults),
        "heartbeat frame round trip, 9 bytes");

    /* Untrusted command frames: short, unknown command, wrong version. */
    /* Cast: result deliberately unused. */
    (void)command_encode(&input, bytes, sizeof(bytes));
    {
        bool    b_short_ok = command_decode(bytes, 2U, &output);
        uint8_t unknown[COMMAND_FRAME_BYTES];
        uint8_t wrong_version[COMMAND_FRAME_BYTES];

        unknown[0] = bytes[0];
        unknown[1] = 0U;
        unknown[2] = 0xE0U; /* command field = 7 (no such command) */
        wrong_version[0] =
            (uint8_t)(bytes[0] ^ 0xE0U); /* flips the 3 version bits */
        wrong_version[1] = bytes[1];
        wrong_version[2] = bytes[2];
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S1-U05",
                   !b_short_ok && !command_decode(unknown, 3U, &output) &&
                       !command_decode(wrong_version, 3U, &output),
                   "invalid command frames rejected");
    }

    /* Bit packer: overflow flagged, signed field round trip. */
    bitpack_init(&pack, one_byte, sizeof(one_byte));
    bitpack_put(&pack, 0U, 9U);
    {
        bool    b_overflow = pack.b_error;
        int32_t value;

        bitpack_init(&pack, two_bytes, sizeof(two_bytes));
        bitpack_put_signed(&pack, -5, 11U);
        bitpack_init_reader(&pack, two_bytes, sizeof(two_bytes));
        value = bitpack_get_signed(&pack, 11U);
        /* Cast: string literal passed as the T-Monitor UB pointer type. */
        TEST_CHECK("S1-U06", b_overflow && (-5 == value),
                   "bit packer overflow flag and signed field");
    }

    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    TEST_SUMMARY("subsystem1");
}
#endif

/*** end of file ***/
