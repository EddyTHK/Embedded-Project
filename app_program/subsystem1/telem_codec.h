/** @file telem_codec.h
 *
 * @brief Compact binary MQTT payloads (Change Requirement 1).
 *
 * Replaces the JSON payloads of FR17/FR20/NFR10.  Every frame starts with a
 * one-byte header: 3-bit format version + 5-bit frame type.  Fields follow
 * MSB-first with the exact widths listed below.  No CRC is added: MQTT runs
 * over TCP, which already guarantees integrity and ordering, so a CRC would
 * spend bits without adding protection.
 *
 *   Topic            Frame            Direction   Size
 *   robot/telemetry  TELEMETRY (1)    car -> PC   21 bytes (was ~200 JSON)
 *   robot/status     HEARTBEAT (2)    car -> PC    9 bytes
 *   robot/cmd        COMMAND   (3)    PC -> car    3 bytes
 */
#ifndef TELEM_CODEC_H
#define TELEM_CODEC_H

#include <stdint.h>
#include <stdbool.h>
#include "car_types.h"

#define TELEM_FORMAT_VERSION (1U)

typedef enum
{
    FRAME_TELEMETRY = 1,
    FRAME_HEARTBEAT = 2,
    FRAME_COMMAND   = 3
} frame_type_t;

/* ---- Field widths in bits (single definition shared by enc/dec/docs) --- */
#define TF_VERSION_BITS (3U)
#define TF_TYPE_BITS    (5U)
#define TF_SEQ_BITS     (8U)  /* wraps; PC detects dropped frames (NFR8) */
#define TF_TIME_BITS    (24U) /* ms since boot, wraps every 4.66 h       */
#define TF_SPEED_BITS   (11U) /* signed mm/s, -1024..+1023               */
#define TF_ENC_BITS     (16U) /* modular count, see note below           */
#define TF_IR_BITS      (3U)  /* raw DOUT: line1, line2, barcode         */
#define TF_DIST_BITS    (17U) /* mm travelled, 0..131071 (131 m)         */
#define TF_UPTIME_BITS  (32U) /* heartbeat uptime_ms (FR20), 49.7 days   */

/* Encoder counts (FR17) are sent modulo 2^16.  The receiver unwraps them by
 * taking the signed 16-bit difference between consecutive frames, which is
 * exact as long as fewer than 32768 counts occur per frame.  At a 100 ms
 * frame period that allows 327,680 counts/s - orders of magnitude above any
 * N20 encoder rate - and still holds through several consecutive drops.    */

/** Unpacked telemetry sample (natural C types, used only on the stack). */
typedef struct
{
    uint8_t         seq;
    uint32_t        time_ms;
    mission_state_t mission;
    nav_state_t     nav;
    terrain_state_t terrain;
    int16_t         speed_l_mm_s;
    int16_t         speed_r_mm_s;
    int32_t         enc_l; /* full count on the car, sent mod 2^16 */
    int32_t         enc_r;
    uint8_t         ir_raw;         /* 3 bits                               */
    uint8_t         barcode_symbol; /* 0..42, CAR_BARCODE_NONE = 63         */
    nav_cmd_t       last_nav_cmd;
    uint8_t         hump_peak_mm; /* CAR_HUMP_INVALID_MM = no estimate    */
    uint16_t        obstacle_cm;  /* CAR_US_NO_ECHO_CM = no echo          */
    uint32_t        distance_mm;
    car_fault_t     faults;
} telem_sample_t;

typedef struct
{
    uint8_t         seq;
    uint32_t        uptime_ms;
    comms_state_t   comms;
    mission_state_t mission;
    car_fault_t     faults;
} heartbeat_t;

typedef struct
{
    uint8_t      seq;
    remote_cmd_t cmd;
} command_t;

/* Exact frame sizes in bytes (verified by the host unit test). */
#define TELEM_FRAME_BYTES     (21U)
#define HEARTBEAT_FRAME_BYTES (9U)
#define COMMAND_FRAME_BYTES   (3U)

uint16_t telem_encode(telem_sample_t const * p_s, uint8_t * p_out,
                      uint16_t cap);
bool     telem_decode(uint8_t const * p_in, uint16_t len, telem_sample_t * p_s);
uint16_t heartbeat_encode(heartbeat_t const * p_h, uint8_t * p_out,
                          uint16_t cap);
bool heartbeat_decode(uint8_t const * p_in, uint16_t len, heartbeat_t * p_h);
uint16_t command_encode(command_t const * p_c, uint8_t * p_out, uint16_t cap);
bool     command_decode(uint8_t const * p_in, uint16_t len, command_t * p_c);

#endif /* TELEM_CODEC_H */

/*** end of file ***/
