/** @file telem_codec.c
 *
 * @brief Compact binary MQTT payload encode/decode (see telem_codec.h).
 *
 * Out-of-range inputs are saturated (encoder) or rejected (decoder), so a
 * bad value can never spill into a neighbouring field.
 */
#include "telem_codec.h"
#include "bitpack.h"

#define SPEED_MIN (-(int32_t)(1L << (TF_SPEED_BITS - 1U)))      /* -1024 */
#define SPEED_MAX ((int32_t)((1L << (TF_SPEED_BITS - 1U)) - 1)) /* +1023 */
#define DIST_MAX  ((1UL << TF_DIST_BITS) - 1UL)
#define TIME_MASK ((1UL << TF_TIME_BITS) - 1UL)
#define ENC_MASK  ((1UL << TF_ENC_BITS) - 1UL)
#define IR_MASK   ((1UL << TF_IR_BITS) - 1UL)

static int32_t
clamp_s32 (int32_t value, int32_t lo_val, int32_t hi_val)
{
    int32_t result = value;

    if (result < lo_val)
    {
        result = lo_val;
    }
    else if (result > hi_val)
    {
        result = hi_val;
    }
    else
    {
        /* in range */
    }

    return (result);
}

static uint32_t
clamp_u32 (uint32_t value, uint32_t hi_val)
{
    return ((value > hi_val) ? hi_val : value);
}

static void
put_header (bitpack_t * p_bp, frame_type_t type)
{
    bitpack_put(p_bp, TELEM_FORMAT_VERSION, TF_VERSION_BITS);
    /* Cast: every frame_type_t value fits uint32_t. */
    bitpack_put(p_bp, (uint32_t)type, TF_TYPE_BITS);
}

static bool
check_header (bitpack_t * p_bp, frame_type_t type)
{
    uint32_t version = bitpack_get(p_bp, TF_VERSION_BITS);
    uint32_t got     = bitpack_get(p_bp, TF_TYPE_BITS);

    /* Cast: every frame_type_t value fits uint32_t. */
    return ((TELEM_FORMAT_VERSION == version) && (got == (uint32_t)type));
}

/* ======================================================================== */

uint16_t
telem_encode (telem_sample_t const * p_s, uint8_t * p_out, uint16_t cap)
{
    bitpack_t bitpack;

    if (cap < TELEM_FRAME_BYTES)
    {
        return (0U);
    }

    bitpack_init(&bitpack, p_out, TELEM_FRAME_BYTES);
    put_header(&bitpack, FRAME_TELEMETRY);
    bitpack_put(&bitpack, p_s->seq, TF_SEQ_BITS);
    bitpack_put(&bitpack, p_s->time_ms & TIME_MASK, TF_TIME_BITS);
    /* Cast: every mission_state_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_s->mission, MISSION_STATE_BITS);
    /* Cast: every nav_state_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_s->nav, NAV_STATE_BITS);
    /* Cast: every terrain_state_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_s->terrain, TERRAIN_STATE_BITS);
    /* Cast: constant fits int32_t. */
    bitpack_put_signed(&bitpack,
                       clamp_s32(p_s->speed_l_mm_s, SPEED_MIN, SPEED_MAX),
                       TF_SPEED_BITS);
    /* Cast: constant fits int32_t. */
    bitpack_put_signed(&bitpack,
                       clamp_s32(p_s->speed_r_mm_s, SPEED_MIN, SPEED_MAX),
                       TF_SPEED_BITS);
    /* Cast: two's complement bit pattern, masked to the 16-bit field (count
     * mod 2^16). */
    bitpack_put(&bitpack, (uint32_t)p_s->enc_l & ENC_MASK, TF_ENC_BITS);
    /* Casts: two's complement bit pattern, masked to the 16-bit field (count
     * mod 2^16). */
    bitpack_put(&bitpack, (uint32_t)p_s->enc_r & ENC_MASK, TF_ENC_BITS);
    /* Cast: widening, uint8_t always fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_s->ir_raw & IR_MASK, TF_IR_BITS);
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    bitpack_put(&bitpack, clamp_u32(p_s->barcode_symbol, CAR_BARCODE_NONE),
                CAR_BARCODE_BITS);
    /* Cast: every nav_cmd_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_s->last_nav_cmd, NAV_CMD_BITS);
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    bitpack_put(&bitpack, p_s->hump_peak_mm, CAR_HUMP_BITS);
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    bitpack_put(&bitpack, clamp_u32(p_s->obstacle_cm, CAR_US_NO_ECHO_CM),
                CAR_US_BITS);
    bitpack_put(&bitpack, clamp_u32(p_s->distance_mm, DIST_MAX), TF_DIST_BITS);
    bitpack_put(&bitpack, p_s->faults, FAULT_BITS);

    return (bitpack.b_error ? 0U : TELEM_FRAME_BYTES);
}

bool
telem_decode (uint8_t const * p_in, uint16_t len, telem_sample_t * p_s)
{
    bitpack_t bitpack;
    uint32_t  v_val;

    if (len != TELEM_FRAME_BYTES)
    {
        return (false);
    }

    bitpack_init_reader(&bitpack, p_in, len);
    if (!check_header(&bitpack, FRAME_TELEMETRY))
    {
        return (false);
    }

    /* Cast: 8-bit field, fits uint8_t. */
    p_s->seq     = (uint8_t)bitpack_get(&bitpack, TF_SEQ_BITS);
    p_s->time_ms = bitpack_get(&bitpack, TF_TIME_BITS);
    /* Cast: 3-bit field (0..7), all 8 values are mission states. */
    p_s->mission = (mission_state_t)bitpack_get(&bitpack, MISSION_STATE_BITS);
    /* Cast: 3-bit field (0..7), all 8 values are navigation states. */
    p_s->nav = (nav_state_t)bitpack_get(&bitpack, NAV_STATE_BITS);
    /* Cast: 2-bit field (0..3), all 4 values are terrain states. */
    p_s->terrain = (terrain_state_t)bitpack_get(&bitpack, TERRAIN_STATE_BITS);
    /* Cast: sign-extended 11-bit field (-1024..1023), fits int16_t. */
    p_s->speed_l_mm_s = (int16_t)bitpack_get_signed(&bitpack, TF_SPEED_BITS);
    /* Cast: sign-extended 11-bit field (-1024..1023), fits int16_t. */
    p_s->speed_r_mm_s = (int16_t)bitpack_get_signed(&bitpack, TF_SPEED_BITS);
    p_s->enc_l = (int32_t)bitpack_get(&bitpack, TF_ENC_BITS); /* mod 2^16 */
    /* Cast: 16-bit field (0..65535), fits int32_t. */
    p_s->enc_r = (int32_t)bitpack_get(&bitpack, TF_ENC_BITS);
    /* Cast: 3-bit field, fits uint8_t. */
    p_s->ir_raw = (uint8_t)bitpack_get(&bitpack, TF_IR_BITS);
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    p_s->barcode_symbol = (uint8_t)bitpack_get(&bitpack, CAR_BARCODE_BITS);
    v_val               = bitpack_get(&bitpack, NAV_CMD_BITS);
    /* Cast: 3-bit field; values >= NAV_CMD_COUNT are rejected by the return
     * below. */
    p_s->last_nav_cmd = (nav_cmd_t)v_val;
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    p_s->hump_peak_mm = (uint8_t)bitpack_get(&bitpack, CAR_HUMP_BITS);
    /* Casts: constant fits uint32_t; constant fits unsigned int. */
    p_s->obstacle_cm = (uint16_t)bitpack_get(&bitpack, CAR_US_BITS);
    p_s->distance_mm = bitpack_get(&bitpack, TF_DIST_BITS);
    /* Cast: 13-bit field, fits car_fault_t (uint16_t). */
    p_s->faults = (car_fault_t)bitpack_get(&bitpack, FAULT_BITS);

    /* Cast: constant fits uint32_t. */
    return ((!bitpack.b_error) && (v_val < (uint32_t)NAV_CMD_COUNT));
}

/* ======================================================================== */

uint16_t
heartbeat_encode (heartbeat_t const * p_h, uint8_t * p_out, uint16_t cap)
{
    bitpack_t bitpack;

    if (cap < HEARTBEAT_FRAME_BYTES)
    {
        return (0U);
    }

    bitpack_init(&bitpack, p_out, HEARTBEAT_FRAME_BYTES);
    put_header(&bitpack, FRAME_HEARTBEAT);
    bitpack_put(&bitpack, p_h->seq, TF_SEQ_BITS);
    bitpack_put(&bitpack, p_h->uptime_ms, TF_UPTIME_BITS);
    /* Cast: every comms_state_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_h->comms, COMMS_STATE_BITS);
    /* Cast: every mission_state_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_h->mission, MISSION_STATE_BITS);
    bitpack_put(&bitpack, p_h->faults, FAULT_BITS);

    return (bitpack.b_error ? 0U : HEARTBEAT_FRAME_BYTES);
}

bool
heartbeat_decode (uint8_t const * p_in, uint16_t len, heartbeat_t * p_h)
{
    bitpack_t bitpack;
    uint32_t  comms;

    if (len != HEARTBEAT_FRAME_BYTES)
    {
        return (false);
    }

    bitpack_init_reader(&bitpack, p_in, len);
    if (!check_header(&bitpack, FRAME_HEARTBEAT))
    {
        return (false);
    }

    /* Cast: 8-bit field, fits uint8_t. */
    p_h->seq       = (uint8_t)bitpack_get(&bitpack, TF_SEQ_BITS);
    p_h->uptime_ms = bitpack_get(&bitpack, TF_UPTIME_BITS);
    comms          = bitpack_get(&bitpack, COMMS_STATE_BITS);
    /* Cast: 3-bit field; values >= COMMS_STATE_COUNT are rejected by the
     * return below. */
    p_h->comms = (comms_state_t)comms;
    /* Cast: 3-bit field (0..7), all 8 values are mission states. */
    p_h->mission = (mission_state_t)bitpack_get(&bitpack, MISSION_STATE_BITS);
    /* Cast: 13-bit field, fits car_fault_t (uint16_t). */
    p_h->faults = (car_fault_t)bitpack_get(&bitpack, FAULT_BITS);

    /* Cast: constant fits uint32_t. */
    return ((!bitpack.b_error) && (comms < (uint32_t)COMMS_STATE_COUNT));
}

/* ======================================================================== */

uint16_t
command_encode (command_t const * p_c, uint8_t * p_out, uint16_t cap)
{
    bitpack_t bitpack;

    if (cap < COMMAND_FRAME_BYTES)
    {
        return (0U);
    }

    bitpack_init(&bitpack, p_out, COMMAND_FRAME_BYTES);
    put_header(&bitpack, FRAME_COMMAND);
    bitpack_put(&bitpack, p_c->seq, TF_SEQ_BITS);
    /* Cast: every remote_cmd_t value fits uint32_t. */
    bitpack_put(&bitpack, (uint32_t)p_c->cmd, REMOTE_CMD_BITS);

    return (bitpack.b_error ? 0U : COMMAND_FRAME_BYTES);
}

/*!
 * @brief Decode an inbound robot/cmd payload.  Untrusted network input:
 *        wrong length, version, type or an unknown command is rejected.
 */
bool
command_decode (uint8_t const * p_in, uint16_t len, command_t * p_c)
{
    bitpack_t bitpack;
    uint32_t  cmd;

    if (len != COMMAND_FRAME_BYTES)
    {
        return (false);
    }

    bitpack_init_reader(&bitpack, p_in, len);
    if (!check_header(&bitpack, FRAME_COMMAND))
    {
        return (false);
    }

    /* Cast: 8-bit field, fits uint8_t. */
    p_c->seq = (uint8_t)bitpack_get(&bitpack, TF_SEQ_BITS);
    cmd      = bitpack_get(&bitpack, REMOTE_CMD_BITS);

    /* Cast: constant fits uint32_t. */
    if (bitpack.b_error || ((uint32_t)REMOTE_CMD_NONE == cmd) ||
        (cmd >= (uint32_t)REMOTE_CMD_COUNT))
    {
        return (false);
    }

    /* Cast: cmd was checked above to be a valid remote_cmd_t (1..COUNT-1). */
    p_c->cmd = (remote_cmd_t)cmd;
    return (true);
}

/*** end of file ***/
