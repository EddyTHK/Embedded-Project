/** @file telemetry_task.c
 *
 * @brief Buddy 1 telemetry/heartbeat producer (see telemetry_task.h).
 *
 * Period accuracy (FR16 100 ms +/- 10 ms): the delay is computed from an
 * absolute schedule (next += period), so processing time does not
 * accumulate as drift.
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "telem_codec.h"
#include "telem_ring.h"
#include "drv_gpio.h"
#include "telemetry_task.h"
#include "car_net.h"
#include "barcode_map.h"

#define CONSOLE_EVERY_N   (10U) /* 10 x 100 ms = 1 s           */
#define HEARTBEAT_EVERY_N (CAR_PERIOD_HEARTBEAT_MS / CAR_PERIOD_TELEMETRY_MS)

static const char * const g_mission_names[8] = { "INIT",        "READY",
                                                 "OPERATIONAL", "PAUSED",
                                                 "SAFE_STOP",   "FAULT",
                                                 "COMPLETE",    "STOPPED" };
static const char * const g_nav_names[8]     = { "LINE",        "BARCODE",
                                                 "EXEC_NAV",    "RECOVERY",
                                                 "OBST_DET",    "OBST_SCAN",
                                                 "BYPASS_PLAN", "BYPASS" };

/* ---- Bridge used by the MQTT client in the radio task (car_net.c) ---- */
void
car_net_bridge_state (uint32_t comms_state, uint32_t loss_fault_bits)
{
    car_atomic_write_field(&g_sys_status, SYS_COMMS_MASK, SYS_COMMS_SHIFT,
                           comms_state);
    /* Casts: constant fits uint32_t; constant fits car_fault_t. */
    car_atomic_clear_bits(&g_sys_status,
                          (uint32_t)(FAULT_WIFI_LOSS | FAULT_MQTT_LOSS)
                              << SYS_FAULT_SHIFT);
    car_atomic_set_bits(&g_sys_status, loss_fault_bits << SYS_FAULT_SHIFT);
}

void
car_net_bridge_command (uint32_t cmd, uint32_t seq)
{
    command_event_msg_t msg = { 0 };

    msg.cmd = cmd & 0x7U;
    msg.seq = seq & 0xFFU;
    car_post(EVT_SRC_REMOTE, &msg);
}

uint32_t
car_net_bridge_set_barcode_map (uint8_t const letters[4])
{
    return barcode_map_apply(letters) ? 1U : 0U;
}

uint32_t
car_net_bridge_get_barcode_map (void)
{
    return car_atomic_read(&g_barcode_map);
}

void
car_net_bridge_log (const char * p_msg)
{
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"%s", p_msg);
}

static void
build_sample (telem_sample_t * p_s, uint8_t seq)
{
    uint32_t sys    = car_atomic_read(&g_sys_status);
    uint32_t mw_val = car_atomic_read(&g_motion_word);
    uint32_t lw_val = car_atomic_read(&g_line_word);
    uint32_t tw_val = car_atomic_read(&g_terrain_word);
    uint32_t ow_val = car_atomic_read(&g_obstacle_word);

    p_s->seq = seq;
    {
        SYSTIM up_val;
        /* Cast: result deliberately unused. */
        (void)tk_get_otm(&up_val);
        p_s->time_ms = up_val.lo; /* sent mod 2^24 */
    }
    /* Cast: 3-bit field (0..7), all 8 values are mission states. */
    p_s->mission =
        (mission_state_t)((sys & SYS_MISSION_MASK) >> SYS_MISSION_SHIFT);
    /* Cast: 3-bit field (0..7), all 8 values are navigation states. */
    p_s->nav = (nav_state_t)((sys & SYS_NAV_MASK) >> SYS_NAV_SHIFT);
    /* Cast: 2-bit field (0..3), all 4 values are terrain states. */
    p_s->terrain =
        (terrain_state_t)((sys & SYS_TERRAIN_MASK) >> SYS_TERRAIN_SHIFT);
    /* Cast: sign-extended 11-bit speed (-1024..1023), fits int16_t. */
    p_s->speed_l_mm_s = (int16_t)car_sext(mw_val >> MW_SPEED_L_SHIFT, 11U);
    /* Cast: sign-extended 11-bit speed (-1024..1023), fits int16_t. */
    p_s->speed_r_mm_s = (int16_t)car_sext(mw_val >> MW_SPEED_R_SHIFT, 11U);
    p_s->enc_l        = g_enc_l;
    p_s->enc_r        = g_enc_r;
    /* Cast: masked to 3 bits, fits uint8_t. */
    p_s->ir_raw = (uint8_t)((lw_val >> LW_IR_SHIFT) & 0x7U);
    /* Cast: masked to 6 bits, fits uint8_t. */
    p_s->barcode_symbol = (uint8_t)((lw_val >> LW_SYMBOL_SHIFT) & 0x3FU);
    /* Cast: masked to 3 bits; only the line task writes it, always with a
     * nav_cmd_t value. */
    p_s->last_nav_cmd = (nav_cmd_t)((lw_val >> LW_CMD_SHIFT) & 0x7U);
    /* Cast: masked to 8 bits, fits uint8_t. */
    p_s->hump_peak_mm = (uint8_t)((tw_val >> TW_PEAK_SHIFT) & 0xFFU);
    /* Cast: masked to 9 bits (0..511), fits uint16_t. */
    p_s->obstacle_cm = (uint16_t)((ow_val >> OW_DIST_SHIFT) & 0x1FFU);
    p_s->distance_mm = car_atomic_read(&g_distance_mm);
    /* Cast: the 13-bit fault field fits car_fault_t (uint16_t). */
    p_s->faults = (car_fault_t)((sys & SYS_FAULT_MASK) >> SYS_FAULT_SHIFT);
}

static void
console_line (telem_sample_t const * p_s)
{
    uint32_t tw_val = car_atomic_read(&g_terrain_word);
    int32_t  pitch  = car_sext(tw_val >> TW_PITCH_SHIFT, 10U);
    uint32_t comms =
        (car_atomic_read(&g_sys_status) & SYS_COMMS_MASK) >> SYS_COMMS_SHIFT;

    /* Casts: string literal passed as the T-Monitor UB pointer type; widening,
     * int16_t always fits int; widening, int32_t always fits int; widening,
     * uint32_t always fits unsigned int; widening, unsigned int always fits
     * unsigned int; widening, uint16_t always fits unsigned int; widening, int
     * always fits int; widening, uint8_t always fits unsigned int; widening,
     * car_fault_t always fits unsigned int. */
    tm_printf(
        (UB *)"[tel] %s/%s v=%d/%d enc=%d/%d dist=%umm ir=%u%u%u obst=%ucm "
              "pitch=%d.%d hump=%umm hdg=%u flt=0x%04x net=%u drops=%u "
              "mqttq=%u/%u\n",
        g_mission_names[p_s->mission & 7U], g_nav_names[p_s->nav & 7U],
        (int)p_s->speed_l_mm_s, (int)p_s->speed_r_mm_s, (int)p_s->enc_l,
        (int)p_s->enc_r, (unsigned)p_s->distance_mm,
        (unsigned)(p_s->ir_raw & 1U), (unsigned)((p_s->ir_raw >> 1) & 1U),
        (unsigned)((p_s->ir_raw >> 2) & 1U), (unsigned)p_s->obstacle_cm,
        (int)(pitch / 10), (int)((pitch < 0 ? -pitch : pitch) % 10),
        (unsigned)p_s->hump_peak_mm,
        (unsigned)((tw_val >> TW_HEADING_SHIFT) & 0x1FFU),
        (unsigned)p_s->faults, (unsigned)comms, (unsigned)g_ipc_drops,
        (unsigned)telem_ring_overwritten(), (unsigned)telem_ring_send_fails());
}

void
telemetry_task (INT stacd, void * p_exinf)
{
    uint8_t  seq_t = 0U;
    uint8_t  seq_h = 0U;
    uint32_t tick  = 0U;
    uint32_t next  = hal_time_us();

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;

    for (;;)
    {
        telem_sample_t sample;
        uint8_t        buf[TELEM_FRAME_BYTES];
        int32_t        wait_ms;

        next += CAR_PERIOD_TELEMETRY_MS * 1000U;
        /* Cast: wrap-safe; next is at most one 100 ms period ahead of now, so
         * the signed difference is small. */
        wait_ms = (int32_t)(next - hal_time_us()) / 1000;
        if (wait_ms > 0)
        {
            /* Casts: result deliberately unused; widening, int32_t always fits
             * RELTIM (wait_ms > 0 here). */
            (void)tk_dly_tsk((RELTIM)wait_ms);
        }
        else
        {
            next = hal_time_us(); /* fell behind: resync */
        }

        build_sample(&sample, seq_t++);
        if (TELEM_FRAME_BYTES == telem_encode(&sample, buf, sizeof(buf)))
        {
            /* Cast: constant fits uint8_t. */
            telem_ring_push(TOPIC_TELEMETRY, buf, (uint8_t)TELEM_FRAME_BYTES);
        }

        tick++;
        if (0U == (tick % HEARTBEAT_EVERY_N))
        {
            heartbeat_t heartbeat;
            uint8_t     hb_val[HEARTBEAT_FRAME_BYTES];
            uint32_t    sys = car_atomic_read(&g_sys_status);

            heartbeat.seq = seq_h++;
            {
                SYSTIM up_val; /* 64-bit ms since boot */
                /* Cast: result deliberately unused. */
                (void)tk_get_otm(&up_val);
                heartbeat.uptime_ms = up_val.lo; /* wraps after 49.7 days */
            }
            /* Cast: 3-bit field; only comms states are ever written to it. */
            heartbeat.comms =
                (comms_state_t)((sys & SYS_COMMS_MASK) >> SYS_COMMS_SHIFT);
            heartbeat.mission = sample.mission;
            heartbeat.faults  = sample.faults;
            if (HEARTBEAT_FRAME_BYTES ==
                heartbeat_encode(&heartbeat, hb_val, sizeof(hb_val)))
            {
                /* Cast: constant fits uint8_t. */
                telem_ring_push(TOPIC_STATUS, hb_val,
                                (uint8_t)HEARTBEAT_FRAME_BYTES);
            }
        }
        if (0U == (tick % CONSOLE_EVERY_N))
        {
            console_line(&sample);
        }
    }
}

/*** end of file ***/
