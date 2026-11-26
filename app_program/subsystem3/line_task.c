/** @file line_task.c
 *
 * @brief Buddy 3 hardware glue: IR polling, barcode edge capture, events.
 *
 * Barcode capture: a 500 us timer sampler (BC2, no GPIO edge interrupt)
 * debounces GP27 with a software Schmitt trigger and stores each clean
 * transition with the wheel-encoder position (sum of both wheels) and a Âµs
 * timestamp.  When the task sees a complete framed character it decodes
 * immediately. Distance gaps, stationary inactivity and a hard lifetime limit
 * release incomplete captures. Complete moving frames can also be decoded by
 * edge timing. Width by distance makes decoding independent of speed changes
 * mid-code. Junction recognition uses the two line sensors, not the barcode
 * input.
 */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "car_pins.h"
#include "car_config.h"
#include "car_ipc.h"
#include "car_atomic.h"
#include "barcode_map.h"
#include "drv_gpio.h"
#include "code39.h"
#include "line_logic.h"
#include "line_task.h"
#include "edge_filter.h"

#define EDGE_RING    (64U) /* power of two          */
#define EDGE_MASK    (EDGE_RING - 1U)
#define MAX_ELEMENTS (EDGE_RING - 1U)
#define PI_NUM       (355)
#define PI_DEN       (113)
/* Encoder position units are (left + right) counts = 2 x counts per mm.   */
#define POS_PER_MM_X100                                                        \
    ((2 * CAR_ENC_COUNTS_PER_REV * 100 * PI_DEN) /                             \
     (PI_NUM * CAR_WHEEL_DIAMETER_MM))
#define MIN_MOVE_FOR_POS_MM (20)

typedef bc_edge_t edge_t;

/* Clean edges from the timer callback (callback writes head, line task
 * reads). GPIO chatter cannot increase the sampling interrupt rate. */
#define BC_RING (128U) /* power of two          */
#define BC_MASK (BC_RING - 1U)
/* CR1: the edge ring stores position and time in full words and the
 * one-bit level in a bitmap (8 bytes + 1 bit per edge instead of 12).
 * Single producer (sampler callback) writes a slot before publishing the
 * head; the line task reads only published slots.                        */
static int32_t  g_bc_pos[BC_RING];
static uint32_t g_bc_t_us[BC_RING];
static uint32_t g_bc_level[BC_RING / 32U];

_Static_assert(0U == (BC_RING % 32U), "level bitmap holds whole words");

/* Store @p p_edge in ring slot @p slot (sampler callback only). */
static void
bc_ring_put (uint32_t slot, bc_edge_t const * p_edge)
{
    uint32_t bit = 1UL << (slot % 32U);

    g_bc_pos[slot]  = p_edge->pos;
    g_bc_t_us[slot] = p_edge->t_us;
    if (0U != p_edge->level)
    {
        g_bc_level[slot / 32U] |= bit;
    }
    else
    {
        g_bc_level[slot / 32U] &= ~bit;
    }
}

/* Read ring slot @p slot back into a full edge (line task only). */
static void
bc_ring_get (uint32_t slot, bc_edge_t * p_edge)
{
    p_edge->pos   = g_bc_pos[slot];
    p_edge->t_us  = g_bc_t_us[slot];
    p_edge->level = (g_bc_level[slot / 32U] >> (slot % 32U)) & 1U;
}
static volatile uint32_t g_bhead    = 0U; /* written by sampler only */
static volatile uint32_t g_btail    = 0U; /* written by line task only */
static volatile uint32_t g_bc_drops = 0U;
static bc_sampler_t      g_sampler;
static volatile uint32_t g_sample_count;
static volatile uint32_t g_sample_prev_us;
static volatile uint32_t g_sample_raw_edges;
static volatile uint32_t g_sample_min_us = UINT32_MAX;
static volatile uint32_t g_sample_max_us;
static uint32_t          g_sample_raw;

/* RAW1 diagnostics: observation only, never fed into the decoder. Sticky
 * hardware flags reveal edge activity between bounded samples without a
 * GPIO interrupt storm. Pulse widths below are sampled, not exact edges. */
#define RAW_RING      (128U)
#define RAW_MASK      (RAW_RING - 1U)
#define RAW_PRINT_MAX (32U)
typedef struct
{
    uint32_t us;
    uint32_t level;
} raw_pulse_t;
/* CR1: one word per sampled pulse: width in bits 0-30 (saturated),
 * level in bit 31. */
#define RAW_LEVEL_BIT (31U)
#define RAW_US_MASK   ((1UL << RAW_LEVEL_BIT) - 1UL)
static uint32_t          g_raw_pulses[RAW_RING];
static volatile uint32_t g_raw_head;
static volatile uint32_t g_raw_tail;
static volatile uint32_t g_raw_drops;
static volatile uint32_t g_raw_rise_windows;
static volatile uint32_t g_raw_fall_windows;
static volatile uint32_t g_raw_both_windows;
static volatile uint32_t g_raw_same_windows;
static uint32_t          g_raw_level;
static uint32_t          g_raw_edge_us;
static bool              gb_raw_seen_sample;
static bool              gb_raw_seen_edge;

static void
raw_diag_init (uint32_t level)
{
    g_raw_head = g_raw_tail = g_raw_drops = 0U;
    g_raw_rise_windows = g_raw_fall_windows = 0U;
    g_raw_both_windows = g_raw_same_windows = 0U;
    g_raw_level                             = level;
    g_raw_edge_us                           = 0U;
    gb_raw_seen_sample = gb_raw_seen_edge = false;
}

static void
raw_diag_sample (uint32_t raw, uint32_t edges, uint32_t now_us)
{
    if (gb_raw_seen_sample)
    {
        if ((edges & HAL_EDGE_RISE) != 0U)
        {
            g_raw_rise_windows++;
        }
        if ((edges & HAL_EDGE_FALL) != 0U)
        {
            g_raw_fall_windows++;
        }
        if ((edges & HAL_EDGE_BOTH) == HAL_EDGE_BOTH)
        {
            g_raw_both_windows++;
            if (raw == g_raw_level)
            {
                g_raw_same_windows++;
            }
        }
    }
    gb_raw_seen_sample = true;
    if (raw != g_raw_level)
    {
        if (gb_raw_seen_edge)
        {
            uint32_t h_val = g_raw_head;
            if ((h_val - g_raw_tail) < RAW_MASK)
            {
                uint32_t width_us = now_us - g_raw_edge_us;

                width_us = (width_us > RAW_US_MASK) ? RAW_US_MASK : width_us;
                g_raw_pulses[h_val & RAW_MASK] =
                    width_us | ((g_raw_level & 1U) << RAW_LEVEL_BIT);
                __asm__ volatile("" ::: "memory");
                g_raw_head = h_val + 1U;
            }
            else
            {
                g_raw_drops++;
            }
        }
        gb_raw_seen_edge = true;
        g_raw_edge_us    = now_us;
        g_raw_level      = raw;
    }
}

/* Low-rate task logging: bounded drain, maximum 32 printed pulse widths.
 * Omitted/dropped diagnostics are explicit and never affect clean capture. */
static void
raw_diag_report (void)
{
    static uint32_t    last_rise;
    static uint32_t    last_fall;
    static uint32_t    last_both;
    static uint32_t    last_same;
    static uint32_t    last_drops;
    static raw_pulse_t shown[RAW_PRINT_MAX];
    uint32_t           rise         = g_raw_rise_windows;
    uint32_t           fall         = g_raw_fall_windows;
    uint32_t           both         = g_raw_both_windows;
    uint32_t           same         = g_raw_same_windows;
    uint32_t           drops        = g_raw_drops;
    uint32_t           head         = g_raw_head;
    uint32_t           count        = 0U;
    uint32_t           printed      = 0U;
    uint32_t           short_pulses = 0U;
    uint32_t           min_us[2]    = { UINT32_MAX, UINT32_MAX };
    __asm__ volatile("" ::: "memory");
    while (g_raw_tail != head)
    {
        uint32_t    word  = g_raw_pulses[g_raw_tail & RAW_MASK];
        raw_pulse_t pulse = { word & RAW_US_MASK, word >> RAW_LEVEL_BIT };
        if (pulse.us < min_us[pulse.level])
        {
            min_us[pulse.level] = pulse.us;
        }
        if (pulse.us < CAR_BARCODE_FILTER_US)
        {
            short_pulses++;
        }
        if (printed < RAW_PRINT_MAX)
        {
            shown[printed++] = pulse;
        }
        count++;
        __asm__ volatile("" ::: "memory");
        g_raw_tail++;
    }
    if ((count != 0U) || (rise != last_rise) || (fall != last_fall) ||
        (drops != last_drops))
    {
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, uint32_t always fits unsigned int; widening, unsigned int
         * always fits unsigned int. */
        tm_printf((UB *)"[bcraw] RAW1 interval: rise-win=%u fall-win=%u "
                        "both-win=%u same-level-pair-win=%u pulses=%u short=%u "
                        "min-us[L/H]=%u/%u diag-drops=%u\n",
                  (unsigned)(rise - last_rise), (unsigned)(fall - last_fall),
                  (unsigned)(both - last_both), (unsigned)(same - last_same),
                  (unsigned)count, (unsigned)short_pulses,
                  (unsigned)(UINT32_MAX == min_us[0] ? 0U : min_us[0]),
                  (unsigned)(UINT32_MAX == min_us[1] ? 0U : min_us[1]),
                  (unsigned)drops);
        if (printed != 0U)
        {
            uint32_t idx;
            /* Cast: string literal passed as the T-Monitor UB pointer type. */
            tm_printf((UB *)"[bcraw] sampled-width-us:");
            for (idx = 0U; idx < printed; idx++)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int. */
                tm_printf((UB *)" %c:%u", shown[idx].level ? 'H' : 'L',
                          (unsigned)shown[idx].us);
            }
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint32_t always fits unsigned int. */
            tm_printf((UB *)" omitted=%u\n", (unsigned)(count - printed));
        }
    }
    last_rise  = rise;
    last_fall  = fall;
    last_both  = both;
    last_same  = same;
    last_drops = drops;
}

/* Clean edges after the glitch filter (task only). */
static edge_t               g_ring[EDGE_RING];
static uint32_t             g_head = 0U;
static uint32_t             g_tail = 0U;
static line_logic_t         g_line;
static junction_t           g_junction;
static uint32_t             g_frame_first = UINT32_MAX;
static code39_frame_stage_t g_frame_stage = CODE39_WAIT_START;
static bool                 gb_scan_complete;

static bool
ir_black (uint32_t pin)
{
    bool b_black_high = (CAR_PIN_IR_BARCODE == pin)
                            ? (CAR_BARCODE_BLACK_LEVEL != 0)
                            : (CAR_LINE_BLACK_LEVEL != 0);

    return (hal_gpio_get(pin) == b_black_high);
}

/* Bounded timer callback: no decoding, logging, or kernel calls. */
static void
barcode_sample_isr (uint32_t now_us)
{
    bc_edge_t edge;
    uint32_t  raw = hal_gpio_get(CAR_PIN_IR_BARCODE) ? 1U : 0U;
    raw_diag_sample(raw, hal_gpio_take_edges(CAR_PIN_IR_BARCODE), now_us);
    if (g_sample_count != 0U)
    {
        uint32_t dt_val = now_us - g_sample_prev_us;
        if (dt_val < g_sample_min_us)
        {
            g_sample_min_us = dt_val;
        }
        if (dt_val > g_sample_max_us)
        {
            g_sample_max_us = dt_val;
        }
    }
    g_sample_prev_us = now_us;
    g_sample_count++;
    if (raw != g_sample_raw)
    {
        g_sample_raw = raw;
        g_sample_raw_edges++;
    }
    if (bs_sample(&g_sampler, raw, g_enc_l + g_enc_r, now_us, &edge) != 0U)
    {
        uint32_t h_val = g_bhead;
        if ((h_val - g_btail) >= BC_MASK)
        {
            g_bc_drops++;
        }
        else
        {
            bc_ring_put(h_val & BC_MASK, &edge);
            __asm__ volatile("" ::: "memory");
            g_bhead = h_val + 1U;
        }
    }
}

void
barcode_sampler_task (INT stacd, void * p_exinf)
{
    uint32_t last_count = 0U;
    uint32_t last_time  = hal_time_us();
    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;
    hal_sample_clock_start(); /* this entry runs after app_wait_ready() */
    for (;;)
    {
        uint32_t count;
        uint32_t now;
        uint32_t elapsed;
        uint32_t hz_val;
        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(2000U);
        now     = hal_time_us();
        count   = g_sample_count;
        elapsed = now - last_time;
        /* Cast: widening, uint32_t always fits uint64_t. */
        hz_val = (elapsed != 0U)
                     ? (uint32_t)(((uint64_t)(count - last_count) * 1000000U) /
                                  elapsed)
                     : 0U;
        /* Casts: string literal passed as the T-Monitor UB pointer type;
         * widening, uint32_t always fits unsigned int. */
        tm_printf((UB *)"[barcode] sample-rate=%uHz dt-us[min/max]=%u/%u "
                        "raw-edges=%u clean-edges=%u drops=%u\n",
                  (unsigned)hz_val, (unsigned)g_sample_min_us,
                  (unsigned)g_sample_max_us, (unsigned)g_sample_raw_edges,
                  (unsigned)g_bhead, (unsigned)g_bc_drops);
        last_count = count;
        last_time  = now;
        raw_diag_report();
    }
}

nav_cmd_t
line_symbol_to_cmd (char symbol)
{
    return barcode_map_lookup(symbol);
}

bool
line_init (void)
{
    line_cfg_t cfg = { .steer_base       = CAR_LINE_STEER_MM_S,
                       .steer_growth     = CAR_LINE_STEER_GROWTH,
                       .steer_max        = CAR_LINE_STEER_MAX_MM_S,
                       .lost_ms          = CAR_LINE_SENSORS_STRADDLE
                                               ? CAR_LINE_LOST_STRADDLE_MS
                                               : CAR_LINE_LOST_MS,
                       .straddle         = (CAR_LINE_SENSORS_STRADDLE != 0),
                       .steer_release_ms = CAR_LINE_STEER_RELEASE_MS };

#if !TM_WIFI_MQTT
    if (0U == car_atomic_read(&g_barcode_map))
    {
        static const uint8_t usb_map[] = CAR_BARCODE_USB_MAP;

        _Static_assert(sizeof usb_map == 5U,
                       "USB barcode mapping needs four letters");
        if (!barcode_map_apply(usb_map))
        {
            tm_printf((UB *)"[barcode] invalid USB movement map\n");
            return (false);
        }
        tm_printf(
            (UB *)"[barcode] USB map %c=left %c=right %c=straight %c=U-turn\n",
            usb_map[0], usb_map[1], usb_map[2], usb_map[3]);
    }
#else
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[barcode] movement mapping configured via MQTT\n");
#endif

    line_logic_init(&g_line, &cfg);
    junction_init(&g_junction, CAR_JUNCTION_CONFIRM_SAMPLES,
                  CAR_JUNCTION_REARM_SAMPLES, CAR_JUNCTION_APPROACH_MS);
    hal_gpio_input(CAR_PIN_IR_LINE_1, HAL_PULL_NONE);
    hal_gpio_input(CAR_PIN_IR_LINE_2, HAL_PULL_NONE);
    hal_gpio_input(CAR_PIN_IR_BARCODE, HAL_PULL_NONE);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[line] digital polarity: line black=%s, barcode black=%s; "
                    "layout=%s\n",
              CAR_LINE_BLACK_LEVEL ? "HIGH" : "LOW",
              CAR_BARCODE_BLACK_LEVEL ? "HIGH" : "LOW",
              CAR_LINE_SENSORS_STRADDLE ? "straddle" : "inside tape");
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits unsigned int; constant fits int. */
    tm_printf((UB *)"[line] profile=REF17-LINE left=GP%u right=GP%u "
                    "steer-max=%d release=%dms bend-hold=%dms parked=0\n",
              (unsigned)CAR_PIN_IR_LINE_1, (unsigned)CAR_PIN_IR_LINE_2,
              (int)CAR_LINE_STEER_MAX_MM_S, (int)CAR_LINE_STEER_RELEASE_MS,
              (int)CAR_LINE_BEND_HOLD_MS);
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits int. */
    tm_printf((UB *)"[line] bend-boost=%d percent on sustained tape contact\n",
              (int)CAR_LINE_BEND_BOOST_PCT);
    bs_init(&g_sampler, hal_gpio_get(CAR_PIN_IR_BARCODE) ? 1U : 0U,
            CAR_BARCODE_SCHMITT_K);
    g_sample_raw = hal_gpio_get(CAR_PIN_IR_BARCODE) ? 1U : 0U;
    raw_diag_init(g_sample_raw);
    /* Cast: result deliberately unused. */
    (void)hal_gpio_take_edges(CAR_PIN_IR_BARCODE); /* discard pre-start flags */
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits unsigned int. */
    tm_printf((UB *)"[barcode] diag=RAW1 sampled pulse widths + sticky GP%u "
                    "edge windows; no GPIO IRQ\n",
              (unsigned)CAR_PIN_IR_BARCODE);
    /* Casts: string literal passed as the T-Monitor UB pointer type; constant
     * fits unsigned int. */
    tm_printf((UB *)"[line] barcode profile=BC8 GP%u timer-sample=%uus "
                    "filter=%uus k=%u forward-start=either-edge\n",
              (unsigned)CAR_PIN_IR_BARCODE, (unsigned)CAR_BARCODE_SAMPLE_US,
              (unsigned)CAR_BARCODE_FILTER_US, (unsigned)CAR_BARCODE_SCHMITT_K);
    /* Cast: string literal passed as the T-Monitor UB pointer type. */
    tm_printf((UB *)"[barcode] gate=JUNC3 post-frame white-clear required; "
                    "scan=ENCODER-STRAIGHT\n");
    return (hal_sample_clock_init(CAR_BARCODE_SAMPLE_US, barcode_sample_isr));
}

static void
post_nav (nav_evt_t evt, nav_cmd_t cmd, uint8_t symbol, uint32_t ir_val)
{
    nav_event_msg_t msg = { 0 };

    /* Cast: every nav_evt_t value fits uint32_t. */
    msg.evt = (uint32_t)evt & 0x7U;
    /* Cast: every nav_cmd_t value fits uint32_t. */
    msg.cmd = (uint32_t)cmd & 0x7U;
    /* Cast: widening to the field type, masked to the field width. */
    msg.symbol = (uint32_t)symbol & 0x3FU;
    msg.ir_raw = ir_val & 0x7U;
    car_post(EVT_SRC_NAV, &msg);
}

typedef struct
{
    int32_t end_pos;
    bool    have_end;
} barcode_progress_t;

/* A backup for a new label can cover the old one again. Skip its edges,
 * allowing a little encoder error near its end and leaving later labels
 * eligible even when they encode the very same letter. */
static bool
before_previous_barcode (barcode_progress_t const * p_progress,
                         int32_t                    position)
{
    int32_t allowance = (CAR_BARCODE_STOP_GAP_MM * POS_PER_MM_X100) / 100;
    /* Cast: widening, int32_t always fits int64_t. */
    return (p_progress->have_end &&
            ((int64_t)position < (int64_t)p_progress->end_pos - allowance));
}

static bool
skip_barcode_edge (barcode_progress_t const * p_progress, edge_t const * p_edge,
                   bool b_scanning)
{
    /* A transition towards black triggers the backup. On the forward pass,
     * keep either first transition so the framed decoder can align it. */
    return (before_previous_barcode(p_progress, p_edge->pos) ||
            (!b_scanning && (g_head == g_tail) &&
             (p_edge->level != CAR_BARCODE_BLACK_LEVEL)));
}

/* Decode the edges currently in the ring and post the result. */
static bool
process_code (uint32_t head, uint32_t ir_val, bool b_final,
              barcode_progress_t * p_progress)
{
    static uint32_t widths[MAX_ELEMENTS];
    uint32_t        num   = head - g_tail;
    uint32_t        first = g_tail;
    uint32_t        count = 0U;
    uint32_t        idx;
    int32_t         span;
    bool            b_by_pos;
    code39_result_t res;
    uint32_t        frame_end = head - 1U;
    const char *    p_method;

    /* The framed search finds the first bar from the widths and can skip
     * leading edges of either polarity. */
    if (num < 2U)
    {
        if (b_final)
        {
            g_tail = head;
            /* Cast: constant fits uint8_t. */
            post_nav(NAV_EVT_BARCODE_INVALID, NAV_CMD_NONE,
                     (uint8_t)CAR_BARCODE_NONE, ir_val);
        }
        return (b_final);
    }

    span     = g_ring[(first + num - 1U) & EDGE_MASK].pos -
               g_ring[first & EDGE_MASK].pos;
    span     = (span < 0) ? -span : span;
    b_by_pos = ((span * 100) / POS_PER_MM_X100) >= MIN_MOVE_FOR_POS_MM;
    p_method = b_by_pos ? "distance" : "time";

    for (idx = 0U; (idx + 1U < num) && (count < MAX_ELEMENTS); idx++)
    {
        edge_t const * p_a = &g_ring[(first + idx) & EDGE_MASK];
        edge_t const * p_b = &g_ring[(first + idx + 1U) & EDGE_MASK];
        /* Casts: wrap-safe; edges of one barcode are milliseconds apart, so
         * the time difference fits int32_t; |d_val| is non-negative, fits
         * uint32_t. */
        int32_t d_val =
            b_by_pos ? (p_b->pos - p_a->pos) : (int32_t)(p_b->t_us - p_a->t_us);

        /* Cast: |d_val| is non-negative, fits uint32_t. */
        widths[count] = (uint32_t)((d_val < 0) ? -d_val : d_val);
        count++;
    }

    /* Recognise the start marker before the whole letter has arrived. */
    if (!b_final && (count < 9U))
    {
        return (false);
    }

    {
        uint32_t used = 0U;
        /* Cast: constant fits uint32_t. */
        uint32_t min_w = b_by_pos ? (uint32_t)((CAR_BARCODE_MIN_ELEMENT_MM_X10 *
                                                POS_PER_MM_X100) /
                                               1000)
                                  : 0U;
        uint32_t raw_cnt = count;

        static uint32_t     work[MAX_ELEMENTS];
        uint32_t            c_val;
        uint32_t            offset = 0U;
        code39_frame_info_t frame;
        bool                b_ok;

        for (c_val = 0U; c_val < count; c_val++)
        {
            work[c_val] = widths[c_val]; /* scan decode merges in place */
        }
        b_ok   = code39_probe_letter(widths, count, &res, &frame);
        offset = frame.offset;
        if (b_ok)
        {
            used      = 29U;
            frame_end = first + offset + used;
        }
        else
        {
            if (count >= 29U)
            {
                /* Preserve the existing tiny-chatter recovery before
                 * retiring old noise. A whole framed letter is still
                 * mandatory. */
                b_ok = code39_decode_scan(work, count, min_w, &res, &used);
                if (b_ok)
                {
                    offset = 0U;
                }
            }
        }

        if (b_by_pos && (count >= 29U))
        {
            code39_result_t     timed = { 0 };
            code39_frame_info_t time_frame;
            uint32_t            time_used = 29U;
            for (c_val = 0U; c_val < count; c_val++)
            {
                edge_t const * p_a = &g_ring[(first + c_val) & EDGE_MASK];
                edge_t const * p_b = &g_ring[(first + c_val + 1U) & EDGE_MASK];
                work[c_val]        = p_b->t_us - p_a->t_us;
            }
            bool b_clean_time =
                code39_probe_letter(work, count, &timed, &time_frame);
            bool b_time_ok =
                b_clean_time ||
                code39_decode_scan(work, count, 0U, &timed, &time_used);
            if (b_time_ok && (1U == timed.length))
            {
                if (b_ok && (1U == res.length) &&
                    (timed.data[0] != res.data[0]))
                {
                    g_tail        = head;
                    g_frame_stage = CODE39_WAIT_START;
                    g_frame_first = UINT32_MAX;
                    /* Cast: constant fits uint8_t. */
                    post_nav(NAV_EVT_BARCODE_INVALID, NAV_CMD_NONE,
                             (uint8_t)CAR_BARCODE_NONE, ir_val);
                    /* Cast: string literal passed as the T-Monitor UB pointer
                     * type. */
                    tm_printf(
                        (UB *)"[barcode] rejected: distance=%c timestamp=%c\n",
                        res.data[0], timed.data[0]);
                    return (true);
                }
                if (!b_ok)
                {
                    res    = timed;
                    used   = time_used;
                    offset = b_clean_time ? time_frame.offset : 0U;
                    frame_end =
                        b_clean_time ? first + offset + used : head - 1U;
                    p_method = "timestamp fallback";
                    b_ok     = true;
                }
            }
        }

        if (b_ok && (1U == res.length))
        {
            count         = used;
            g_tail        = head;
            g_frame_stage = CODE39_WAIT_START;
            g_frame_first = UINT32_MAX;
            if (offset != 0U)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int. */
                tm_printf((UB *)"[barcode] resynchronised after %u leading "
                                "elements\n",
                          (unsigned)offset);
            }
        }
        else
        {
            uint32_t kdx;

            if (!b_final)
            {
                if (frame.stage != CODE39_WAIT_START)
                {
                    uint32_t candidate = first + frame.offset;
                    if ((candidate != g_frame_first) ||
                        (frame.stage != g_frame_stage))
                    {
                        /* Cast: string literal passed as the T-Monitor UB
                         * pointer type. */
                        tm_printf((UB *)"[barcode] frame %s (%s)\n",
                                  CODE39_READ_LETTER == frame.stage
                                      ? "start locked"
                                      : "letter captured, waiting for stop",
                                  frame.reversed ? "reverse" : "forward");
                    }
                    g_frame_first = candidate;
                    g_frame_stage = frame.stage;
                    if (num >= (MAX_ELEMENTS - 2U))
                    {
                        g_tail = candidate;
                    }
                }
                else
                {
                    /* Retain room for a complete 29-width frame plus tiny
                     * chatter. Prune only under pressure, after both clean
                     * and tolerant frame searches have failed. */
                    if (num >= (MAX_ELEMENTS - 2U))
                    {
                        g_tail = head - 33U;
                    }
                    g_frame_first = UINT32_MAX;
                    g_frame_stage = CODE39_WAIT_START;
                }
                return (false);
            }
            g_tail        = head;
            g_frame_stage = CODE39_WAIT_START;
            g_frame_first = UINT32_MAX;
            /* Print the raw capture so a failed scan can be diagnosed
             * (0.1 mm when moving, else 10 us units).                       */
            /* Cast: constant fits uint8_t. */
            post_nav(NAV_EVT_BARCODE_INVALID, NAV_CMD_NONE,
                     (uint8_t)CAR_BARCODE_NONE, ir_val);
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint32_t always fits unsigned int. */
            tm_printf((UB *)"[line] barcode not decoded (%u elements, by %s) "
                            "widths%s:",
                      (unsigned)raw_cnt, b_by_pos ? "distance" : "time",
                      b_by_pos ? "[0.1mm]" : "[10us]");
            for (kdx = 0U; (kdx < raw_cnt) && (kdx < 40U); kdx++)
            {
                /* Cast: constant fits uint32_t. */
                uint32_t v_val =
                    b_by_pos
                        ? ((widths[kdx] * 1000U) / (uint32_t)POS_PER_MM_X100)
                        : (widths[kdx] / 10U);
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int. */
                tm_printf((UB *)" %u", (unsigned)v_val);
            }
            /* Casts: string literal passed as the T-Monitor UB pointer type;
             * widening, uint32_t always fits unsigned int. */
            tm_printf((UB *)"  (chatter %u, drops %u)\n",
                      (unsigned)g_sampler.chatter, (unsigned)g_bc_drops);
            return (true);
        }
    }

    {
        nav_cmd_t cmd = line_symbol_to_cmd(res.data[0]);
        uint8_t   sym = code39_index(res.data[0]);

        if (p_progress != NULL)
        {
            p_progress->end_pos  = g_ring[frame_end & EDGE_MASK].pos;
            p_progress->have_end = true;
        }
        gb_scan_complete = true;
        junction_after_barcode(&g_junction);

        /* Casts: widening, uint8_t always fits uint32_t; every nav_cmd_t value
         * fits uint32_t. */
        car_atomic_write(&g_line_word, (car_atomic_read(&g_line_word) &
                                        ~((0x3FUL << LW_SYMBOL_SHIFT) |
                                          (0x7UL << LW_CMD_SHIFT))) |
                                           ((uint32_t)sym << LW_SYMBOL_SHIFT) |
                                           ((uint32_t)cmd << LW_CMD_SHIFT));
        post_nav(NAV_EVT_BARCODE_VALID, cmd, sym, ir_val);
        /* Casts: string literal passed as the T-Monitor UB pointer type; every
         * nav_cmd_t value fits int; widening, uint32_t always fits unsigned
         * int. */
        tm_printf(
            (UB *)"[line] barcode *%c* %s -> cmd %d (%u elements, by %s)\n",
            res.data[0], res.reversed ? "reversed" : "forward", (int)cmd,
            (unsigned)count, p_method);
    }
    return (true);
}

/* Time alone must not split a moving scan. A bounded stationary timeout
 * still releases a stalled/manual capture. Distance uses the same encoder
 * units as the captured edges and is independent of the GPIO polarity. */
static const char *
capture_end_reason (uint32_t moved_counts, uint32_t idle_us, uint32_t age_us,
                    uint32_t still_us)
{
    /* Cast: widening, uint32_t always fits uint64_t. */
    uint32_t moved_mm =
        (uint32_t)(((uint64_t)moved_counts * 100U) / POS_PER_MM_X100);
    if (age_us >= (CAR_BARCODE_CAPTURE_MAX_MS * 1000U))
    {
        return ("capture time limit");
    }
    if (moved_mm >= CAR_BARCODE_END_GAP_MM)
    {
        return ("distance gap");
    }
    if ((still_us >= (CAR_BARCODE_END_GAP_MS * 1000U)) &&
        (idle_us >= (CAR_BARCODE_END_GAP_MS * 1000U)))
    {
        return ("stationary timeout");
    }
    return (NULL);
}

/* White/white is ambiguous with straddling sensors. Fresh barcode edges
 * are evidence of ongoing sensing, not a reason to drive a recovery sweep
 * through the last character. Keep steering active; only cap the loss age. */
static bool
protect_scan (bool b_scanning, bool b_moving_mission, uint32_t age_us,
              uint32_t idle_us, bool b_left_black, bool b_right_black)
{
    bool b_hold = b_scanning && b_moving_mission && !b_left_black &&
                  !b_right_black &&
                  (age_us < CAR_BARCODE_CAPTURE_MAX_MS * 1000U) &&
                  (idle_us < CAR_BARCODE_END_GAP_MS * 1000U) && !g_line.lost;
    if (b_hold && (g_line.missing_ms > g_line.cfg.steer_release_ms))
    {
        g_line.missing_ms = g_line.cfg.steer_release_ms;
    }
    return (b_hold);
}

/* Both front sensors see the crossing before the barcode sensor reaches it.
 * Keep the gate active until five seconds after the last both-black sample. */
static bool
junction_holds_scan (uint32_t now_us, bool b_on_junction,
                     uint32_t * p_last_junction_us, bool * p_recent_junction)
{
    if (b_on_junction)
    {
        *p_last_junction_us = now_us;
        *p_recent_junction  = true;
    }
    else if (*p_recent_junction && ((now_us - *p_last_junction_us) >=
                                    CAR_BARCODE_JUNCTION_HOLDOFF_MS * 1000U))
    {
        *p_recent_junction = false;
    }
    else
    {
        /* Nothing else to do. */
    }
    return (*p_recent_junction);
}

static bool
discard_scan_edges (uint32_t status, bool b_capture_blocked,
                    uint32_t * p_last_drops)
{
    if (!b_capture_blocked &&
        (0U == (status & (SYS_BARCODE_QUEUE_FULL | SYS_BARCODE_REVERSING))))
    {
        return (false);
    }
    g_btail       = g_bhead;
    *p_last_drops = g_bc_drops;
    g_tail        = g_head;
    g_frame_first = UINT32_MAX;
    g_frame_stage = CODE39_WAIT_START;
    return (true);
}

/* Keep IR steering neutral during the encoder-straight scan, then ramp
 * from zero to fresh tape steering when normal line following resumes. */
static int32_t
scan_follow_steering (int32_t requested, bool b_scanning, bool b_following,
                      bool b_lost, bool b_left_black, bool b_right_black,
                      int32_t * p_previous, bool * p_handoff)
{
    if (b_scanning && !b_lost)
    {
        *p_handoff  = true;
        *p_previous = 0;
        return (0);
    }
    else if (*p_handoff && b_following && !b_lost &&
             !(b_left_black && b_right_black))
    {
        int32_t target = (b_left_black || b_right_black) ? requested : 0;
        int32_t step   = CAR_BARCODE_STEER_RELEASE_MM_S;
        int32_t delta;

        if ((b_left_black && (*p_previous < 0)) ||
            (b_right_black && (*p_previous > 0)))
        {
            *p_previous = 0;
            return (0);
        }
        delta = target - *p_previous;
        *p_previous +=
            (delta > step) ? step : ((delta < -step) ? -step : delta);
        *p_handoff =
            (*p_previous !=
             requested); /* also wait out white/white steering memory */
        return (*p_previous);
    }
    else
    {
        *p_handoff = false;
    }
    *p_previous = requested;
    return (requested);
}

static void
track_line (bool b_left_black, bool b_right_black, int32_t active_ms,
            bool b_normal_follow)
{
    g_line.cfg.steer_growth =
        b_normal_follow ? CAR_LINE_FOLLOW_STEER_GROWTH : CAR_LINE_STEER_GROWTH;
    g_line.steer_memory_ms = b_normal_follow ? CAR_LINE_STEER_MEMORY_MS : 0;
    g_line.bend_hold_ms    = b_normal_follow ? CAR_LINE_BEND_HOLD_MS : 0;
    g_line.bend_boost_pct  = b_normal_follow ? CAR_LINE_BEND_BOOST_PCT : 0;
    line_logic_step(&g_line, b_left_black, b_right_black, active_ms);
}

void
line_task (INT stacd, void * p_exinf)
{
    bool               b_in_code             = false;
    bool               b_damaged             = false;
    uint32_t           last_drops            = 0U;
    uint32_t           scan_start_us         = 0U;
    uint32_t           tried_head            = UINT32_MAX;
    int32_t            motion_ref_pos        = g_enc_l + g_enc_r;
    uint32_t           motion_ref_us         = hal_time_us();
    uint32_t           last_junction_us      = 0U;
    bool               b_recent_junction     = false;
    bool               b_scan_guard_reported = false;
    int32_t            published_steer       = 0;
    bool               b_steer_handoff       = false;
    barcode_progress_t progress              = { 0 };

    /* Cast: result deliberately unused. */
    (void)stacd;
    /* Cast: result deliberately unused. */
    (void)p_exinf;

    for (;;)
    {
        bool     b_l;
        bool     b_r;
        bool     b_b;
        bool     b_scanning = false;
        bool     b_operational;
        bool     b_following;
        bool     b_reversing;
        bool     b_on_barcode_route;
        bool     b_junction_holdoff;
        uint32_t status;
        uint32_t nav;
        uint32_t ir_val;
        uint32_t head;
        uint32_t w_val;
        /* Cast: constant fits int32_t. */
        int32_t active_ms = (int32_t)CAR_PERIOD_LINE_MS;

        /* Cast: result deliberately unused. */
        (void)tk_dly_tsk(CAR_PERIOD_LINE_MS);

        {
            int32_t delta = (g_enc_l + g_enc_r) - motion_ref_pos;
            delta         = (delta < 0) ? -delta : delta;
            /* Cast: delta was made non-negative above, so it fits uint32_t. */
            if (((uint32_t)delta * 100U) >=
                (CAR_BARCODE_STOP_GAP_MM * POS_PER_MM_X100))
            {
                motion_ref_pos = g_enc_l + g_enc_r;
                motion_ref_us  = hal_time_us();
            }
        }

        b_l    = ir_black(CAR_PIN_IR_LINE_1);
        b_r    = ir_black(CAR_PIN_IR_LINE_2);
        b_b    = ir_black(CAR_PIN_IR_BARCODE);
        ir_val = (b_l ? 1U : 0U) | (b_r ? 2U : 0U) | (b_b ? 4U : 0U);
        status = car_atomic_read(&g_sys_status);
        nav    = (status & SYS_NAV_MASK) >> SYS_NAV_SHIFT;
        /* Cast: constant fits uint32_t. */
        b_operational      = (uint32_t)MISSION_OPERATIONAL ==
                             ((status & SYS_MISSION_MASK) >> SYS_MISSION_SHIFT);
        b_junction_holdoff = junction_holds_scan(
            hal_time_us(),
            CAR_LINE_SENSORS_STRADDLE && b_operational && b_l && b_r,
            &last_junction_us, &b_recent_junction);
        b_reversing = (status & SYS_BARCODE_REVERSING) != 0U;
        /* Cast: constant fits uint32_t. */
        b_on_barcode_route = ((uint32_t)NAV_LINE_FOLLOWING == nav) ||
                             ((uint32_t)NAV_BARCODE_PROCESSING == nav);
        b_following = b_operational && b_on_barcode_route && !b_reversing;
        if (!b_on_barcode_route)
        {
            progress.have_end = false;
        }

        /* Parked or backing up, the car is not following the line. Leave
         * its white/white ambiguity budget for the forward approach. */
        if (CAR_LINE_SENSORS_STRADDLE && (!b_operational || b_reversing))
        {
            active_ms = 0;
            if (b_reversing && !g_line.lost &&
                (g_line.missing_ms > g_line.cfg.steer_release_ms))
            {
                g_line.missing_ms = g_line.cfg.steer_release_ms;
            }
        }
        if (CAR_LINE_SENSORS_STRADDLE)
        {
            /* Cast: constant fits uint32_t. */
            bool b_scan_mode =
                b_following && ((uint32_t)NAV_BARCODE_PROCESSING == nav);
            if (!b_scan_mode)
            {
                gb_scan_complete = false;
            }
            b_scanning  = b_scan_mode && !gb_scan_complete;
            bool b_held = false;
            if (b_in_code && (g_head != g_tail))
            {
                b_held = protect_scan(
                    b_scanning, b_operational, hal_time_us() - scan_start_us,
                    hal_time_us() - g_ring[(g_head - 1U) & EDGE_MASK].t_us, b_l,
                    b_r);
            }
            if (b_held && !b_scan_guard_reported)
            {
                /* Cast: string literal passed as the T-Monitor UB pointer type.
                 */
                tm_printf((UB *)"[line] barcode scan guard: delaying line "
                                "recovery while edges arrive\n");
                b_scan_guard_reported = true;
            }
            if (!b_in_code)
            {
                b_scan_guard_reported = false;
            }
        }
        /* Cast: constant fits uint32_t. */
        track_line(b_l, b_r, active_ms,
                   b_following && ((uint32_t)NAV_LINE_FOLLOWING == nav));
        int32_t steer = scan_follow_steering(
            g_line.steer, b_scanning, b_following, g_line.lost, b_l, b_r,
            &published_steer, &b_steer_handoff);
        /* Cast: constant fits int32_t. */
        car_atomic_write(
            &g_steer_word,
            ((uint32_t)(steer + (int32_t)MOTION_STEER_BIAS) & SW_STEER_MASK) |
                ((g_line.lost ? 0UL : 1UL) << SW_VISIBLE_SHIFT));

        w_val = car_atomic_read(&g_line_word) &
                ~((0x7UL << LW_IR_SHIFT) | (0x3UL << LW_POS_SHIFT));
        /* Cast: every line_pos_t value fits uint32_t. */
        car_atomic_write(&g_line_word,
                         w_val | (ir_val << LW_IR_SHIFT) |
                             ((uint32_t)g_line.pos << LW_POS_SHIFT));

        /* Junction: both line sensors on tape (the crossing line, since the
         * tape normally runs BETWEEN the straddling sensors).  Posted once
         * per crossing; re-armed after the sensors leave it.               */
        if (CAR_LINE_SENSORS_STRADDLE)
        {
            static uint32_t s_rej_print_ms = 0U;

            s_rej_print_ms += CAR_PERIOD_LINE_MS;
            /* Cast: constant fits int32_t. */
            if (junction_step(&g_junction, b_l, b_r,
                              (int32_t)CAR_PERIOD_LINE_MS) &&
                !b_scanning && !b_reversing)
            {
                /* Cast: constant fits uint8_t. */
                post_nav(NAV_EVT_LINE_JUNCTION, NAV_CMD_NONE,
                         (uint8_t)CAR_BARCODE_NONE, ir_val);
                /* Cast: string literal passed as the T-Monitor UB pointer type.
                 */
                tm_printf(
                    (UB *)"[line] junction (both line sensors on the tape)\n");
            }
            else if (g_junction.evt_rejected && (s_rej_print_ms >= 2000U))
            {
                s_rej_print_ms = 0U; /* at most one note every 2 s */
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int. */
                tm_printf((UB *)"[line] both sensors on tape during a curve - "
                                "not a junction (%u ignored)\n",
                          (unsigned)g_junction.rejected);
            }
            else
            {
                /* nothing */
            }
        }

        if (g_line.evt_lost)
        {
            /* Cast: constant fits uint8_t. */
            post_nav(NAV_EVT_LINE_LOST, NAV_CMD_NONE, (uint8_t)CAR_BARCODE_NONE,
                     ir_val);
        }
        if (g_line.evt_found)
        {
            /* Cast: constant fits uint8_t. */
            post_nav(NAV_EVT_LINE_FOUND, NAV_CMD_NONE,
                     (uint8_t)CAR_BARCODE_NONE, ir_val);
        }

        /* A scan already requested by the mission can finish. Suppress new
         * captures near a crossing without touching junction event tracking. */
        /* Cast: constant fits uint32_t. */
        if (discard_scan_edges(
                status,
                b_operational && (!b_on_barcode_route ||
                                  ((nav != (uint32_t)NAV_BARCODE_PROCESSING) &&
                                   b_junction_holdoff)),
                &last_drops))
        {
            b_damaged = false;
            b_in_code = false;
            continue;
        }

        /* Barcode: move clean edges from the sampler into the decode ring. */
        {
            uint32_t bh_val = g_bhead;

            static int32_t s_mon_pos = 0;
            bool           b_parked  = !b_operational;

            __asm__ volatile("" ::: "memory"); /* head before entries */
            if (g_bc_drops != last_drops)
            {
                b_damaged  = true;
                last_drops = g_bc_drops;
            }
            while (g_btail != bh_val)
            {
                bc_edge_t         ring_edge;
                bc_edge_t const * p_e = &ring_edge;

                bc_ring_get(g_btail & BC_MASK, &ring_edge);

                if (b_operational &&
                    skip_barcode_edge(&progress, p_e, b_scanning))
                {
                    g_btail++;
                    continue;
                }
                /* Calibration monitor (car not driving, pushed by hand):
                 * print every clean GP27 change and how long the previous
                 * level lasted, so bar widths can be checked with a ruler. */
                if (b_parked)
                {
                    int32_t d_val = p_e->pos - s_mon_pos;

                    d_val = (d_val < 0) ? -d_val : d_val;
                    d_val = (d_val * 1000) / POS_PER_MM_X100; /* 0.1 mm */
                    /* Cast: string literal passed as the T-Monitor UB pointer
                     * type. */
                    tm_printf((UB *)"[bc] GP27 %s -> %s after %u.%u mm\n",
                              p_e->level ? "LOW" : "HIGH",
                              p_e->level ? "HIGH" : "LOW",
                              (unsigned)(d_val / 10), (unsigned)(d_val % 10));
                    s_mon_pos = p_e->pos;
                }
                if ((g_head - g_tail) < MAX_ELEMENTS)
                {
                    g_ring[g_head & EDGE_MASK] = *p_e;
                    g_head++;
                }
                else
                {
                    b_damaged = true;
                }
                g_btail = g_btail + 1U;
            }
        }
        head = g_head;
        if (head != g_tail)
        {
            edge_t const * p_last  = &g_ring[(head - 1U) & EDGE_MASK];
            int32_t        moved   = (g_enc_l + g_enc_r) - p_last->pos;
            uint32_t       idle_us = hal_time_us() - p_last->t_us;
            const char *   p_end_reason;

            moved = (moved < 0) ? -moved : moved;
            if (!b_in_code)
            {
                b_in_code     = true;
                scan_start_us = hal_time_us();
                /* Cast: constant fits uint8_t. */
                post_nav(NAV_EVT_BARCODE_START, NAV_CMD_NONE,
                         (uint8_t)CAR_BARCODE_NONE, ir_val);
                /* Cast: string literal passed as the T-Monitor UB pointer type.
                 */
                tm_printf((UB *)"[barcode] scan started\n");
            }
            if (!b_damaged && (tried_head != head))
            {
                tried_head = head;
                if (process_code(head, ir_val, false,
                                 b_operational ? &progress : NULL))
                {
                    b_in_code = false;
                    continue;
                }
            }
            /* Cast: moved was made non-negative above, so it fits uint32_t. */
            p_end_reason = capture_end_reason((uint32_t)moved, idle_us,
                                              hal_time_us() - scan_start_us,
                                              hal_time_us() - motion_ref_us);
            if (p_end_reason != NULL)
            {
                /* Casts: string literal passed as the T-Monitor UB pointer
                 * type; widening, uint32_t always fits unsigned int; widening,
                 * unsigned int always fits unsigned int. */
                tm_printf(
                    (UB *)"[barcode] capture ended: %s; edges=%u idle=%ums "
                          "travel=%umm\n",
                    p_end_reason, (unsigned)(head - g_tail),
                    (unsigned)(idle_us / 1000U),
                    (unsigned)(((uint32_t)moved * 100U) / POS_PER_MM_X100));
                if (b_damaged)
                {
                    g_tail = head;
                    /* Cast: constant fits uint8_t. */
                    post_nav(NAV_EVT_BARCODE_INVALID, NAV_CMD_NONE,
                             (uint8_t)CAR_BARCODE_NONE, ir_val);
                    /* Casts: string literal passed as the T-Monitor UB pointer
                     * type; widening, uint32_t always fits unsigned int. */
                    tm_printf((UB *)"[barcode] scan rejected: edge buffer "
                                    "overflow (drops %u)\n",
                              (unsigned)last_drops);
                }
                else
                {
                    /* Cast: result deliberately unused. */
                    (void)process_code(head, ir_val, true,
                                       b_operational ? &progress : NULL);
                }
                b_damaged = false;
                b_in_code = false;
            }
        }
    }
}

/*** end of file ***/
