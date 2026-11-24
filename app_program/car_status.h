/** @file car_status.h
 *
 * @brief Shared vehicle state and the Mission Controller event format.
 *
 * Shared words (CR1):
 *  - g_sys_status is written by several tasks -> only via car_atomic.h.
 *  - Every other word has exactly ONE writer task and is always written as
 *    a whole word (single atomic STR), so readers need no lock.  Fields are
 *    packed with explicit shifts/masks.
 *
 * Mission events: all subsystem -> Mission Controller messages travel in one
 * 4-byte message buffer (mission_q).  The top 3 bits carry the source tag
 * and the low 29 bits the source's own 32-bit message (car_types.h), whose
 * used bits all fit below bit 29 (checked by static assertions).  One queue
 * lets the controller block on a single object and preserves global event
 * order; the logical channels of the approved Task Interaction Diagram
 * (nav_event_q, terrain_event_q, ...) map one-to-one onto the tags.
 */
#ifndef CAR_STATUS_H
#define CAR_STATUS_H

#include <stdint.h>
#include "car_types.h"

extern volatile uint32_t g_barcode_map; /* MQTT runtime mapping, zero at boot */

/* ------------------------------------------------------------------------ */
/* Single-writer status words                                                */
/* ------------------------------------------------------------------------ */
extern volatile uint32_t g_sys_status;    /* multi-writer: car_atomic.h  */
extern volatile uint32_t g_motion_word;   /* writer: motion task         */
extern volatile int32_t  g_enc_l;         /* writer: encoder ISR         */
extern volatile int32_t  g_enc_r;         /* writer: encoder ISR         */
extern volatile uint32_t g_distance_mm;   /* writer: motion task         */
extern volatile uint32_t g_line_word;     /* writer: line task           */
extern volatile uint32_t g_terrain_word;  /* writer: IMU task            */
extern volatile uint32_t g_obstacle_word; /* writer: obstacle tasks      */
extern volatile uint32_t g_steer_word;    /* writer: line task           */

/* g_motion_word: speed_l(11, signed) | speed_r(11, signed) | state(3) */
#define MW_SPEED_L_SHIFT (0U)
#define MW_SPEED_R_SHIFT (11U)
#define MW_STATE_SHIFT   (22U)
#define MW_SPEED_MASK    (0x7FFUL)

/* g_line_word: ir_raw(3) | pos(2) | symbol(6) | cmd(3) */
#define LW_IR_SHIFT     (0U)
#define LW_POS_SHIFT    (3U)
#define LW_SYMBOL_SHIFT (5U)
#define LW_CMD_SHIFT    (11U)

/* g_terrain_word: hump_peak_mm(8) | pitch_ddeg(10, signed, 0.1 deg)
 *                 | heading(9) | imu_ok(1) | peak_valid(1)              */
#define TW_PEAK_SHIFT       (0U)
#define TW_PITCH_SHIFT      (8U)
#define TW_HEADING_SHIFT    (18U)
#define TW_IMU_OK_SHIFT     (27U)
#define TW_PEAK_VALID_SHIFT (28U)

/* g_obstacle_word: distance_cm(9) | detected(1) | servo_deg(8) */
#define OW_DIST_SHIFT   (0U)
#define OW_DETECT_SHIFT (9U)
#define OW_SERVO_SHIFT  (10U)
/* v21.08: +1 per ping, so "N readings" means N new pings */
#define OW_SEQ_SHIFT (24U)

/* g_steer_word: steer correction mm/s biased by MOTION_STEER_BIAS (12) |
 *               line_visible(1)                                          */
#define SW_STEER_MASK    (0xFFFUL)
#define SW_VISIBLE_SHIFT (12U)

/** Line position as seen by the two in-line sensors. */
typedef enum
{
    LINE_POS_CENTRED = 0,
    LINE_POS_LEFT_OF_LINE,  /* car drifted left: line under right sensor */
    LINE_POS_RIGHT_OF_LINE, /* car drifted right: line under left sensor */
    LINE_POS_LOST
} line_pos_t;

/** Sign-extend an n-bit two's complement field. */
static inline int32_t
car_sext (uint32_t raw, uint32_t bits)
{
    uint32_t sign = 1UL << (bits - 1U);

    raw &= (1UL << bits) - 1UL;
    /* Cast: (raw ^ sign) - sign is the sign-extended field value (bits <= 31),
     * which lies in int32_t range. */
    return ((int32_t)((raw ^ sign) - sign));
}

/* ------------------------------------------------------------------------ */
/* Mission event tags                                                        */
/* ------------------------------------------------------------------------ */
typedef enum
{
    EVT_SRC_MOTION   = 0, /* motion_status_msg_t                          */
    EVT_SRC_NAV      = 1, /* nav_event_msg_t                              */
    EVT_SRC_TERRAIN  = 2, /* terrain_event_msg_t                          */
    EVT_SRC_OBSTACLE = 3, /* obstacle_event_msg_t                         */
    EVT_SRC_AVOID    = 4, /* avoidance_req_msg_t                          */
    EVT_SRC_REMOTE   = 5, /* command_event_msg_t (MQTT or button)         */
    EVT_SRC_TICK     = 6, /* controller's own timeout tick (no payload)   */
    EVT_SRC_COUNT
} evt_src_t;

#define EVT_SRC_SHIFT    (29U)
#define EVT_PAYLOAD_MASK ((1UL << EVT_SRC_SHIFT) - 1UL)

typedef uint32_t car_evt_t;

static inline car_evt_t
car_evt_pack (evt_src_t src, void const * p_msg)
{
    uint32_t word;

    __builtin_memcpy(&word, p_msg, sizeof(word));
    /* Cast: every evt_src_t value fits uint32_t. */
    return (((uint32_t)src << EVT_SRC_SHIFT) | (word & EVT_PAYLOAD_MASK));
}

static inline evt_src_t
car_evt_src (car_evt_t evt)
{
    /* Cast: evt >> 29 is 0..7 and car_evt_pack() only stores evt_src_t values.
     */
    return ((evt_src_t)(evt >> EVT_SRC_SHIFT));
}

static inline void
car_evt_payload (car_evt_t evt, void * p_msg)
{
    uint32_t word = evt & EVT_PAYLOAD_MASK;

    __builtin_memcpy(p_msg, &word, sizeof(word));
}

_Static_assert(EVT_SRC_COUNT <= 8U, "event source fits 3 bits");

#endif /* CAR_STATUS_H */

/*** end of file ***/
