/** @file car_types.h
 *
 * @brief Shared application data types for the CSC12 robot car, written to
 *        satisfy Change Requirement 1 (minimum-bit data representation).
 *
 * Rules applied throughout (Barr-C 2018 compatible):
 *  - Every field uses only the bits its valid range needs.  The range and
 *    width are stated next to each field and repeated in
 *    docs/recovered/CR1_DATA_REPRESENTATION.md.
 *  - Bit-fields are declared only on unsigned 32-bit storage units, never on
 *    signed types, and their in-memory layout is never relied on outside one
 *    compiled image.  Anything that leaves the chip (MQTT) is serialised
 *    with explicit shifts/masks by telem_codec.c, not by casting a struct.
 *  - Each inter-task message is one 32-bit word, so a ÂµT-Kernel message
 *    buffer slot costs 4 bytes of payload and a copy is a single word move.
 *  - Faults are single bits in one shared mask (car_fault_t).
 *
 * Status of the numeric ranges: STATE/ENUM widths are VERIFIED against the
 * approved statecharts.  PHYSICAL ranges (speeds, distances, heights) are
 * PROVISIONAL design choices; each one has a CAR_*_MAX constant so a range
 * can be widened in one place if hardware measurements require it, and the
 * static assertions recompute the bit widths automatically.
 */
#ifndef CAR_TYPES_H
#define CAR_TYPES_H

#include <stdint.h>

/* ------------------------------------------------------------------------ */
/* Bit-width helper: number of bits needed to hold values 0..max.            */
/* ------------------------------------------------------------------------ */
/* (unsigned int is 32 bits on both the RP2040 and the host test build.)    */
#define CAR_BITS_FOR(max)                                                      \
    (32U - (uint32_t)__builtin_clz((unsigned int)(max) | 1U))

/* ======================================================================== */
/* 1. State machines (widths VERIFIED against approved statecharts)          */
/* ======================================================================== */

/** System-level statechart, top level (8 states -> 3 bits). */
typedef enum
{
    MISSION_INITIALISING = 0,
    MISSION_READY,
    MISSION_OPERATIONAL,
    MISSION_PAUSED,
    MISSION_SAFE_STOP,
    MISSION_FAULT,
    MISSION_COMPLETE,
    MISSION_STOPPED,
    MISSION_STATE_COUNT
} mission_state_t;
#define MISSION_STATE_BITS (3U)

/** Mission Navigation region inside OPERATIONAL (8 states -> 3 bits). */
typedef enum
{
    NAV_LINE_FOLLOWING = 0,
    NAV_BARCODE_PROCESSING,
    NAV_EXECUTE_NAVIGATION,
    NAV_LINE_RECOVERY,
    NAV_OBSTACLE_DETECTED,
    NAV_OBSTACLE_SCANNING,
    NAV_BYPASS_PLANNING,
    NAV_OBSTACLE_BYPASS,
    NAV_STATE_COUNT
} nav_state_t;
#define NAV_STATE_BITS (3U)

/** Terrain Monitoring region (4 states -> 2 bits). */
typedef enum
{
    TERRAIN_MONITORING = 0,
    TERRAIN_HUMP_ASCENT,
    TERRAIN_HUMP_PEAK,
    TERRAIN_HUMP_DESCENT,
    TERRAIN_STATE_COUNT
} terrain_state_t;
#define TERRAIN_STATE_BITS (2U)

/** Buddy 1 communication statechart (5 states -> 3 bits). */
typedef enum
{
    COMMS_DISCONNECTED = 0,
    COMMS_CONNECTING_WIFI,
    COMMS_CONNECTING_MQTT,
    COMMS_CONNECTED,
    COMMS_BACKOFF,
    COMMS_STATE_COUNT
} comms_state_t;
#define COMMS_STATE_BITS (3U)

/** Buddy 2 motion statechart (8 states -> 3 bits). */
typedef enum
{
    MOTION_INITIALISING = 0,
    MOTION_CALIBRATING,
    MOTION_IDLE,
    MOTION_STRAIGHT,
    MOTION_TURNING,
    MOTION_STOPPING,
    MOTION_COMPLETE,
    MOTION_FAULT,
    MOTION_STATE_COUNT
} motion_state_t;
#define MOTION_STATE_BITS (3U)

/** Navigation command decoded from a barcode (5 values -> 3 bits). */
typedef enum
{
    NAV_CMD_NONE = 0,
    NAV_CMD_TURN_LEFT,
    NAV_CMD_TURN_RIGHT,
    NAV_CMD_STRAIGHT,
    NAV_CMD_U_TURN,
    NAV_CMD_COUNT
} nav_cmd_t;
#define NAV_CMD_BITS (3U)

/** Remote MQTT commands (FR18) (6 values -> 3 bits). */
typedef enum
{
    REMOTE_CMD_NONE = 0,
    REMOTE_CMD_START_RUN,
    REMOTE_CMD_PAUSE,
    REMOTE_CMD_RESUME,
    REMOTE_CMD_EMERGENCY_STOP,
    REMOTE_CMD_CLEAR_FAULT, /* returns FAULT/SAFE_STOP -> INITIALISING */
    REMOTE_CMD_COUNT
} remote_cmd_t;
#define REMOTE_CMD_BITS (3U)

_Static_assert(MISSION_STATE_COUNT <= (1U << MISSION_STATE_BITS),
               "mission width");
_Static_assert(NAV_STATE_COUNT <= (1U << NAV_STATE_BITS), "nav width");
_Static_assert(TERRAIN_STATE_COUNT <= (1U << TERRAIN_STATE_BITS),
               "terrain width");
_Static_assert(COMMS_STATE_COUNT <= (1U << COMMS_STATE_BITS), "comms width");
_Static_assert(MOTION_STATE_COUNT <= (1U << MOTION_STATE_BITS), "motion width");
_Static_assert(NAV_CMD_COUNT <= (1U << NAV_CMD_BITS), "nav cmd width");
_Static_assert(REMOTE_CMD_COUNT <= (1U << REMOTE_CMD_BITS), "remote width");

/* ======================================================================== */
/* 2. Shared fault bitmask (CR1: one bit per fault, one shared word)         */
/* ======================================================================== */
typedef uint16_t car_fault_t;

#define FAULT_MOTOR_STALL_L     ((car_fault_t)(1U << 0))
#define FAULT_MOTOR_STALL_R     ((car_fault_t)(1U << 1))
#define FAULT_ENCODER_L         ((car_fault_t)(1U << 2))
#define FAULT_ENCODER_R         ((car_fault_t)(1U << 3))
#define FAULT_IMU               ((car_fault_t)(1U << 4)) /* I2C / WHO_AM_I */
#define FAULT_LIFT              ((car_fault_t)(1U << 5))
#define FAULT_US_NO_ECHO        ((car_fault_t)(1U << 6))
#define FAULT_SERVO             ((car_fault_t)(1U << 7))
#define FAULT_NO_BYPASS_ROUTE   ((car_fault_t)(1U << 8))
#define FAULT_LINE_RECOVERY_TMO ((car_fault_t)(1U << 9))
#define FAULT_IR_SENSOR         ((car_fault_t)(1U << 10))
#define FAULT_WIFI_LOSS         ((car_fault_t)(1U << 11)) /* non-critical */
#define FAULT_MQTT_LOSS         ((car_fault_t)(1U << 12)) /* non-critical */
#define FAULT_BITS              (13U)

/** Faults that force MISSION_FAULT (safe motor stop).  Comms loss is
 *  deliberately excluded: the approved statechart keeps navigating.      */
#define FAULT_CRITICAL_MASK                                                    \
    ((car_fault_t)(FAULT_MOTOR_STALL_L | FAULT_MOTOR_STALL_R |                 \
                   FAULT_ENCODER_L | FAULT_ENCODER_R | FAULT_IMU |             \
                   FAULT_LIFT | FAULT_SERVO | FAULT_NO_BYPASS_ROUTE |          \
                   FAULT_LINE_RECOVERY_TMO | FAULT_IR_SENSOR))

/* ======================================================================== */
/* 3. Physical ranges (PROVISIONAL - confirm by measurement)                 */
/* ======================================================================== */
#define CAR_SPEED_MAX_MM_S   (1023UL) /* |wheel speed|; N20 car << 1 m/s  */
#define CAR_MOVE_MAX_MM      (4095UL) /* one motion command distance      */
#define CAR_ANGLE_MAX_DEG    (359UL)
#define CAR_US_MAX_CM        (510UL) /* HC-SR04 400 cm + margin          */
#define CAR_US_NO_ECHO_CM    (511UL) /* sentinel: no echo / out of range */
#define CAR_HUMP_MAX_MM      (254UL)
#define CAR_HUMP_INVALID_MM  (255UL) /* sentinel: no valid estimate      */
#define CAR_SERVO_MAX_DEG    (180UL)
#define CAR_CLEARANCE_MAX_CM (255UL)
#define CAR_BARCODE_CHAR_MAX (43UL) /* Code 39 has 43 data symbols      */
#define CAR_BARCODE_NONE     (63UL) /* sentinel: nothing decoded        */

#define CAR_SPEED_BITS     CAR_BITS_FOR(CAR_SPEED_MAX_MM_S)   /* 10 */
#define CAR_MOVE_BITS      CAR_BITS_FOR(CAR_MOVE_MAX_MM)      /* 12 */
#define CAR_ANGLE_BITS     CAR_BITS_FOR(CAR_ANGLE_MAX_DEG)    /*  9 */
#define CAR_US_BITS        CAR_BITS_FOR(CAR_US_NO_ECHO_CM)    /*  9 */
#define CAR_HUMP_BITS      CAR_BITS_FOR(CAR_HUMP_INVALID_MM)  /*  8 */
#define CAR_SERVO_BITS     CAR_BITS_FOR(CAR_SERVO_MAX_DEG)    /*  8 */
#define CAR_CLEARANCE_BITS CAR_BITS_FOR(CAR_CLEARANCE_MAX_CM) /*  8 */
#define CAR_BARCODE_BITS   CAR_BITS_FOR(CAR_BARCODE_NONE)     /*  6 */

/* ======================================================================== */
/* 4. Inter-task queue messages - each exactly one 32-bit word               */
/*    (queue names follow the approved Task Interaction Diagram)             */
/* ======================================================================== */

/** motion_cmd_q : Mission Controller -> Motion Control (Buddy 2). */
typedef enum
{
    MOTION_OP_STOP = 0,       /* controlled stop                     */
    MOTION_OP_FORWARD,        /* arg = distance mm, 0 = continuous   */
    MOTION_OP_REVERSE,        /* arg = distance mm, 0 = continuous   */
    MOTION_OP_TURN_LEFT,      /* arg = angle deg (on the spot)       */
    MOTION_OP_TURN_RIGHT,     /* arg = angle deg (on the spot)       */
    MOTION_OP_STEER,          /* arg = signed correction, see below  */
    MOTION_OP_EMERGENCY_STOP, /* immediate brake, latches            */
    MOTION_OP_FOLLOW_LINE,    /* continuous; steering from g_steer_word */
    MOTION_OP_COUNT
} motion_op_t;

typedef struct
{
    uint32_t op       : 3;  /* motion_op_t                    0..6      */
    uint32_t speed    : 10; /* target speed mm/s              0..1023   */
    uint32_t arg      : 12; /* distance mm / angle deg / steer offset   */
    uint32_t seq      : 4;  /* matches the completion event   0..15     */
    uint32_t reserved : 3;
} motion_cmd_msg_t;
/* MOTION_OP_STEER: arg holds (correction + MOTION_STEER_BIAS), giving a
 * signed differential-speed request of -2047..+2047 mm/s without using a
 * signed bit-field (Barr-C).                                               */
#define MOTION_STEER_BIAS (2048U)

/** motion_status_q : Motion Control -> Mission Controller. */
typedef struct
{
    uint32_t state    : 3;  /* motion_state_t                           */
    uint32_t done_seq : 4;  /* seq of the command just completed        */
    uint32_t complete : 1;  /* 1 = manoeuvre-complete event             */
    uint32_t faults   : 4;  /* STALL_L, STALL_R, ENC_L, ENC_R (bits 0-3)*/
    uint32_t speed    : 10; /* average |speed| mm/s                     */
    uint32_t reserved : 10;
} motion_status_msg_t;

/** nav_event_q : Line & Barcode (Buddy 3) -> Mission Controller. */
typedef enum
{
    NAV_EVT_LINE_LOST = 0,
    NAV_EVT_LINE_FOUND,
    NAV_EVT_JUNCTION,
    NAV_EVT_BARCODE_START, /* entering BARCODE_DECODING            */
    NAV_EVT_BARCODE_VALID, /* cmd + symbol valid                   */
    NAV_EVT_BARCODE_INVALID,
    NAV_EVT_SENSOR_FAULT,
    NAV_EVT_LINE_JUNCTION, /* both line sensors on tape: crossing line */
    NAV_EVT_COUNT
} nav_evt_t;

typedef struct
{
    uint32_t evt      : 3; /* nav_evt_t                                */
    uint32_t cmd      : 3; /* nav_cmd_t                                */
    uint32_t symbol   : 6; /* Code 39 index 0..42, 63 = none           */
    uint32_t ir_raw   : 3; /* bit0 line1, bit1 line2, bit2 barcode     */
    uint32_t reserved : 17;
} nav_event_msg_t;

/** terrain_event_q : IMU / Terrain (Buddy 4) -> Mission Controller. */
typedef enum
{
    TERRAIN_EVT_HUMP_ASCENT = 0,
    TERRAIN_EVT_HUMP_PEAK,     /* height provisional until DESCENT end */
    TERRAIN_EVT_HUMP_COMPLETE, /* height confirmed (or retracted)      */
    TERRAIN_EVT_TILT,
    TERRAIN_EVT_TURNING,
    TERRAIN_EVT_LIFT,
    TERRAIN_EVT_IMU_FAULT,
    TERRAIN_EVT_COUNT
} terrain_evt_t;

typedef struct
{
    uint32_t evt         : 3; /* terrain_evt_t                          */
    uint32_t height_mm   : 8; /* 0..254, 255 = invalid (FR8)            */
    uint32_t valid       : 1;
    uint32_t provisional : 1;
    uint32_t heading_deg : 9; /* 0..359, magnetometer (FR9)             */
    uint32_t reserved    : 10;
} terrain_event_msg_t;

/** obstacle_event_q : Obstacle Monitor (Buddy 5) -> Mission Controller. */
typedef struct
{
    uint32_t detected    : 1;
    uint32_t distance_cm : 9; /* 0..510, 511 = no echo                  */
    uint32_t valid_count : 3; /* consecutive confirming samples 0..7    */
    uint32_t reserved    : 19;
} obstacle_event_msg_t;

/** avoidance_request_q : Obstacle Handling (Buddy 5) -> Mission Controller.*/
typedef enum
{
    AVOID_STOP = 0,
    AVOID_CONTINUE,
    AVOID_BYPASS_LEFT,
    AVOID_BYPASS_RIGHT,
    AVOID_REVERSE_RETRY,
    AVOID_NO_ROUTE,
    AVOID_LOOK, /* result of a straight-ahead look: width_cm = distance (255 =
                   none) */
    AVOID_SQUARE_UP, /* v20.85: box face at an angle - turn by face_yaw_deg and
                        rescan */
    AVOID_COUNT
} avoid_action_t;

typedef struct
{
    uint32_t action     : 3; /* avoid_action_t                         */
    uint32_t width_cm   : 8; /* estimated obstacle width 0..255        */
    uint32_t clear_l_cm : 8; /* left clearance 0..255 (255 = open)     */
    uint32_t clear_r_cm : 8; /* right clearance 0..255 (255 = open)    */
    uint32_t reserved   : 5;
} avoidance_req_msg_t;

/** command_event_q : Wi-Fi task (Buddy 1) -> Mission Controller. */
typedef struct
{
    uint32_t cmd      : 3; /* remote_cmd_t                           */
    uint32_t seq      : 8; /* echo of the MQTT command sequence      */
    uint32_t reserved : 21;
} command_event_msg_t;

/* Every queue message must stay one word. */
_Static_assert(sizeof(motion_cmd_msg_t) == 4U, "motion_cmd_msg_t size");
_Static_assert(sizeof(motion_status_msg_t) == 4U, "motion_status_msg_t size");
_Static_assert(sizeof(nav_event_msg_t) == 4U, "nav_event_msg_t size");
_Static_assert(sizeof(terrain_event_msg_t) == 4U, "terrain_event_msg_t size");
_Static_assert(sizeof(obstacle_event_msg_t) == 4U, "obstacle_event_msg_t size");
_Static_assert(sizeof(avoidance_req_msg_t) == 4U, "avoidance_req_msg_t size");
_Static_assert(sizeof(command_event_msg_t) == 4U, "command_event_msg_t size");

/* Range checks: each field can hold its documented maximum. */
_Static_assert(MOTION_OP_COUNT <= 8U, "motion op fits 3 bits");
_Static_assert(NAV_EVT_COUNT <= 8U, "nav evt fits 3 bits");
_Static_assert(TERRAIN_EVT_COUNT <= 8U, "terrain evt fits 3 bits");
_Static_assert(AVOID_COUNT <= 8U, "avoid fits 3 bits");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_SPEED_BITS == 10U, "speed field is 10 bits");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_MOVE_BITS == 12U, "arg field is 12 bits");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_ANGLE_BITS <= 12U, "angle fits arg field");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_US_BITS == 9U, "distance_cm field is 9 bits");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_HUMP_BITS == 8U, "height_mm field is 8 bits");
/* Casts: constant fits uint32_t; constant fits unsigned int. */
_Static_assert(CAR_BARCODE_BITS == 6U, "symbol field is 6 bits");

/* ======================================================================== */
/* 5. Shared status word (one 32-bit word written by several tasks)          */
/*    Accessed ONLY through car_atomic.h helpers - see that file.            */
/* ======================================================================== */
#define SYS_MISSION_SHIFT (0U)
#define SYS_MISSION_MASK  (0x7UL << SYS_MISSION_SHIFT) /* 3 bits */
#define SYS_NAV_SHIFT     (3U)
#define SYS_NAV_MASK      (0x7UL << SYS_NAV_SHIFT) /* 3 bits */
#define SYS_TERRAIN_SHIFT (6U)
#define SYS_TERRAIN_MASK  (0x3UL << SYS_TERRAIN_SHIFT) /* 2 bits */
#define SYS_COMMS_SHIFT   (8U)
#define SYS_COMMS_MASK    (0x7UL << SYS_COMMS_SHIFT) /* 3 bits */
#define SYS_MOTION_SHIFT  (11U)
#define SYS_MOTION_MASK   (0x7UL << SYS_MOTION_SHIFT) /* 3 bits */
#define SYS_FAULT_SHIFT   (14U)
#define SYS_FAULT_MASK    (0x1FFFUL << SYS_FAULT_SHIFT) /* 13 bits */
/* queue has no room for another command */
#define SYS_BARCODE_QUEUE_FULL (1UL << 27U)
/* discard scan edges while backing up and braking */
#define SYS_BARCODE_REVERSING (1UL << 28U)
/* bits 29..31 spare */

_Static_assert((SYS_FAULT_SHIFT + FAULT_BITS) <= 27U,
               "fault field overlaps barcode queue");

#endif /* CAR_TYPES_H */

/*** end of file ***/
