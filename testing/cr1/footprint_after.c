/* CR1 RAM footprint, AFTER: the firmware's real types (car_types.h,
 * car_status.h, telem_ring.h, obstacle_task.h, obstacle_logic.h,
 * mission_fsm.h, line_task.c).  Each object below is the
 * same size as the RAM the firmware uses for that data; message buffers
 * are sized exactly as app_create_queue() sizes them (depth x (4 + 4)).
 * Compiled for the RP2040 by measure_cr1.sh; never linked into the car. */
#include <stdint.h>
#include "car_types.h"
#include "car_status.h"
#include "telem_ring.h"
#include "mission_fsm.h"
#include "subsystem5/obstacle_logic.h"

typedef struct { uint32_t retry_allowed : 1; uint32_t look : 1; uint32_t aim : 1;
                 uint32_t aim_deg : 8; uint32_t reserved : 21; } scan_req_msg_t; /* obstacle_task.h */
_Static_assert(sizeof(scan_req_msg_t) == 4U, "scan request is one word");

#define MBF_BYTES(depth, msg)  ((depth) * ((msg) + 4U))   /* app_create_queue() */

/* Shared words (car_status.c): status, map, motion, enc L/R, distance,
 * line, terrain, obstacle, steer. */
volatile uint32_t a_shared_words[10];
/* Kernel message buffers: mission 32, motion 16, scan 4 (one word each). */
uint8_t a_mbf_mission[MBF_BYTES(32U, sizeof(motion_status_msg_t))];
uint8_t a_mbf_motion [MBF_BYTES(16U, sizeof(motion_cmd_msg_t))];
uint8_t a_mbf_scan   [MBF_BYTES(4U,  sizeof(scan_req_msg_t))];
/* Telemetry frame ring (telem_ring.c). */
telem_frame_t a_telem_ring[TELEM_RING_SLOTS];
/* D1: obstacle scan result, packed, plus its sequence counter
 * (obstacle_task.c g_scan_words / g_scan_seq). */
volatile uint32_t a_scan_words[OBS_RESULT_WORDS + 1U];
/* D2: barcode edge ring (line_task.c): position, time and a level bitmap,
 * and the raw-pulse ring (width + level in one word). */
int32_t  a_bc_pos[128];
uint32_t a_bc_t_us[128];
uint32_t a_bc_level[128 / 32];
uint32_t a_raw_pulses[128];
/* D4: mission barcode FIFO entries (mission_fsm.h). */
mission_barcode_t a_barcode_fifo[MISSION_BARCODE_CAPACITY];
