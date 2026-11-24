/* CR1 RAM footprint, BEFORE: the same data with one int/float per field,
 * an int per state and per fault flag, and JSON text frames - the
 * representation defined in testing/host/test_foundation.c ("before"
 * structs) that the CR1 size comparison uses.  Same depths, same slots.
 * Compiled for the RP2040 by measure_cr1.sh; never linked into the car. */
#include <stdint.h>

typedef struct { int op; int speed; int distance_mm; int angle_deg; int seq; } legacy_motion_cmd_t;
typedef struct { int state; int done_seq; int complete; int stall_l; int stall_r;
                 int enc_l; int enc_r; int speed; } legacy_motion_status_t;
typedef struct { int evt; int cmd; char symbol; int ir1; int ir2; int ir3; } legacy_nav_event_t;
typedef struct { int evt; float height_mm; int valid; int provisional; float heading; } legacy_terrain_event_t;
typedef struct { int detected; float distance_cm; int valid_count; } legacy_obstacle_event_t;
typedef struct { int action; float width_cm; float clear_l; float clear_r; } legacy_avoid_req_t;
typedef struct { char cmd[16]; } legacy_command_event_t;
typedef struct { int retry_allowed; int look; int aim; int aim_deg; } legacy_scan_req_t;
typedef struct { int stall_l, stall_r, enc_l, enc_r, imu, lift, no_echo,
                 servo, no_route, line_tmo, ir, wifi, mqtt; } legacy_faults_t;
typedef struct { int mission, nav, terrain, comms, motion; legacy_faults_t f; } legacy_status_t;

/* The mission queue carries any of six event types: its slot is the largest. */
typedef union { legacy_motion_status_t a; legacy_nav_event_t b; legacy_terrain_event_t c;
                legacy_obstacle_event_t d; legacy_avoid_req_t e; legacy_command_event_t f; } legacy_event_t;

#define MBF_BYTES(depth, msg)  ((depth) * ((msg) + 4U))
#define JSON_MAX (256U)   /* old NFR10 bound on one telemetry payload */

/* Shared data, one field per variable. */
volatile legacy_status_t b_status;                          /* states + 13 fault ints */
volatile struct { int speed_l, speed_r, state; } b_motion;
volatile int32_t b_enc[2];
volatile uint32_t b_distance_mm;
volatile struct { int ir1, ir2, ir3, pos, symbol, cmd; } b_line;
volatile struct { float hump_peak_mm, pitch_deg, heading_deg; int imu_ok, peak_valid; } b_terrain;
volatile struct { float distance_cm; int detected, servo_deg, seq; } b_obstacle;
volatile struct { int steer_mm_s, line_visible; } b_steer;
volatile char b_barcode_map[4];
/* Kernel message buffers, same depths. */
uint8_t b_mbf_mission[MBF_BYTES(32U, sizeof(legacy_event_t))];
uint8_t b_mbf_motion [MBF_BYTES(16U, sizeof(legacy_motion_cmd_t))];
uint8_t b_mbf_scan   [MBF_BYTES(4U,  sizeof(legacy_scan_req_t))];
/* Telemetry ring holding JSON text frames: topic, length, text. */
struct { uint8_t topic; uint16_t len; char text[JSON_MAX]; } b_telem_ring[32];
/* D1: obstacle scan result as the plain struct the mission task read
 * field by field (obs_profile_t before this branch, 32 B). */
volatile uint8_t b_last_profile[32];
/* D2: barcode edge ring {pos, t_us, level} and raw-pulse ring {us, level},
 * one 32-bit word per field (line_task.c before this branch). */
struct { int32_t pos; uint32_t t_us; uint32_t level; } b_bc[128];
struct { uint32_t us; uint32_t level; } b_raw_pulses[128];
/* D4: mission barcode FIFO, one int per field. */
struct { int cmd; char symbol; } b_barcode_fifo[5];
