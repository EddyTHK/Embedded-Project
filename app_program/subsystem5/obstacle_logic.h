/** @file obstacle_logic.h
 *
 * @brief Buddy 5 obstacle validation, profiling and bypass planning
 *        (pure logic, integer, host-testable).
 *
 * Scan geometry (logic angles): 90 = straight ahead, BELOW 90 looks LEFT,
 * above 90 looks RIGHT.  A sample at angle a and distance d maps to lateral
 * x = d*cos(a) (+ = left) and forward y = d*sin(a).  drv_obstacle.c turns
 * logic angles into servo pulses (2026-10-30: the header used to say the
 * opposite of this maths, and the servo followed the header - mirrored).
 */
#ifndef OBSTACLE_LOGIC_H
#define OBSTACLE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "car_types.h"

#define OBS_MAX_SAMPLES (48U)

typedef struct
{
    uint8_t  angle_deg; /* 0..180                                  */
    uint16_t dist_cm;   /* CAR_US_NO_ECHO_CM = nothing             */
} obs_sample_t;

typedef struct
{
    int32_t stop_cm;
    int32_t confirm;
    int32_t range_cm; /* farther than this = free space          */
    int32_t car_width_mm;
    int32_t margin_mm;
    int32_t beam_half_deg10; /* v20.29: sensor beam half-angle, 0.1 deg (0
                                = 15.0; < 0 = echoes stop inside the edges) */
    int32_t nav_beam_deg10;  /* v20.47: correction for the NAVIGATION edges (0 =
                                as above) */
    int32_t body_left_mm;    /* v20.83: sensor pivot -> car's left extreme (0 =
                                width/2) */
    int32_t body_right_mm;   /* v20.83: sensor pivot -> car's right extreme (0 =
                                width/2) */
    int32_t square_deg; /* v20.85: square up to the box when it is this far off
                           (0 = never) */
} obs_cfg_t;

typedef struct
{
    bool     present;
    int16_t  left_edge_cm;  /* lateral x of obstacle's left edge (+ left) */
    int16_t  right_edge_cm; /* lateral x of right edge                    */
    uint16_t closest_cm;
    uint8_t  closest_deg;
    uint8_t  width_cm;
    uint8_t  clear_l_cm; /* free lateral space beyond left edge, 255 = open */
    uint8_t  clear_r_cm;
    avoid_action_t action;
    int16_t shift_mm; /* lateral move needed for the chosen side, + = left */
    int16_t face_yaw_deg; /* v20.85: turn this much (+ = left) to face the box
                             squarely */
    /* v20.29 width ESTIMATE (reported, graded): beam-corrected edges.  The
     * left/right_edge_cm above stay deliberately wide for safe planning. */
    int16_t  est_left_mm; /* + = left of the car centre line           */
    int16_t  est_right_mm;
    uint16_t est_width_mm;
    uint8_t  est_hit_l_deg; /* outermost angles that hit (calibration)   */
    uint8_t  est_hit_r_deg;
    uint8_t  est_step_l_deg; /* gap to the neighbouring miss (0 = scan limit) */
    uint8_t  est_step_r_deg;
    /* v20.47: box edges the bypass navigates by (side-sensor position
     * fix) - kept as in v20.45 (narrower), separate from the graded width. */
    int16_t nav_left_mm;
    int16_t nav_right_mm;
} obs_profile_t;

typedef struct
{
    obs_cfg_t cfg;
    int32_t   close_cnt;
    int32_t   far_cnt;
    bool      detected;
} obs_monitor_t;

void obs_monitor_init(obs_monitor_t * p_m, obs_cfg_t const * p_cfg);
/** Returns true when the detected state changes. */
bool obs_monitor_step(obs_monitor_t * p_m, uint16_t dist_cm);

void obs_profile(obs_cfg_t const * p_cfg, obs_sample_t const * p_s,
                 uint32_t num, bool b_retry_allowed, obs_profile_t * p_out);

/* Scan result shared with the mission controller (CR1: packed into three
 * 32-bit words; the obstacle task publishes it, see obstacle_task.h).
 *   word 0: closest_cm 9 | width_cm 8 | face_yaw_deg 8 (signed)
 *   word 1: shift_mm 12 (signed) | nav_left_mm 12 (signed)
 *   word 2: nav_right_mm 12 (signed) | est_width_mm 12
 * Values outside a field saturate at its limit.                           */
#define OBS_RESULT_WORDS (3U)

typedef struct
{
    uint16_t closest_cm;   /* 0..511                     */
    uint8_t  width_cm;     /* 0..255                     */
    int16_t  face_yaw_deg; /* -128..127                  */
    int16_t  shift_mm;     /* -2048..2047, + = left      */
    int16_t  nav_left_mm;  /* -2048..2047                */
    int16_t  nav_right_mm; /* -2048..2047                */
    uint16_t est_width_mm; /* 0..4095                    */
} obs_result_t;

void obs_result_pack(obs_profile_t const * p_prof, uint32_t * p_words);
void obs_result_unpack(uint32_t const * p_words, obs_result_t * p_out);

int32_t  obs_cos_q15(int32_t deg);  /* exposed for tests */
uint32_t obs_isqrt(uint32_t v_val); /* v20.84 */

#endif /* OBSTACLE_LOGIC_H */

/*** end of file ***/
