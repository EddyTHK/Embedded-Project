/** @file obstacle_logic.h
 *
 * @brief Buddy 5 obstacle validation, profiling and bypass planning
 *        (pure logic, integer, host-testable).
 *
 * Scan geometry: servo angle 90 = straight ahead, angles above 90 look LEFT,
 * below 90 look RIGHT (PROVISIONAL - flip CAR_SERVO_LEFT_IS_HIGH if the
 * servo is mounted the other way).  A sample at angle a and distance d maps
 * to lateral x = d*cos(a) (+ = left) and forward y = d*sin(a).
 */
#ifndef OBSTACLE_LOGIC_H
#define OBSTACLE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "car_types.h"

#define OBS_MAX_SAMPLES   (48U)

typedef struct
{
    uint8_t  angle_deg;      /* 0..180                                  */
    uint16_t dist_cm;        /* CAR_US_NO_ECHO_CM = nothing             */
} obs_sample_t;

typedef struct
{
    int32_t stop_cm;
    int32_t confirm;
    int32_t range_cm;        /* farther than this = free space          */
    int32_t car_width_mm;
    int32_t margin_mm;
} obs_cfg_t;

typedef struct
{
    bool     present;
    int16_t  left_edge_cm;   /* lateral x of obstacle's left edge (+ left) */
    int16_t  right_edge_cm;  /* lateral x of right edge                    */
    uint16_t closest_cm;
    uint8_t  closest_deg;
    uint8_t  width_cm;
    uint8_t  clear_l_cm;     /* free lateral space beyond left edge, 255 = open */
    uint8_t  clear_r_cm;
    avoid_action_t action;
    int16_t  shift_mm;       /* lateral move needed for the chosen side, + = left */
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

void obs_profile(obs_cfg_t const * p_cfg, obs_sample_t const * p_s, uint32_t n,
                 bool retry_allowed, obs_profile_t * p_out);

int32_t obs_cos_q15(int32_t deg);   /* exposed for tests */

#endif /* OBSTACLE_LOGIC_H */

/*** end of file ***/