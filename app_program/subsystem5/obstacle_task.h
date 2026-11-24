/** @file obstacle_task.h
 *
 * @brief Buddy 5 obstacle task: sole owner of the HC-SR04 and scan servo.
 *
 * Monitor role (always): ping straight ahead every CAR_PERIOD_US_MS, publish
 * the distance, post obstacle events when a close object is confirmed.
 * Handling role (on request via g_scan_q): coarse + fine servo scan, build
 * the profile, post an avoidance request.  Both roles live in one task
 * because the sensor and servo are single resources; this removes the need
 * for a mutex and guarantees a ping is never interleaved with a scan.
 * Never drives the motors.
 */
#ifndef OBSTACLE_TASK_H
#define OBSTACLE_TASK_H

#include <stdbool.h>
#include <tk/tkernel.h>
#include "obstacle_logic.h"

/* Scan request message (4 bytes on g_scan_q). */
typedef struct
{
    uint32_t retry_allowed : 1;
    uint32_t look          : 1; /* 1 = just ping once (bypass check)          */
    uint32_t aim      : 1; /* 1 = ping at aim_deg (and stay pointed there) */
    uint32_t aim_deg  : 8;
    uint32_t reserved : 21;
} scan_req_msg_t;

/** Consistent copy of the last scan result (sequence-protected read of
 *  the packed words the obstacle task publishes before EVT_SRC_AVOID). */
void obstacle_scan_result(obs_result_t * p_out);

bool     obstacle_init(void);
void     obstacle_task(INT stacd, void * p_exinf);
uint16_t obstacle_ping_cm(void); /* bench helper */
void obstacle_bench_scan(void);  /* v20.84 bench: scan + decision, no driving */

#endif /* OBSTACLE_TASK_H */

/*** end of file ***/
