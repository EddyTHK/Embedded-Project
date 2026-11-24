/** @file car_ipc.h
 *
 * @brief Kernel object IDs and posting helpers shared by the car tasks.
 *
 * Every queue is a ÂµT-Kernel message buffer of fixed 4-byte messages
 * (CR1: one word per message).  Posting never blocks (TMO_POL); a full
 * queue increments a drop counter that is printed in the status report.
 */
#ifndef CAR_IPC_H
#define CAR_IPC_H

#include <tk/tkernel.h>
#include "car_status.h"

extern ID g_mission_q; /* all subsystems -> Mission Controller     */
extern ID g_motion_q;  /* Mission Controller -> Motion (motion_cmd) */
extern ID g_scan_q;    /* Mission Controller -> Obstacle Handling   */
extern volatile uint32_t g_ipc_drops;

#define CAR_Q_DEPTH_MSGS (16U)
#define CAR_MSG_BYTES    (4)

/** Post a tagged event to the Mission Controller (never blocks). */
static inline void
car_post (evt_src_t src, void const * p_msg)
{
    car_evt_t evt = car_evt_pack(src, p_msg);

    if (tk_snd_mbf(g_mission_q, &evt, CAR_MSG_BYTES, TMO_POL) < E_OK)
    {
        g_ipc_drops++;
    }
}

/** Send one 4-byte message to an arbitrary queue (never blocks). */
static inline void
car_send (ID q_val, void const * p_msg)
{
    /* Cast: same object, pointer type adapted to the called API. */
    if (tk_snd_mbf(q_val, (void *)p_msg, CAR_MSG_BYTES, TMO_POL) < E_OK)
    {
        g_ipc_drops++;
    }
}

#endif /* CAR_IPC_H */

/*** end of file ***/
