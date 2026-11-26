/** @file subsystem2.c
 * @brief Buddy 2 lifecycle adapter for the professor template.
 */
#include "subsystem2.h"
#include "motion_task.h"

ID g_motion_q = 0;

#if !APP_TEST
static void
subsystem2_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    motion_task(code, p_context);
}
#endif

ER
subsystem2_init (void)
{
    ER result;
    result = app_create_queue(&g_motion_q, CAR_Q_DEPTH_MSGS);
    if (result < E_OK)
    {
        return (result);
    }
#if !APP_TEST
    if (!motion_init())
    {
        return (E_SYS);
    }
#endif
    return (E_OK);
}

ER
subsystem2_start (void)
{
#if !APP_TEST
    if ((APP_MODE_NORMAL == g_app_mode) || (APP_MODE_STRAIGHT == g_app_mode))
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)subsystem2_entry_task, CAR_PRI_MOTION,
                                   0U, "subsystem2");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

void
subsystem2_stop (void)
{
    motion_raw_drive(0, 0);
}

/*** end of file ***/
