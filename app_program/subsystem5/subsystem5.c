/** @file subsystem5.c
 * @brief Buddy 5 lifecycle adapter for the professor template.
 */
#include "subsystem5.h"
#include "obstacle_task.h"

ID g_scan_q = 0;

#if !APP_TEST
static void
subsystem5_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    obstacle_task(code, p_context);
}
#endif

ER
subsystem5_init (void)
{
    ER result;
    result = app_create_queue(&g_scan_q, 4U);
    if (result < E_OK)
    {
        return (result);
    }
#if !APP_TEST
    if (!obstacle_init())
    {
        return (E_SYS);
    }
#endif
    return (E_OK);
}

ER
subsystem5_start (void)
{
#if !APP_TEST
    if (APP_MODE_NORMAL == g_app_mode)
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)subsystem5_entry_task,
                                   CAR_PRI_OBSTACLE_MONITOR, 0U, "subsystem5");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

/*** end of file ***/
