/** @file subsystem1.c
 * @brief Buddy 1 lifecycle adapter for the professor template.
 */
#include "subsystem1.h"
#include "telemetry_task.h"

#if !APP_TEST
static void
subsystem1_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    telemetry_task(code, p_context);
}
#endif

ER
subsystem1_init (void)
{
    return (E_OK);
}

ER
subsystem1_start (void)
{
#if !APP_TEST
    if (APP_MODE_NORMAL == g_app_mode)
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)subsystem1_entry_task,
                                   CAR_PRI_WIFI_TELEMETRY, 0U, "subsystem1");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

/*** end of file ***/
