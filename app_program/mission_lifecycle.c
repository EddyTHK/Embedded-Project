/** @file mission_lifecycle.c
 * @brief Shared controller owns its event queue and starts after all subsystem
 * init.
 */
#include "mission_lifecycle.h"
#include "app.h"
#include "mission_task.h"

ID g_mission_q = 0;

ER
app_mission_init (void)
{
    return (app_create_queue(&g_mission_q, 32U));
}

#if !APP_TEST
static void
mission_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    mission_task(code, p_context);
}
#endif

ER
app_mission_start (void)
{
#if !APP_TEST
    if (APP_MODE_NORMAL == g_app_mode)
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)mission_entry_task, CAR_PRI_MISSION,
                                   0U, "mission");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

/*** end of file ***/
