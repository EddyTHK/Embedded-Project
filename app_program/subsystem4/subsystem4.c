/** @file subsystem4.c
 * @brief Buddy 4 lifecycle adapter for the professor template.
 */
#include "subsystem4.h"
#include "imu_task.h"

#if !APP_TEST
static void
subsystem4_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    imu_task(code, p_context);
}
#endif

ER
subsystem4_init (void)
{
#if !APP_TEST
    /* Missing IMU retains the recovered retry/fault policy; no task starts
     * here. */
    /* Cast: result deliberately unused. */
    (void)imu_init();
#endif
    return (E_OK);
}

ER
subsystem4_start (void)
{
#if !APP_TEST
    if (APP_MODE_NORMAL == g_app_mode)
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)subsystem4_entry_task,
                                   CAR_PRI_IMU_TERRAIN, 0U, "subsystem4");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

/*** end of file ***/
