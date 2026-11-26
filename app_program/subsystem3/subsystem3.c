/** @file subsystem3.c
 * @brief Buddy 3 lifecycle adapter for the professor template.
 */
#include "subsystem3.h"
#include "line_task.h"

#if !APP_TEST
static void
subsystem3_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    line_task(code, p_context);
}

static void
subsystem3_sampler_entry_task (INT code, void * p_context)
{
    app_wait_ready();
    barcode_sampler_task(code, p_context);
}
#endif

ER
subsystem3_init (void)
{
#if !APP_TEST
    if (!line_init())
    {
        return (E_SYS);
    }
#endif
    return (E_OK);
}

ER
subsystem3_start (void)
{
#if !APP_TEST
    if (APP_MODE_NORMAL == g_app_mode)
    {
        /* Cast: same object, pointer type adapted to the called API. */
        ID id_val = app_start_task((FP)subsystem3_entry_task,
                                   CAR_PRI_LINE_BARCODE, 0U, "subsystem3");

        if (id_val < E_OK)
        {
            return (id_val);
        }
        /* Starts the gated barcode clock and reports timing from task context.
         */
        /* Cast: same object, pointer type adapted to the called API. */
        id_val = app_start_task((FP)subsystem3_sampler_entry_task,
                                CAR_PRI_LINE_BARCODE, 0U, "subsystem3-bc");
        return ((id_val < E_OK) ? id_val : E_OK);
    }
#endif
    return (E_OK);
}

/*** end of file ***/
